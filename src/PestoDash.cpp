// PestoLink Dash implementation. See PestoDash.h for the API and PROTOCOL.md for the bytes.
//
// Two tasks share this file:
//   - loop() task:      Dash.update() reads/writes user variables and builds messages.
//   - Bluetooth task:   PestoDashLink::service() sends built messages and receives writes.
// They only meet at the queues below, which are protected by `dashMux` (a FreeRTOS
// critical section, the same technique PestoLink already uses for telemetry).

#include "PestoDash.h"
#include "PestoDashLink.h"
#include "PestoDashHeartbeat.h"
#include "PestoDashApply.h"
#include "PestoDashSave.h"
#include <Preferences.h>
#include <esp_app_desc.h>   // esp_app_get_description(): the running program's ELF SHA-256
#include "PestoLink-Receive.h"   // PestoLink.isEnabled() for STATUS
#include <ArduinoBLE.h>
#include <utility/ATT.h>   // ArduinoBLE internals: per-connection MTU
#include <freertos/FreeRTOS.h>
#include <freertos/stream_buffer.h>

#include <utility/HCI.h>   // ArduinoBLE internals: radio packet credits

// ArduinoBLE's ESP32 send stream (utility/HCIVirtualTransport.cpp). Weak, so this still
// links on boards/versions where it doesn't exist (its address is then null).
extern StreamBufferHandle_t send_buffer __attribute__((weak));

// ---------------------------------------------------------------------------
// Reading ArduinoBLE's private packet-credit counters.
//
// HCIClass::sendAclPkt() spins (without yielding) while the radio holds `_maxPkt`
// packets, until the radio reports some as sent. Measured on a NoU3 with Chrome on
// Windows: single writes blocked for 100-200 ms, starving loop() (same core, lower
// priority). ArduinoBLE has no public getter, so we read the two counters with the
// standard "explicit instantiation ignores access checks" idiom ([temp.explicit]/12),
// and simply don't send when the radio is full; the next pass (10 ms later) retries.
// ---------------------------------------------------------------------------
namespace {
template <typename Tag, typename Tag::type Member>
struct PrivateAccess {
  friend typename Tag::type privateMember(Tag) { return Member; }
};
struct HciPendingTag { typedef uint8_t HCIClass::*type; friend type privateMember(HciPendingTag); };
struct HciMaxTag { typedef uint8_t HCIClass::*type; friend type privateMember(HciMaxTag); };
template struct PrivateAccess<HciPendingTag, &HCIClass::_pendingPkt>;
template struct PrivateAccess<HciMaxTag, &HCIClass::_maxPkt>;
}  // namespace

using namespace PestoDashProtocol;

#ifndef DASH_MAX_PAYLOAD
#define DASH_MAX_PAYLOAD 244       // largest notification we build. ArduinoBLE stores packet
                                   // lengths in one byte, so this must stay <= 248.
#endif
#ifndef DASH_MAX_MSGS_PER_SEC
// Default Dash Out bandwidth cap (PRD L5); change it with Dash.setMaxMessagesPerSecond().
// Measured on a NoU3 with Chrome on Windows (PRD 1.3): the link tops out near 155
// messages/s; 100 leaves room for gamepad, telemetry and command replies. Typical
// dashboards use 25-30/s.
#define DASH_MAX_MSGS_PER_SEC 100
#endif

static constexpr uint8_t PRIO_SLOTS = 16;       // HELLO / SCHEMA / ACK: never dropped
static constexpr uint8_t PRIO_RESERVE = 4;      // schema leaves this many free for ACKs
static constexpr uint8_t DATA_SLOTS = 8;        // DATA: dropped when full
static constexpr uint8_t INBOX_SLOTS = 16;      // Dash In writes waiting for Dash.update()
static constexpr uint32_t KEEPALIVE_MS = 1000;
static constexpr uint16_t TUNABLE_RATE10 = 50;  // tunables are checked at 5 Hz
static constexpr uint32_t STATUS_PERIOD_MS = 500;
static constexpr uint32_t MTU_CHECK_MS = 250;

PestoDash Dash;

// ---------------------------------------------------------------------------
// Shared state between the two tasks. Only touch inside portENTER/EXIT_CRITICAL.
// ---------------------------------------------------------------------------

namespace {

struct OutSlot {
  uint8_t len;
  uint8_t data[DASH_MAX_PAYLOAD];
};

struct InSlot {
  uint8_t len;
  uint8_t data[DASH_IN_MAX];
};

template <typename Slot, uint8_t N>
struct Ring {
  Slot slots[N];
  uint8_t head = 0;
  uint8_t count = 0;
  bool full() const { return count >= N; }
  uint8_t freeSlots() const { return N - count; }
  Slot* pushSlot() { return full() ? nullptr : &slots[(head + count++) % N]; }
  bool pop(Slot& out) {
    if (!count) return false;
    out = slots[head];
    head = (head + 1) % N;
    count--;
    return true;
  }
  void clear() { head = count = 0; }
};

portMUX_TYPE dashMux = portMUX_INITIALIZER_UNLOCKED;
Ring<OutSlot, PRIO_SLOTS> prioQueue;
Ring<OutSlot, DATA_SLOTS> dataQueue;
Ring<InSlot, INBOX_SLOTS> inbox;
OutSlot statusSlot;                 // at most one STATUS waits; newer replaces older (§7)
bool statusPending = false;
PestoDashHeartbeat::State heartbeat;   // latest CONTROL (enable heartbeat), set by the BLE task
uint32_t linkEpoch = 0;             // +1 on every connect / disconnect
volatile uint16_t linkPayloadBytes = MIN_PAYLOAD;
volatile uint32_t droppedTotal = 0;
volatile uint32_t sentTotal = 0;
uint32_t droppedThisLink = 0;
PestoDash::Stats stats = {0, 0, 0, 0, 0, 0};   // guarded by dashMux
volatile uint16_t maxMsgsPerSec = DASH_MAX_MSGS_PER_SEC;

#ifdef DASH_DEBUG_SENDLOG
// Diagnostic ring of recent sends (written by the BLE task and the loop task).
struct SendRecord { uint32_t us; uint8_t kind; uint8_t seq; uint8_t len; uint8_t waitedOver100us; };
SendRecord sendLog[256];
uint8_t sendLogHead = 0;
void logSend(uint8_t kind, uint8_t seq, uint8_t len, bool slowWait) {
  portENTER_CRITICAL(&dashMux);
  sendLog[sendLogHead++] = SendRecord{micros(), kind, seq, len, (uint8_t)slowWait};
  portEXIT_CRITICAL(&dashMux);
}
#endif

BLECharacteristic CharacteristicDashOut(UUID_DASH_OUT, BLERead | BLENotify, DASH_MAX_PAYLOAD, false);
BLECharacteristic CharacteristicDashIn(UUID_DASH_IN, BLEWrite | BLEWriteWithoutResponse, DASH_IN_MAX, false);

// Queue a built message. Fails (returns false) if the queue is full or the connection
// changed since `epoch` was read (so stale messages never reach a new connection).
bool pushOut(bool priority, const uint8_t* data, uint16_t len, uint32_t epoch) {
  bool ok = false;
  portENTER_CRITICAL(&dashMux);
  if (epoch == linkEpoch) {
    OutSlot* s = priority ? prioQueue.pushSlot() : dataQueue.pushSlot();
    if (s) {
      s->len = len;
      memcpy(s->data, data, len);
      ok = true;
    }
  }
  if (!ok && !priority && epoch == linkEpoch) {
    droppedTotal = droppedTotal + 1;
    droppedThisLink++;
  }
  portEXIT_CRITICAL(&dashMux);
  return ok;
}

uint8_t prioFree() {
  portENTER_CRITICAL(&dashMux);
  uint8_t n = prioQueue.freeSlots();
  portEXIT_CRITICAL(&dashMux);
  return n;
}

// Runs in the Bluetooth task when the website writes to Dash In. Only copies bytes.
//
// One exception: the CONTROL heartbeat is recorded right here instead of waiting for
// Dash.update(). It only stores three numbers (no user variables), and it means
// PestoLink.isEnabled() is correct and times out on time even if loop() is slow or the
// sketch never calls Dash.update(). It also never takes an inbox slot.
void onDashInWritten(BLEDevice, BLECharacteristic characteristic) {
  int len = characteristic.valueLength();
  if (len <= 0 || len > DASH_IN_MAX) return;
  uint8_t data[DASH_IN_MAX];
  memcpy(data, characteristic.value(), len);
  portENTER_CRITICAL(&dashMux);
  if (!heartbeat.onMessage(data, (uint8_t)len, millis())) {
    InSlot* s = inbox.pushSlot();
    if (s) {
      s->len = (uint8_t)len;
      memcpy(s->data, data, len);
    }
  }
  portEXIT_CRITICAL(&dashMux);
}

// Little-endian message writer with a hard size limit.
struct Writer {
  uint8_t* d;
  uint16_t cap;
  uint16_t n = 0;
  Writer(uint8_t* buf, uint16_t capacity) : d(buf), cap(capacity) {}
  void u8(uint8_t v) { if (n < cap) d[n++] = v; }
  void u16(uint16_t v) { u8(v & 0xFF); u8(v >> 8); }
  void u32(uint32_t v) { u16(v & 0xFFFF); u16(v >> 16); }
  void raw(const uint8_t* p, uint16_t len) { for (uint16_t i = 0; i < len; i++) u8(p[i]); }
  // [len][UTF-8 bytes], cut to `limit` bytes without splitting a multi-byte character.
  void str(const char* s, uint8_t limit) {
    if (!s) s = "";
    size_t len = strlen(s);
    if (len > limit) {
      len = limit;
      while (len > 0 && (((uint8_t)s[len]) & 0xC0) == 0x80) len--;
    }
    u8((uint8_t)len);
    raw((const uint8_t*)s, (uint16_t)len);
  }
};

uint32_t fnv1a(const uint8_t* p, uint16_t len, uint32_t h) {
  for (uint16_t i = 0; i < len; i++) {
    h ^= p[i];
    h *= 0x01000193u;
  }
  return h;
}

bool kindHasValue(uint8_t kind) { return kind != KIND_BUTTON; }
bool kindIsTunable(uint8_t kind) {
  return kind == KIND_TUNE_NUMBER || kind == KIND_CHOICE || kind == KIND_TOGGLE;
}

void putF32(uint8_t out[4], float f) { memcpy(out, &f, 4); }
void putI32(uint8_t out[4], int32_t i) { memcpy(out, &i, 4); }

// ATT MTU of the current connection. ArduinoBLE doesn't expose the connection handle,
// so look it up from the central's address (tries both public and random address types).
uint16_t currentMtu(BLEDevice& central) {
  String a = central.address();   // "aa:bb:cc:dd:ee:ff", most significant byte first
  if (a.length() != 17) return 23;
  uint8_t addr[6];
  for (int i = 0; i < 6; i++) addr[5 - i] = (uint8_t)strtoul(a.substring(i * 3, i * 3 + 2).c_str(), nullptr, 16);
  for (uint8_t type = 0; type <= 1; type++) {
    uint16_t h = ATT.connectionHandle(type, addr);
    if (h != 0xFFFF) return ATT.mtu(h);
  }
  return 23;
}

}  // namespace

// ---------------------------------------------------------------------------
// Bluetooth task side
// ---------------------------------------------------------------------------

namespace PestoDashLink {

void waitRadioIdle() {
  if (&send_buffer == nullptr || send_buffer == nullptr) return;
  const uint32_t start = micros();
  uint32_t waited = 0;
  bool timedOut = false;
  while (!xStreamBufferIsEmpty(send_buffer)) {
    waited = micros() - start;
    if (waited > 20000) { timedOut = true; break; }
    // ArduinoBLE's radio task (core 0, high priority) normally empties it within
    // microseconds; after 0.5 ms, sleep instead of spinning so loop() can run.
    if (waited < 500) taskYIELD(); else vTaskDelay(1);
  }
  portENTER_CRITICAL(&dashMux);
  if (waited > stats.radioWaitMax) stats.radioWaitMax = waited;
  if (timedOut) stats.radioWaitTimeouts++;
  portEXIT_CRITICAL(&dashMux);
}

bool radioHasRoom() {
  const uint8_t pending = HCI.*privateMember(HciPendingTag());
  const uint8_t maxPkt = HCI.*privateMember(HciMaxTag());
  if (maxPkt == 0) return true;   // not initialised yet: behave like before
  return pending < maxPkt;
}

uint8_t radioMaxPackets() { return HCI.*privateMember(HciMaxTag()); }

bool heartbeatEnabled() {
  portENTER_CRITICAL(&dashMux);
  // millis() is read inside the lock, so it can't be older than a heartbeat that the
  // Bluetooth task records at the same moment.
  bool on = heartbeat.enabledAt(millis());
  portEXIT_CRITICAL(&dashMux);
  return on;
}

uint32_t heartbeatAgeMs() {
  portENTER_CRITICAL(&dashMux);
  uint32_t age = heartbeat.received ? millis() - heartbeat.atMs : 0xFFFFFFFFu;
  portEXIT_CRITICAL(&dashMux);
  return age;
}

uint8_t heartbeatCounter() {
  portENTER_CRITICAL(&dashMux);
  uint8_t c = heartbeat.counter;
  portEXIT_CRITICAL(&dashMux);
  return c;
}

void noteWriteMicros(uint32_t us, uint8_t kind, uint8_t len) {
#ifdef DASH_DEBUG_SENDLOG
  if (kind) logSend(kind, 0, len, us > 100);
#else
  (void)kind;
  (void)len;
#endif
  static uint32_t lastTelemetryMs = 0;
  const uint32_t now = millis();
  portENTER_CRITICAL(&dashMux);
  if (kind == 0xF0) {
    if (lastTelemetryMs != 0 && now - lastTelemetryMs > stats.telemetryGapMax) stats.telemetryGapMax = now - lastTelemetryMs;
    lastTelemetryMs = now;
  }
  stats.writes++;
  stats.writeMicrosTotal += us;
  if (us > stats.writeMicrosMax) stats.writeMicrosMax = us;
  portEXIT_CRITICAL(&dashMux);
}

void addCharacteristics(BLEService& service) {
  CharacteristicDashIn.setEventHandler(BLEWritten, onDashInWritten);
  service.addCharacteristic(CharacteristicDashOut);
  service.addCharacteristic(CharacteristicDashIn);
}

void service(BLEDevice& central) {
  static bool wasUp = false;
  static uint8_t seq = 0;
  static float tokens = 0;
  static uint32_t lastMs = 0;
  static uint32_t lastMtuCheck = 0;

  bool up = central && central.connected();
  uint32_t now = millis();

  if (up != wasUp) {
    // New connection or disconnect: forget everything about the old link.
    portENTER_CRITICAL(&dashMux);
    linkEpoch++;
    prioQueue.clear();
    dataQueue.clear();
    inbox.clear();
    statusPending = false;
    droppedThisLink = 0;
    heartbeat.reset();                 // every connection starts disabled
    portEXIT_CRITICAL(&dashMux);
    wasUp = up;
    seq = 0;
    tokens = 0;
    linkPayloadBytes = MIN_PAYLOAD;
    lastMtuCheck = 0;
  }
  uint32_t dt = now - lastMs;
  lastMs = now;
  if (!up) return;

  if (lastMtuCheck == 0 || now - lastMtuCheck >= MTU_CHECK_MS) {
    lastMtuCheck = now;
    uint16_t mtu = currentMtu(central);
    uint16_t payload = mtu > 3 ? mtu - 3 : MIN_PAYLOAD;
    if (payload < MIN_PAYLOAD) payload = MIN_PAYLOAD;
    if (payload > DASH_MAX_PAYLOAD) payload = DASH_MAX_PAYLOAD;
    linkPayloadBytes = payload;
  }

  // Token bucket: refills at the cap rate, each notification costs one token.
  const float rate = maxMsgsPerSec;
  const float burst = rate / 10.0f > 1 ? rate / 10.0f : 1;
  tokens += dt * (rate / 1000.0f);
  if (tokens > burst) tokens = burst;

  OutSlot msg;
  while (tokens >= 1) {
    // Radio full: sending now would spin inside ArduinoBLE. Leave it queued for the
    // next pass, after poll() has processed the radio's "packets sent" events.
    if (!radioHasRoom()) {
      portENTER_CRITICAL(&dashMux);
      stats.radioFullSkips++;
      portEXIT_CRITICAL(&dashMux);
      break;
    }
    bool have = false;
    portENTER_CRITICAL(&dashMux);
    if (prioQueue.pop(msg)) {
      have = true;
    } else if (statusPending) {
      msg = statusSlot;
      statusPending = false;
      have = true;
    } else if (dataQueue.pop(msg)) {
      have = true;
    }
    portEXIT_CRITICAL(&dashMux);
    if (!have) break;
    // Never send more than this connection allows; ArduinoBLE would silently cut it off.
    if (msg.len > linkPayloadBytes) continue;
    msg.data[1] = seq++;               // seq is stamped at send time, in send order
    waitRadioIdle();
    uint32_t t0 = micros();
    CharacteristicDashOut.writeValue(msg.data, msg.len, false);
    noteWriteMicros(micros() - t0);
#ifdef DASH_DEBUG_SENDLOG
    logSend(msg.data[0], msg.data[1], msg.len, micros() - t0 > 100);
#endif
    waitRadioIdle();
    sentTotal = sentTotal + 1;
    tokens -= 1;
  }
}

}  // namespace PestoDashLink

// ---------------------------------------------------------------------------
// DashEntry: chained options
// ---------------------------------------------------------------------------

DashEntry& DashEntry::rate(float hz) {
  float r = hz * 10.0f + 0.5f;
  rate10 = r < 1 ? 1 : (r > 65535 ? 65535 : (uint16_t)r);
  return *this;
}
DashEntry& DashEntry::group(const char* tab) { groupText = tab ? tab : ""; return *this; }
DashEntry& DashEntry::graph(const char* graphName) { graphText = graphName ? graphName : ""; return *this; }
DashEntry& DashEntry::units(const char* u) { unitsText = u ? u : ""; return *this; }
DashEntry& DashEntry::label(const char* n) { if (n) name = n; return *this; }
DashEntry& DashEntry::varName(const char* v) {
  varNameText = v ? v : "";
  if (*varNameText) flags |= FLAG_HAS_VAR_NAME;
  else flags &= ~FLAG_HAS_VAR_NAME;
  return *this;
}
DashEntry& DashEntry::disabledOnly() { flags |= FLAG_DISABLED_ONLY; return *this; }
DashEntry& DashEntry::labels(std::initializer_list<const char*> texts) {
  // Readouts of int/long only (PROTOCOL.md: options on a READOUT are labels). Anything else
  // keeps its options untouched, so a dropdown's options can't be replaced by mistake.
  if (kind != KIND_READOUT || valueType != VT_I32) return *this;
  optionCount = 0;
  for (const char* t : texts) {
    if (optionCount >= MAX_OPTIONS) break;
    options[optionCount++] = t ? t : "";
  }
  return *this;
}

// ---------------------------------------------------------------------------
// PestoDash: registration
// ---------------------------------------------------------------------------

const char* PestoDash::shortName(const char* fullName) {
  const char* s = fullName;
  for (const char* p = fullName; *p; p++) {
    if (*p == ':' || *p == '.' || *p == '>' || *p == '&' || *p == '*' || *p == ' ' || *p == '(') s = p + 1;
  }
  return s;
}

DashEntry& PestoDash::add(uint8_t kind, uint8_t valueType, DashEntry::PtrType ptrType, const void* ptr, const char* name) {
  static DashEntry overflow;   // returned when full, so chained calls are harmless
  if (_count >= DASH_MAX_ENTRIES) {
    Serial.printf("[PestoDash] too many entries (max %d); \"%s\" ignored\n", DASH_MAX_ENTRIES, name ? name : "");
    overflow = DashEntry();
    return overflow;
  }
  DashEntry& e = _entries[_count++];
  e = DashEntry();
  e.kind = kind;
  e.valueType = valueType;
  e.ptrType = ptrType;
  e.ptr = const_cast<void*>(ptr);
  e.name = name ? name : "";
  return e;
}

#define DASH_VALUE_OVERLOADS(fn, kind)                                                                            \
  DashEntry& PestoDash::fn(const char* n, const float* v, const char* u) { return add(kind, VT_F32, DashEntry::PT_FLOAT, v, n).units(u); }  \
  DashEntry& PestoDash::fn(const char* n, const double* v, const char* u) { return add(kind, VT_F32, DashEntry::PT_DOUBLE, v, n).units(u); } \
  DashEntry& PestoDash::fn(const char* n, const int* v, const char* u) { return add(kind, VT_I32, DashEntry::PT_INT, v, n).units(u); }      \
  DashEntry& PestoDash::fn(const char* n, const long* v, const char* u) { return add(kind, VT_I32, DashEntry::PT_LONG, v, n).units(u); }

DASH_VALUE_OVERLOADS(readout, KIND_READOUT)
DASH_VALUE_OVERLOADS(graph, KIND_GRAPH)
#undef DASH_VALUE_OVERLOADS

DashEntry& PestoDash::readout(const char* n, const bool* v, const char* u) {
  return add(KIND_READOUT, VT_BOOL, DashEntry::PT_BOOL, v, n).units(u);
}

DashEntry& PestoDash::indicator(const char* n, const bool* v) {
  return add(KIND_INDICATOR, VT_BOOL, DashEntry::PT_BOOL, v, n);
}

DashEntry& PestoDash::tune(const char* n, float* v, float lo, float hi, float step) {
  DashEntry& e = add(KIND_TUNE_NUMBER, VT_F32, DashEntry::PT_FLOAT, v, n);
  putF32(e.minRaw, lo); putF32(e.maxRaw, hi); putF32(e.stepRaw, step);
  if (v) readRaw(e, e.defaultRaw);
  return e;
}

DashEntry& PestoDash::tune(const char* n, double* v, double lo, double hi, double step) {
  DashEntry& e = add(KIND_TUNE_NUMBER, VT_F32, DashEntry::PT_DOUBLE, v, n);
  putF32(e.minRaw, (float)lo); putF32(e.maxRaw, (float)hi); putF32(e.stepRaw, (float)step);
  if (v) readRaw(e, e.defaultRaw);
  return e;
}

DashEntry& PestoDash::tune(const char* n, int* v, long lo, long hi, long step) {
  DashEntry& e = add(KIND_TUNE_NUMBER, VT_I32, DashEntry::PT_INT, v, n);
  putI32(e.minRaw, lo); putI32(e.maxRaw, hi); putI32(e.stepRaw, step);
  if (v) readRaw(e, e.defaultRaw);
  return e;
}

DashEntry& PestoDash::tune(const char* n, long* v, long lo, long hi, long step) {
  DashEntry& e = add(KIND_TUNE_NUMBER, VT_I32, DashEntry::PT_LONG, v, n);
  putI32(e.minRaw, lo); putI32(e.maxRaw, hi); putI32(e.stepRaw, step);
  if (v) readRaw(e, e.defaultRaw);
  return e;
}

DashEntry& PestoDash::choice(const char* n, int* index, std::initializer_list<const char*> options) {
  DashEntry& e = add(KIND_CHOICE, VT_I32, DashEntry::PT_INT, index, n);
  for (const char* o : options) {
    if (e.optionCount >= MAX_OPTIONS) break;
    e.options[e.optionCount++] = o ? o : "";
  }
  putI32(e.minRaw, 0);
  putI32(e.maxRaw, e.optionCount ? e.optionCount - 1 : 0);
  putI32(e.stepRaw, 1);
  if (index) readRaw(e, e.defaultRaw);
  return e;
}

DashEntry& PestoDash::toggle(const char* n, bool* v) {
  DashEntry& e = add(KIND_TOGGLE, VT_BOOL, DashEntry::PT_BOOL, v, n);
  if (v) readRaw(e, e.defaultRaw);
  return e;
}

DashEntry& PestoDash::button(const char* n, void (*onPress)()) {
  DashEntry& e = add(KIND_BUTTON, VT_BOOL, DashEntry::PT_NONE, nullptr, n);
  e.callback = onPress;
  return e;
}

// ---------------------------------------------------------------------------
// PestoDash: encoding
// ---------------------------------------------------------------------------

void PestoDash::readRaw(const DashEntry& e, uint8_t out[4]) const {
  memset(out, 0, 4);
  if (!e.ptr) return;
  switch (e.ptrType) {
    case DashEntry::PT_FLOAT:  putF32(out, *(const float*)e.ptr); break;
    case DashEntry::PT_DOUBLE: putF32(out, (float)*(const double*)e.ptr); break;
    case DashEntry::PT_INT:    putI32(out, (int32_t)*(const int*)e.ptr); break;
    case DashEntry::PT_LONG:   putI32(out, (int32_t)*(const long*)e.ptr); break;
    case DashEntry::PT_BOOL:   out[0] = *(const bool*)e.ptr ? 1 : 0; break;
    default: break;
  }
}

// Stores 4 raw bytes (already validated and clamped) into the registered variable.
void PestoDash::writeRaw(DashEntry& e, const uint8_t in[4]) {
  if (!e.ptr) return;
  float f;
  int32_t i;
  memcpy(&f, in, 4);
  memcpy(&i, in, 4);
  switch (e.ptrType) {
    case DashEntry::PT_FLOAT:  *(float*)e.ptr = f; break;
    case DashEntry::PT_DOUBLE: *(double*)e.ptr = f; break;
    case DashEntry::PT_INT:    *(int*)e.ptr = (int)i; break;
    case DashEntry::PT_LONG:   *(long*)e.ptr = (long)i; break;
    case DashEntry::PT_BOOL:   *(bool*)e.ptr = in[0] != 0; break;
    default: break;
  }
}

// Schema entry body (§5.2). Returns its length; `out` must hold MAX_SCHEMA_BODY bytes.
uint16_t PestoDash::encodeBody(const DashEntry& e, uint8_t* out) const {
  static const uint8_t zero[4] = {0};
  const bool tunable = kindIsTunable(e.kind);
  Writer w(out, MAX_SCHEMA_BODY);
  w.u8(e.kind);
  w.u8(e.valueType);
  w.u8(e.flags);
  w.u16(kindHasValue(e.kind) && !tunable ? e.rate10 : 0);
  w.raw(tunable ? e.minRaw : zero, 4);
  w.raw(tunable ? e.maxRaw : zero, 4);
  w.raw(tunable ? e.stepRaw : zero, 4);
  w.raw(tunable ? e.defaultRaw : zero, 4);
  w.str(e.name, LIMIT_NAME);
  w.str(e.unitsText, LIMIT_UNITS);
  w.str(e.groupText, LIMIT_GROUP);
  w.str(e.graphText, LIMIT_GRAPH);
  w.str(e.varNameText, LIMIT_VAR_NAME);
  w.u8(e.optionCount);
  for (uint8_t i = 0; i < e.optionCount; i++) w.str(e.options[i], LIMIT_OPTION);
  return w.n;
}

uint32_t PestoDash::computeSchemaHash() const {
  uint8_t body[MAX_SCHEMA_BODY];
  uint32_t h = 0x811C9DC5u;
  for (uint8_t i = 0; i < _count; i++) h = fnv1a(body, encodeBody(_entries[i], body), h);
  return h;
}

// ---------------------------------------------------------------------------
// PestoDash: the per-loop work
// ---------------------------------------------------------------------------

void PestoDash::resetLinkState() {
  _active = false;
  _statusEnabledSent = false;
  _schemaStage = SCHEMA_IDLE;
  for (uint8_t i = 0; i < _count; i++) _entries[i].everSent = false;
}

void PestoDash::update() {
  const uint32_t now = millis();

  // First update(): every entry is registered by now (setup() has finished), so this is
  // the moment to put back values saved by this same program (PRD §8).
  if (!_savedLoaded) {
    _savedLoaded = true;
    loadSaved();
  }

  // How often update() runs, reported in STATUS (0 = robot code isn't calling it).
  _rateCount++;
  if (now - _rateWindowStart >= 1000) {
    _updateRate = _rateCount;
    _rateCount = 0;
    _rateWindowStart = now;
  }

  // Apply everything the website sent, in order. Each message carries the connection
  // it arrived on; a different one means we reconnected, so start fresh.
  // Every command gets an ACK, and ACKs are never dropped: if the priority send queue is
  // full, leave the rest in the inbox for the next update().
  for (;;) {
    InSlot in;
    uint32_t epoch;
    bool have;
    portENTER_CRITICAL(&dashMux);
    epoch = linkEpoch;
    have = prioQueue.freeSlots() > 0 && inbox.pop(in);
    portEXIT_CRITICAL(&dashMux);
    if (epoch != _seenEpoch) {
      _seenEpoch = epoch;
      resetLinkState();
    }
    if (!have) break;
    handleIncoming(in.data, in.len);
  }

  if (!_active) return;
  const uint16_t payload = linkPayloadBytes;
  pumpSchema(payload);
  if (_schemaStage != SCHEMA_DONE) return;
  collectData(now, payload);
  maybeSendStatus(now);
}

void PestoDash::handleIncoming(const uint8_t* d, uint8_t len) {
  if (len < 2) return;
  switch (d[0]) {
    case MSG_REQUEST_SCHEMA:
      // (Re)start the whole sequence (§4): HELLO, entries, END, STATUS, every value.
      portENTER_CRITICAL(&dashMux);
      prioQueue.clear();
      dataQueue.clear();
      statusPending = false;
      portEXIT_CRITICAL(&dashMux);
      resetLinkState();
      _active = true;
      _schemaStage = SCHEMA_HELLO;
      _schemaHash = computeSchemaHash();
      break;
    case MSG_REQUEST_VALUES:
      for (uint8_t i = 0; i < _count; i++) _entries[i].everSent = false;
      break;
    case MSG_SET:
      if (len >= 8) applySet(d[2], d[3], d + 4);
      break;
    case MSG_PRESS:
      if (len >= 4) applyPress(d[2], d[3]);
      break;
    case MSG_SAVE: {
      static const uint8_t zero[4] = {0};
      if (len >= 7) {
        uint32_t unixTime = (uint32_t)d[3] | (uint32_t)d[4] << 8 | (uint32_t)d[5] << 16 | (uint32_t)d[6] << 24;
        sendAck(d[2], ROBOT_ENTRY_ID, saveToFlash(unixTime), zero);
      }
      break;
    }
    case MSG_CLEAR_SAVED: {
      static const uint8_t zero[4] = {0};
      if (len >= 3) sendAck(d[2], ROBOT_ENTRY_ID, clearSaved(), zero);
      break;
    }
    default:
      // CONTROL never gets here (the Bluetooth task handles it, see onDashInWritten).
      break;
  }
}

// SET (§6): check it, clamp it, write the variable, then ACK with what the variable now holds.
// Runs inside Dash.update(), so the user's variable changes in the loop() task only (PRD L7).
void PestoDash::applySet(uint8_t requestId, uint8_t id, const uint8_t value[4]) {
  const bool exists = id < _count;
  PestoDashApply::Target t = {};
  if (exists) t = targetOf(_entries[id], _entries[id].ptr != nullptr);
  const PestoDashApply::Decision d = PestoDashApply::decideSet(exists, t, value, PestoLink.isEnabled());
  uint8_t applied[4] = {0};
  if (exists) {
    DashEntry& e = _entries[id];
    if (d.write) writeRaw(e, d.raw);
    readRaw(e, applied);   // read back: the ACK reports what the variable really holds
  }
  sendAck(requestId, id, d.status, applied);
}

// PRESS (§6): run the button's callback, then ACK.
void PestoDash::applyPress(uint8_t requestId, uint8_t id) {
  const bool exists = id < _count;
  const DashEntry* e = exists ? &_entries[id] : nullptr;
  const uint8_t status = PestoDashApply::decidePress(exists, e ? e->kind : 0, e ? e->flags : 0,
                                                     e && e->callback, PestoLink.isEnabled());
  if (status == STATUS_OK) e->callback();
  static const uint8_t zero[4] = {0};
  sendAck(requestId, id, status, zero);
}

// ---- Save to flash (PRD §8) ---------------------------------------------------------------
//
// One record set in Preferences namespace "pestodash", key "values" (layout in PestoDashSave.h).
// It is tagged with the running program's ELF SHA-256, so a new upload never runs old values.

static const char* const NVS_NAMESPACE = "pestodash";
static const char* const NVS_KEY = "values";

PestoDashApply::Target PestoDash::targetOf(const DashEntry& e, bool hasVariable) {
  PestoDashApply::Target t = {};
  t.kind = e.kind;
  t.valueType = e.valueType;
  t.flags = e.flags;
  t.optionCount = e.optionCount;
  t.hasVariable = hasVariable;
  memcpy(t.minRaw, e.minRaw, 4);
  memcpy(t.maxRaw, e.maxRaw, 4);
  return t;
}

static const uint8_t* programId() { return esp_app_get_description()->app_elf_sha256; }

// The name a value is saved under: the C++ name from DASH_TUNE if there is one, else the label.
const char* PestoDash::saveName(const DashEntry& e) { return *e.varNameText ? e.varNameText : e.name; }

bool PestoDash::isSaveable(const DashEntry& e) const {
  return PestoDashApply::isTunable(e.kind) && e.ptr != nullptr && PestoDashSave::recordSize(saveName(e)) != 0;
}

void PestoDash::loadSaved() {
  Preferences prefs;
  if (!prefs.begin(NVS_NAMESPACE, false)) return;
  size_t len = prefs.isKey(NVS_KEY) ? prefs.getBytesLength(NVS_KEY) : 0;
  if (len == 0) {
    prefs.end();
    return;
  }
  uint8_t* buf = (uint8_t*)malloc(len);
  if (!buf) {
    prefs.end();
    return;
  }
  len = prefs.getBytes(NVS_KEY, buf, len);
  PestoDashSave::Reader r(buf, len);
  if (!r.sameProgram(programId())) {
    // A different program saved these (new upload), or they're damaged: code values win,
    // and the old ones are erased so they can never come back.
    prefs.remove(NVS_KEY);
  } else {
    for (uint8_t i = 0; i < _count; i++) {
      DashEntry& e = _entries[i];
      if (!isSaveable(e)) continue;
      uint8_t savedType, saved[4], value[4];
      if (r.find(saveName(e), savedType, saved) && PestoDashApply::decideLoad(targetOf(e, true), savedType, saved, value)) {
        writeRaw(e, value);
      }
    }
    _valuesSource = VALUES_SOURCE_SAVED;
    _savedTime = r.savedTime();
  }
  free(buf);
  prefs.end();
}

uint8_t PestoDash::saveToFlash(uint32_t unixTime) {
  size_t need = PestoDashSave::HEADER_LEN;
  for (uint8_t i = 0; i < _count; i++) {
    if (isSaveable(_entries[i])) need += PestoDashSave::recordSize(saveName(_entries[i]));
  }
  uint8_t* buf = (uint8_t*)malloc(need);
  if (!buf) return STATUS_FAILED;
  PestoDashSave::Builder b(buf, need);
  b.begin(programId(), unixTime);
  for (uint8_t i = 0; i < _count; i++) {
    const DashEntry& e = _entries[i];
    if (!isSaveable(e)) continue;
    uint8_t raw[4];
    readRaw(e, raw);
    b.add(saveName(e), e.valueType, raw);
  }
  bool ok = b.ok();
  if (ok) {
    Preferences prefs;
    ok = prefs.begin(NVS_NAMESPACE, false) && prefs.putBytes(NVS_KEY, buf, b.length()) == b.length();
    prefs.end();
  }
  free(buf);
  if (!ok) return STATUS_FAILED;
  _valuesSource = VALUES_SOURCE_SAVED;
  _savedTime = unixTime;
  return STATUS_OK;
}

// Erases the saved values. What's running right now doesn't change; the next reboot uses
// the code values.
uint8_t PestoDash::clearSaved() {
  Preferences prefs;
  bool ok = prefs.begin(NVS_NAMESPACE, false);
  if (ok && prefs.isKey(NVS_KEY)) ok = prefs.remove(NVS_KEY);
  prefs.end();
  if (!ok) return STATUS_FAILED;
  _valuesSource = VALUES_SOURCE_CODE;
  _savedTime = 0;
  return STATUS_OK;
}

void PestoDash::sendAck(uint8_t requestId, uint8_t id, uint8_t status, const uint8_t value[4]) {
  uint8_t msg[9];
  Writer w(msg, sizeof(msg));
  w.u8(MSG_ACK); w.u8(0);
  w.u8(requestId);
  w.u8(id);
  w.u8(status);
  w.raw(value, 4);
  pushOut(true, msg, w.n, _seenEpoch);   // update() made sure there's room
}

// Queues as much of the schema as fits, leaving room in the priority queue for ACKs.
void PestoDash::pumpSchema(uint16_t payload) {
  static uint16_t schemaPayload = MIN_PAYLOAD;   // fixed for the whole schema
  uint8_t msg[DASH_MAX_PAYLOAD];
  while (_schemaStage != SCHEMA_DONE && prioFree() > PRIO_RESERVE) {
    Writer w(msg, sizeof(msg));
    if (_schemaStage == SCHEMA_HELLO) {
      schemaPayload = payload;
      w.u8(MSG_HELLO); w.u8(0);
      w.u8(VERSION);
      w.u8(_count);
      w.u32(_schemaHash);
      w.u16(payload);
      w.u8(HELLO_FLAG_SAVE_SUPPORTED);
      if (!pushOut(true, msg, w.n, _seenEpoch)) return;
      _schemaEntry = 0;
      _schemaPart = 0;
      _schemaStage = _count ? SCHEMA_PARTS : SCHEMA_END;
    } else if (_schemaStage == SCHEMA_PARTS) {
      uint8_t body[MAX_SCHEMA_BODY];
      uint16_t bodyLen = encodeBody(_entries[_schemaEntry], body);
      uint16_t perPart = schemaPayload - SCHEMA_PART_HEADER;
      uint8_t parts = bodyLen ? (bodyLen + perPart - 1) / perPart : 1;
      uint16_t start = _schemaPart * perPart;
      uint16_t chunk = bodyLen - start < perPart ? bodyLen - start : perPart;
      w.u8(MSG_SCHEMA_ENTRY); w.u8(0);
      w.u8(_schemaEntry);
      w.u8(_schemaPart);
      w.u8(parts);
      w.u8((uint8_t)chunk);
      w.raw(body + start, chunk);
      if (!pushOut(true, msg, w.n, _seenEpoch)) return;
      if (++_schemaPart >= parts) {
        _schemaPart = 0;
        if (++_schemaEntry >= _count) _schemaStage = SCHEMA_END;
      }
    } else if (_schemaStage == SCHEMA_END) {
      w.u8(MSG_SCHEMA_END); w.u8(0);
      w.u32(_schemaHash);
      if (!pushOut(true, msg, w.n, _seenEpoch)) return;
      _schemaStage = SCHEMA_DONE;
      for (uint8_t i = 0; i < _count; i++) _entries[i].everSent = false;   // send every value next
      _lastStatusMs = millis() - STATUS_PERIOD_MS;                       // and STATUS right away
    } else {
      return;
    }
  }
}

// Sends values that are due: at their own rate, only when changed, plus a keep-alive.
void PestoDash::collectData(uint32_t now, uint16_t payload) {
  uint8_t msg[DASH_MAX_PAYLOAD];
  uint8_t perMsg = (payload - DATA_HEADER) / DATA_ITEM;
  uint8_t items = 0;
  Writer w(msg, sizeof(msg));

  auto flush = [&]() {
    if (!items) return;
    msg[6] = items;
    pushOut(false, msg, w.n, _seenEpoch);   // counts a drop if the queue is full
    items = 0;
  };
  auto start = [&]() {
    w.n = 0;
    w.u8(MSG_DATA); w.u8(0);
    w.u32(now);
    w.u8(0);   // count, filled in by flush()
  };

  start();
  for (uint8_t id = 0; id < _count; id++) {
    DashEntry& e = _entries[id];
    if (!kindHasValue(e.kind)) continue;
    uint16_t rate10 = kindIsTunable(e.kind) ? TUNABLE_RATE10 : e.rate10;
    uint32_t periodMs = 10000u / (rate10 ? rate10 : 100);
    if (e.everSent && now - e.lastSentMs < periodMs) continue;
    uint8_t raw[4];
    readRaw(e, raw);
    bool changed = !e.everSent || memcmp(raw, e.lastRaw, 4) != 0;
    if (!changed && now - e.lastSentMs < KEEPALIVE_MS) continue;
    w.u8(id);
    w.raw(raw, 4);
    memcpy(e.lastRaw, raw, 4);
    e.lastSentMs = now;
    e.everSent = true;
    if (++items >= perMsg) {
      flush();
      start();
    }
  }
  flush();
}

// STATUS twice a second, and right away when the robot's enabled state or values source
// changes (§5.6), e.g. the website pressed Enable/Disable, the heartbeat timed out, or a
// SAVE / CLEAR_SAVED just finished.
void PestoDash::maybeSendStatus(uint32_t now) {
  const bool enabled = PestoLink.isEnabled();
  const bool changed = enabled != _statusEnabledSent || _valuesSource != _statusSourceSent ||
                       _savedTime != _statusTimeSent;
  if (!changed && now - _lastStatusMs < STATUS_PERIOD_MS) return;
  _lastStatusMs = now;
  _statusEnabledSent = enabled;
  _statusSourceSent = _valuesSource;
  _statusTimeSent = _savedTime;
  uint8_t msg[16];
  Writer w(msg, sizeof(msg));
  uint32_t dropped;
  portENTER_CRITICAL(&dashMux);
  dropped = droppedThisLink;
  portEXIT_CRITICAL(&dashMux);
  w.u8(MSG_STATUS); w.u8(0);
  w.u8(enabled ? 1 : 0);       // the robot's own PestoLink.isEnabled(): the banner shows this
  w.u8(_valuesSource);         // code values, or saved values (and when they were saved)
  w.u32(_savedTime);
  w.u8(PestoDashLink::heartbeatCounter());   // lets the website measure round-trip delay
  w.u16(dropped > 0xFFFF ? 0xFFFF : dropped);
  w.u16(_updateRate);
  portENTER_CRITICAL(&dashMux);
  if (_seenEpoch == linkEpoch) {
    statusSlot.len = w.n;
    memcpy(statusSlot.data, msg, w.n);
    statusPending = true;      // replaces any unsent older STATUS
  }
  portEXIT_CRITICAL(&dashMux);
}

uint16_t PestoDash::linkPayload() const { return linkPayloadBytes; }
uint32_t PestoDash::droppedCount() const { return droppedTotal; }
uint32_t PestoDash::sentCount() const { return sentTotal; }
uint32_t PestoDash::msSinceHeartbeat() const { return PestoDashLink::heartbeatAgeMs(); }

void PestoDash::setMaxMessagesPerSecond(uint16_t perSecond) {
  maxMsgsPerSec = perSecond < 1 ? 1 : perSecond;
}

uint16_t PestoDash::maxMessagesPerSecond() const { return maxMsgsPerSec; }

#ifdef DASH_DEBUG_SENDLOG
void PestoDash::dumpSendLog(Print& out) {
  SendRecord copy[256];
  uint8_t head;
  portENTER_CRITICAL(&dashMux);
  memcpy(copy, sendLog, sizeof(copy));
  head = sendLogHead;
  portEXIT_CRITICAL(&dashMux);
  out.println("[sendlog] us kind seq len slow");
  for (int i = 0; i < 256; i++) {
    const SendRecord& r = copy[(uint8_t)(head + i)];
    if (!r.us) continue;
    out.printf("[sendlog] %lu %02X %u %u %u\n", (unsigned long)r.us, r.kind, r.seq, r.len, r.waitedOver100us);
  }
}
#endif

PestoDash::Stats PestoDash::takeStats() {
  portENTER_CRITICAL(&dashMux);
  Stats out = stats;
  stats = Stats{};
  portEXIT_CRITICAL(&dashMux);
  return out;
}
