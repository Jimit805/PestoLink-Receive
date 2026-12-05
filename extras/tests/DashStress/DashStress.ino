// DashStress: Bluetooth measurement sketch for PRD task 1.3 (not an example).
//
// 32 entries, the maximum: 24 graphs, 4 indicators, a constant readout used for
// round-trip timing, a loop counter, and 2 tunables. Commands over Serial (115200):
//   cap N      Dash bandwidth cap in messages/s
//   rate HZ    send rate for the 24 graphs
//   active N   how many graphs change every loop (the rest stay constant)
//   dump       print the send log (needs -DDASH_DEBUG_SENDLOG)
// It also measures the gamepad packets the website sends every 100 ms: how many
// arrive per second and the longest gap between two (PRD N1: driving unchanged).

#include <PestoLink-Receive.h>
#include "../../../src/PestoDashLink.h"   // test-only: radio diagnostics

static const int GRAPHS = 24;
float graphValue[GRAPHS];
DashEntry* graphEntries[GRAPHS];
bool flags[4];
float constant = 42.0f;
long loops = 0;
float kP = 0.5f;
int mode = 0;
int activeGraphs = GRAPHS;

void setup() {
  Serial.begin(115200);
  PestoLink.begin("DashStress");

  static char names[GRAPHS][8];
  for (int i = 0; i < GRAPHS; i++) {
    snprintf(names[i], sizeof(names[i]), "G%02d", i);
    graphEntries[i] = &Dash.graph(names[i], &graphValue[i]).rate(20).group(i < 12 ? "A" : "B");
  }
  Dash.indicator("F0", &flags[0]);
  Dash.indicator("F1", &flags[1]);
  Dash.indicator("F2", &flags[2]);
  Dash.indicator("F3", &flags[3]);
  Dash.readout("Const", &constant).rate(1);   // only sent by keep-alive or REQUEST_VALUES
  Dash.readout("Loops", &loops).rate(2);
  Dash.tune("kP", &kP, 0, 1, 0.01);
  Dash.choice("Mode", &mode, {"A", "B", "C"});
  Serial.printf("[stress] entries=%u cap=%u\n", Dash.entryCount(), Dash.maxMessagesPerSecond());
}

void handleSerial() {
  static char line[40];
  static int len = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c != '\n') {
      if (len < (int)sizeof(line) - 1) line[len++] = c;
      continue;
    }
    line[len] = 0;
    len = 0;
    int n;
    float f;
    if (sscanf(line, "cap %d", &n) == 1) {
      Dash.setMaxMessagesPerSecond(n);
      Serial.printf("[stress] cap=%u\n", Dash.maxMessagesPerSecond());
    } else if (sscanf(line, "active %d", &n) == 1) {
      activeGraphs = constrain(n, 0, GRAPHS);
      Serial.printf("[stress] active=%d\n", activeGraphs);
    } else if (sscanf(line, "rate %f", &f) == 1) {
      // Rates are code-only in real use (PRD); changing them at runtime is just for measuring.
      for (int i = 0; i < GRAPHS; i++) graphEntries[i]->rate(f);
      Serial.printf("[stress] rate=%.1f\n", f);
    } else if (strcmp(line, "dump") == 0) {
#ifdef DASH_DEBUG_SENDLOG
      Dash.dumpSendLog(Serial);
#else
      Serial.println("[stress] build with -DDASH_DEBUG_SENDLOG for dump");
#endif
    }
  }
}

void loop() {
  uint32_t now = millis();
  for (int i = 0; i < activeGraphs; i++) graphValue[i] = sinf(now / 1000.0f * (1 + i * 0.1f));
  for (int i = 0; i < 4; i++) flags[i] = (now / (250 * (i + 1))) % 2;
  loops++;

  // Gamepad arrival stats: the BLE task sets written() on every gamepad packet.
  static uint32_t lastPad = 0, padCount = 0, padMaxGap = 0;
  if (CharacteristicGamepad.written()) {
    if (lastPad && now - lastPad > padMaxGap) padMaxGap = now - lastPad;
    lastPad = now;
    padCount++;
  }

  // Connection events (PestoLink.isConnected() = BLE link up AND gamepad packets valid).
  static bool wasConnected = false;
  static uint16_t lastPayload = 0;
  bool connected = PestoLink.isConnected();
  if (connected != wasConnected || Dash.linkPayload() != lastPayload) {
    Serial.printf("[event] %lu ms: gamepad-connected=%d payload=%u sent=%lu\n", (unsigned long)now, connected,
                  Dash.linkPayload(), (unsigned long)Dash.sentCount());
    wasConnected = connected;
    lastPayload = Dash.linkPayload();
  }

  uint32_t t0 = micros();
  Dash.update();
  uint32_t us = micros() - t0;
  static uint32_t worstUs = 0;
  if (us > worstUs) worstUs = us;

  handleSerial();

  static uint32_t lastPrint = 0;
  static long loopsAtPrint = 0;
  if (now - lastPrint >= 2000) {
    PestoDash::Stats st = Dash.takeStats();
    float secs = (now - lastPrint) / 1000.0f;
    Serial.printf("[stress] loops/s=%.0f payload=%u cap=%u sent=%lu dropped=%lu update_us_worst=%lu "
                  "pad/s=%.1f pad_max_gap_ms=%lu write_us_max=%lu radio_wait_us_max=%lu timeouts=%lu "
                  "radio_full_skips=%lu radio_max_pkts=%u\n",
                  (loops - loopsAtPrint) / secs, Dash.linkPayload(), Dash.maxMessagesPerSecond(),
                  (unsigned long)Dash.sentCount(), (unsigned long)Dash.droppedCount(), (unsigned long)worstUs,
                  padCount / secs, (unsigned long)padMaxGap, (unsigned long)st.writeMicrosMax,
                  (unsigned long)st.radioWaitMax, (unsigned long)st.radioWaitTimeouts,
                  (unsigned long)st.radioFullSkips, PestoDashLink::radioMaxPackets());
    lastPrint = now;
    loopsAtPrint = loops;
    worstUs = 0;
    padCount = 0;
    padMaxGap = 0;
  }
  delay(1);
}
