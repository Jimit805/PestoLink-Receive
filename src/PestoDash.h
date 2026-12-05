#pragma once

// PestoLink Dash: a live dashboard for your robot in the PestoLink website.
//
// Register the variables you want to see or tune once in setup(), then call
// Dash.update() every loop(). The website builds its widgets from that list.
//
//   float shooterRpm;
//   void setup() {
//     PestoLink.begin("MyRobot");
//     Dash.graph("Shooter RPM", &shooterRpm, "rpm").rate(20).group("Shooter");
//   }
//   void loop() {
//     Dash.update();
//     ...
//   }
//
// Everything that reads or writes your variables happens inside Dash.update(), in the
// same task as loop(). The Bluetooth task only moves bytes, so you never need locks.
//
// Strings you pass (names, units, groups, options) are not copied: use string literals
// or other text that lives for the whole program.

#include <Arduino.h>
#include <initializer_list>
#include "PestoDashProtocol.h"
#include "PestoDashApply.h"   // internal: PestoDashApply::Target

#ifndef DASH_MAX_ENTRIES
#define DASH_MAX_ENTRIES 32   // how many things can be registered
#endif

// Register a tunable and remember its C++ name for the Config.h download, e.g.
//   DASH_TUNE(Config::shooterKp, 0, 1, 0.001);
// The widget is labelled with the part after the last "::" ("shooterKp"); use
// .label("Shooter kP") to change it.
#define DASH_TUNE(var, minValue, maxValue, stepValue) \
  Dash.tune(PestoDash::shortName(#var), &(var), (minValue), (maxValue), (stepValue)).varName(#var)

class PestoDash;

// One registered item. The registration functions return a reference to it so options
// can be chained: Dash.graph(...).rate(20).group("Shooter");
class DashEntry {
 public:
  DashEntry& rate(float hz);              // how often to send (readout/graph/indicator), default 10 Hz
  DashEntry& group(const char* tab);      // which tab it appears on (default "Other")
  DashEntry& graph(const char* graphName);// graphs with the same graph name share one plot
  DashEntry& units(const char* units);
  DashEntry& label(const char* name);     // change the displayed name
  DashEntry& varName(const char* name);   // C++ name for Config.h export (DASH_TUNE sets this)
  DashEntry& disabledOnly();              // robot refuses changes while enabled
  // Whole-number readouts only: show text instead of the number, e.g. a state machine:
  //   Dash.readout("Robot state", &stateIndex).labels({"Teleop", "Auto", "Disabled"});
  // The value picks the label (0 = first); values without a label show as the number.
  DashEntry& labels(std::initializer_list<const char*> texts);

 private:
  friend class PestoDash;
  enum PtrType : uint8_t { PT_NONE, PT_FLOAT, PT_DOUBLE, PT_INT, PT_LONG, PT_BOOL };

  uint8_t kind = 0;
  uint8_t valueType = 0;
  uint8_t flags = 0;
  PtrType ptrType = PT_NONE;
  void* ptr = nullptr;
  void (*callback)() = nullptr;
  uint16_t rate10 = 100;                  // Hz x 10
  uint8_t minRaw[4] = {0}, maxRaw[4] = {0}, stepRaw[4] = {0}, defaultRaw[4] = {0};
  const char* name = "";
  const char* unitsText = "";
  const char* groupText = "";
  const char* graphText = "";
  const char* varNameText = "";
  const char* options[PestoDashProtocol::MAX_OPTIONS] = {nullptr};
  uint8_t optionCount = 0;

  // Sending state, only touched inside Dash.update().
  uint32_t lastSentMs = 0;
  uint8_t lastRaw[4] = {0};
  bool everSent = false;
};

class PestoDash {
 public:
  // ---- Watch: values the website shows ----
  DashEntry& readout(const char* name, const float* value, const char* units = "");
  DashEntry& readout(const char* name, const double* value, const char* units = "");
  DashEntry& readout(const char* name, const int* value, const char* units = "");
  DashEntry& readout(const char* name, const long* value, const char* units = "");
  DashEntry& readout(const char* name, const bool* value, const char* units = "");

  DashEntry& graph(const char* name, const float* value, const char* units = "");
  DashEntry& graph(const char* name, const double* value, const char* units = "");
  DashEntry& graph(const char* name, const int* value, const char* units = "");
  DashEntry& graph(const char* name, const long* value, const char* units = "");

  DashEntry& indicator(const char* name, const bool* value);  // green/red light

  // ---- Control: values the website can change (applied in Dash.update()) ----
  DashEntry& tune(const char* name, float* value, float minValue, float maxValue, float step);
  DashEntry& tune(const char* name, double* value, double minValue, double maxValue, double step);
  DashEntry& tune(const char* name, int* value, long minValue, long maxValue, long step = 1);
  DashEntry& tune(const char* name, long* value, long minValue, long maxValue, long step = 1);
  DashEntry& choice(const char* name, int* index, std::initializer_list<const char*> options);
  DashEntry& toggle(const char* name, bool* value);
  DashEntry& button(const char* name, void (*onPress)());     // e.g. [] { NoU3.calibrateIMUs(); }

  // Call once per loop(). Applies website changes and sends due values.
  void update();

  // Diagnostics (for Serial prints while testing).
  uint16_t linkPayload() const;   // bytes per notification on this connection (MTU - 3)
  uint32_t droppedCount() const;  // DATA messages dropped because the send queue was full
  uint32_t sentCount() const;     // Dash Out messages sent since boot
  uint32_t msSinceHeartbeat() const; // since the website's last enable heartbeat (0xFFFFFFFF = none yet)

  // Bluetooth timing since the last call (then reset): how long PestoLink's writes blocked.
  struct Stats {
    uint32_t writes;           // BLE writes (Dash + telemetry + terminal)
    uint32_t writeMicrosMax;   // longest single write
    uint32_t writeMicrosTotal; // total time spent inside writes
    uint32_t radioWaitMax;     // longest wait for ArduinoBLE's send stream to empty
    uint32_t radioWaitTimeouts;// waits that gave up after ~20 ms
    uint32_t radioFullSkips;   // passes where sending waited because the radio was full
    uint32_t telemetryGapMax;  // longest time between two telemetry sends, ms (website: 1000 = "timeout?")
  };
  Stats takeStats();

  // Bandwidth cap for Dash messages (PRD L5). Set in robot code only, e.g. in setup().
  void setMaxMessagesPerSecond(uint16_t perSecond);
  uint16_t maxMessagesPerSecond() const;

#ifdef DASH_DEBUG_SENDLOG
  // Diagnostic builds only (-DDASH_DEBUG_SENDLOG): prints the last 256 BLE sends
  // (Dash messages with their seq, plus telemetry/terminal writes) to `out`.
  void dumpSendLog(Print& out);
#endif
  uint8_t entryCount() const { return _count; }

  // True when the tunables hold saved values: loaded at startup (saved by this same program)
  // or just saved from the website. False after "Clear saved" or when running code values.
  bool usingSavedValues() const { return _valuesSource == PestoDashProtocol::VALUES_SOURCE_SAVED; }

  // Used by DASH_TUNE: "Config::shooterKp" -> "shooterKp".
  static const char* shortName(const char* fullName);

 private:
  DashEntry& add(uint8_t kind, uint8_t valueType, DashEntry::PtrType ptrType, const void* ptr, const char* name);
  void readRaw(const DashEntry& e, uint8_t out[4]) const;
  void writeRaw(DashEntry& e, const uint8_t in[4]);
  void applySet(uint8_t requestId, uint8_t id, const uint8_t value[4]);
  void applyPress(uint8_t requestId, uint8_t id);
  void sendAck(uint8_t requestId, uint8_t id, uint8_t status, const uint8_t value[4]);
  uint16_t encodeBody(const DashEntry& e, uint8_t* out) const;
  uint32_t computeSchemaHash() const;
  void handleIncoming(const uint8_t* data, uint8_t len);
  void resetLinkState();
  void pumpSchema(uint16_t payload);
  void collectData(uint32_t now, uint16_t payload);
  void maybeSendStatus(uint32_t now);
  static PestoDashApply::Target targetOf(const DashEntry& e, bool hasVariable);
  static const char* saveName(const DashEntry& e);
  bool isSaveable(const DashEntry& e) const;
  void loadSaved();
  uint8_t saveToFlash(uint32_t unixTime);
  uint8_t clearSaved();

  DashEntry _entries[DASH_MAX_ENTRIES];
  uint8_t _count = 0;

  // Link state (reset on every connect/disconnect).
  uint32_t _seenEpoch = 0;
  bool _active = false;           // website asked for the schema on this connection
  enum SchemaStage : uint8_t { SCHEMA_IDLE, SCHEMA_HELLO, SCHEMA_PARTS, SCHEMA_END, SCHEMA_DONE };
  SchemaStage _schemaStage = SCHEMA_IDLE;
  uint8_t _schemaEntry = 0;
  uint8_t _schemaPart = 0;
  uint32_t _schemaHash = 0;
  uint32_t _lastStatusMs = 0;
  bool _statusEnabledSent = false;   // "enabled" in the last STATUS we queued
  uint8_t _statusSourceSent = 0;     // ...and its values source and saved time
  uint32_t _statusTimeSent = 0;

  // Save to flash (PRD §8).
  bool _savedLoaded = false;         // loadSaved() ran (on the first update())
  uint8_t _valuesSource = PestoDashProtocol::VALUES_SOURCE_CODE;
  uint32_t _savedTime = 0;

  // Update-rate measurement for STATUS.
  uint32_t _rateWindowStart = 0;
  uint16_t _rateCount = 0;
  uint16_t _updateRate = 0;
};

extern PestoDash Dash;
