// Dashboard_Basic: your first PestoLink dashboard.
//
// No motors or sensors needed. It makes up some signals (a sine wave, a ramp, a counter,
// a blinking light), shows them on the dashboard, and adds a few values you can change.
//
// 1. Upload this sketch to any ESP32 (a NoU3 works).
// 2. Open the dashboard website in Chrome or Edge (see the library README), turn on
//    ⚙ → Dashboard (desktop), and connect to "DashBasic".
// 3. Click the "Tuning" group: change kP and press ✓ (or Enter), pick an Auto mode, flip the
//    toggle, press "Reset counter". Each change is applied inside Dash.update() and the
//    robot confirms it. "Auto" uses .disabledOnly(): the robot refuses it while enabled.
// 4. Press ENABLE / spacebar and watch the "Enabled" light follow PestoLink.isEnabled().
// 5. "Save to robot", unplug and replug: the saved values come back (badge says Saved).
//
// The Serial Monitor (115200) shows link statistics every 2 seconds.

#include <PestoLink-Receive.h>

float sine = 0;
float ramp = 0;
int counter = 0;          // seconds since start, or since "Reset counter" was pressed
uint32_t counterStartMs = 0;
bool blink = false;
float updateMicros = 0;
bool enabled = false;   // PestoLink.isEnabled(): the website's Enable button + heartbeat

// Tunables (normally these would live in your Config.h).
float kP = 0.42f;
int autoMode = 0;
bool fieldCentric = true;

void setup() {
  Serial.begin(115200);
  PestoLink.begin("DashBasic");

  // Watch: name, pointer to the variable, units. Then optional settings.
  Dash.graph("Sine", &sine).rate(20).group("Signals");
  Dash.graph("Ramp", &ramp).rate(5).group("Signals").graph("Sine");   // same plot as Sine
  Dash.indicator("Blink", &blink).group("Signals");
  Dash.readout("Counter", &counter).rate(2);
  Dash.readout("Dash.update() time", &updateMicros, "us").rate(2);
  Dash.indicator("Enabled", &enabled);

  // Tune: the website can change these (clamped to min..max on the robot).
  Dash.tune("kP", &kP, 0, 1, 0.001).group("Tuning");
  Dash.choice("Auto", &autoMode, {"None", "2 Piece", "Center"}).group("Tuning").disabledOnly();
  Dash.toggle("Field centric", &fieldCentric).group("Tuning");
  Dash.button("Reset counter", [] {
    counterStartMs = millis();
    Serial.println("[dash] button: Reset counter");
  }).group("Tuning");
}

void loop() {
  uint32_t now = millis();
  sine = sinf(2 * PI * now / 1000.0f);          // 1 Hz
  ramp = (now % 4000) / 4000.0f;                // 0 -> 1 every 4 s
  blink = (now / 500) % 2;
  counter = (now - counterStartMs) / 1000;
  // A real robot would drive while enabled and call NoU3.stopMotors() every loop while not.
  bool nowEnabled = PestoLink.isEnabled();
  if (nowEnabled != enabled) {
    // Logged at once (not every 2 s), with how old the last heartbeat was at that moment.
    Serial.printf("[dash] %lu ms: %s (last heartbeat %lu ms ago, connected=%d)\n", (unsigned long)now,
                  nowEnabled ? "ENABLED" : "DISABLED", (unsigned long)Dash.msSinceHeartbeat(),
                  (int)PestoLink.isConnected());
  }
  enabled = nowEnabled;

  uint32_t t0 = micros();
  Dash.update();                                // call this every loop
  updateMicros = micros() - t0;

  // Saved values: loaded at startup, saved or cleared from the website. Logged with how long
  // that Dash.update() took (writing flash pauses the loop briefly).
  static int lastSaved = -1;
  if ((int)Dash.usingSavedValues() != lastSaved) {
    lastSaved = Dash.usingSavedValues();
    Serial.printf("[dash] %lu ms: values = %s (kP=%.3f auto=%d fieldCentric=%d), update took %lu us\n",
                  (unsigned long)now, lastSaved ? "SAVED" : "CODE", kP, autoMode, (int)fieldCentric,
                  (unsigned long)updateMicros);
  }

  // Log every change the website makes, the moment Dash.update() applies it.
  static float lastKP = kP;
  static int lastAuto = autoMode;
  static bool lastFC = fieldCentric;
  if (kP != lastKP || autoMode != lastAuto || fieldCentric != lastFC) {
    Serial.printf("[dash] %lu ms: SET kP=%.3f auto=%d fieldCentric=%d (enabled=%d)\n", (unsigned long)now, kP,
                  autoMode, (int)fieldCentric, (int)enabled);
    lastKP = kP;
    lastAuto = autoMode;
    lastFC = fieldCentric;
  }

  static uint32_t lastPrint = 0;
  static uint32_t worstMicros = 0;
  static uint32_t loops = 0;
  loops++;
  if (updateMicros > worstMicros) worstMicros = updateMicros;
  if (now - lastPrint >= 2000) {
    PestoDash::Stats st = Dash.takeStats();
    Serial.printf("[dash] kP=%.3f auto=%d fieldCentric=%d counter=%d | enabled=%d loops/s=%lu payload=%u sent=%lu dropped=%lu update_us_worst=%lu | "
                  "writes=%lu write_us_max=%lu write_ms_total=%lu radio_wait_us_max=%lu timeouts=%lu\n",
                  kP, autoMode, (int)fieldCentric, counter,
                  (int)enabled, (unsigned long)(loops * 1000 / (now - lastPrint)), Dash.linkPayload(),
                  (unsigned long)Dash.sentCount(), (unsigned long)Dash.droppedCount(),
                  (unsigned long)worstMicros, (unsigned long)st.writes, (unsigned long)st.writeMicrosMax,
                  (unsigned long)(st.writeMicrosTotal / 1000), (unsigned long)st.radioWaitMax,
                  (unsigned long)st.radioWaitTimeouts);
    lastPrint = now;
    loops = 0;
    worstMicros = 0;
  }
  delay(5);
}
