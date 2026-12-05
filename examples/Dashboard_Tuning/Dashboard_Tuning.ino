/**
 * PestoLink Dashboard example: tune a heading PID live, with a real Enable/Disable.
 *
 * What it does
 *   - Arcade drive from the gamepad, like PestoLink_ArcadeBot.
 *   - "Hold heading": when you let go of the turn stick, a PID loop keeps the robot
 *     pointing the same way, using the NoU3's built-in gyro (no extra sensors).
 *   - The Turn buttons on the dashboard swing the target by 45/90/180°, so you can watch
 *     the PID's step response on the "Heading" graph while you tune kP / kI / kD.
 *   - The robot only moves while the website says ENABLED. Spacebar disables.
 *
 * How to tune (robot on the floor with room to turn, or wheels off the ground):
 *   1. Connect with the dashboard website (see the library README), click the "Turn PID"
 *      group, press ENABLE.
 *   2. Press "Turn +". The robot should turn toward the yellow Target line.
 *      If it turns the WRONG way: disable, flip "reverseTurn", enable again.
 *   3. Raise turnKp until it gets there quickly and wobbles a little, then add turnKd
 *      until the wobble stops. Add a small turnKi only if it stops short of the target.
 *   Each change is sent only when you press its confirm button (or Enter).
 *   4. Happy with it? "Save to robot" keeps the values through power cycles, and
 *      "Config.h ⬇" downloads a Config.h with them: replace this sketch's Config.h with it
 *      and upload, so the tuned values become the code values.
 *
 * The Serial Monitor (115200) prints the PID values and Bluetooth health twice a second.
 */

#include <PestoLink-Receive.h>
#include <Alfredo_NoU3.h>
#include "Config.h"
#include "HeadingPid.h"

NoU_Motor frontLeftMotor(1);
NoU_Motor frontRightMotor(2);
NoU_Motor rearLeftMotor(3);
NoU_Motor rearRightMotor(4);
NoU_Drivetrain drivetrain(&frontLeftMotor, &frontRightMotor, &rearLeftMotor, &rearRightMotor);

HeadingPid pid;

// Values shown on the dashboard. Dash reads them inside Dash.update(), so plain
// variables are fine (no locks needed).
float headingDeg = 0;
float targetDeg = 0;
float turnOutput = 0;
float batteryVolts = 0;
bool enabled = false;
bool onTarget = false;
bool driverTurning = false;

const float STEP_DEGREES[] = {45, 90, 180};

void setup() {
  Serial.begin(115200);
  PestoLink.begin("DashTuning");   // change this to your robot's name
  NoU3.begin();
  NoU3.calibrateIMUs();            // keep the robot still for ~2 s after power-on

  frontLeftMotor.setInverted(false);
  frontRightMotor.setInverted(true);
  rearLeftMotor.setInverted(false);
  rearRightMotor.setInverted(true);

  // Watch. Heading and Target share one graph, so you see the step response.
  Dash.graph("Heading", &headingDeg, "deg").rate(25).group("Turn PID");
  Dash.graph("Target", &targetDeg, "deg").rate(25).group("Turn PID").graph("Heading");
  Dash.graph("Turn output", &turnOutput).rate(25).group("Turn PID");
  Dash.indicator("On target", &onTarget).group("Turn PID");
  Dash.indicator("Enabled", &enabled);
  Dash.indicator("Driver turning", &driverTurning);
  Dash.readout("Battery", &batteryVolts, "V").rate(2);

  // Tune. DASH_TUNE also remembers the C++ name ("Config::turnKp") for the Config.h download.
  DASH_TUNE(Config::turnKp, 0, 0.2, 0.001).label("kP").group("Turn PID");
  DASH_TUNE(Config::turnKi, 0, 0.05, 0.0005).label("kI").group("Turn PID");
  DASH_TUNE(Config::turnKd, 0, 0.02, 0.0001).label("kD").group("Turn PID");
  DASH_TUNE(Config::maxTurn, 0, 1, 0.05).label("Max turn").group("Turn PID");
  DASH_TUNE(Config::driveScale, 0, 1, 0.05).label("Drive scale").group("Drive");
  Dash.toggle("Hold heading", &Config::holdHeading).varName("Config::holdHeading").group("Drive");
  // Flipping the turn direction while the robot is moving would make it spin away, so the
  // robot refuses this change unless it is disabled.
  Dash.toggle("Reverse turn", &Config::reverseTurn).varName("Config::reverseTurn").group("Turn PID").disabledOnly();
  Dash.choice("Turn step", &Config::turnStep, {"45°", "90°", "180°"}).varName("Config::turnStep").group("Turn PID");

  // Buttons run inside Dash.update(), in the same task as loop().
  Dash.button("Turn +", [] { targetDeg = wrapDegrees(targetDeg + STEP_DEGREES[Config::turnStep]); }).group("Turn PID");
  Dash.button("Turn -", [] { targetDeg = wrapDegrees(targetDeg - STEP_DEGREES[Config::turnStep]); }).group("Turn PID");
  // calibrateIMUs() takes ~2 s and needs the robot still; nothing would update the motors
  // meanwhile, so only allow it while disabled.
  Dash.button("Zero heading", [] {
    NoU3.calibrateIMUs();
    targetDeg = 0;
    pid.reset();
  }).group("Turn PID").disabledOnly();
}

void loop() {
  Dash.update();                    // apply confirmed changes and button presses, send values

  // The gyro angle updates about 100 times a second, so the PID runs at that speed too
  // (every 10 ms). Dash.update() above still runs every loop.
  static uint32_t lastMicros = micros();
  uint32_t nowMicros = micros();
  bool pidStep = nowMicros - lastMicros >= 10000;
  float dt = (nowMicros - lastMicros) * 1e-6f;
  if (pidStep) lastMicros = nowMicros;

  headingDeg = NoU3.yaw * RAD_TO_DEG;   // -180..180, 0 = heading at power-on / Zero heading
  if (pidStep) {
    batteryVolts = NoU3.getBatteryVoltage();
    PestoLink.printBatteryVoltage(batteryVolts);
  }

  // The robot only moves while ENABLED: the website's button, plus a heartbeat in the
  // last 500 ms. Spacebar, closing the tab or losing Bluetooth all make this false.
  enabled = PestoLink.isEnabled();
  static bool wasEnabled = false;
  if (enabled && !wasEnabled) {
    // Just enabled: aim where the robot already points, and forget the old I term,
    // so it doesn't lurch.
    targetDeg = headingDeg;
    pid.reset();
  }
  wasEnabled = enabled;

  if (enabled) {
    float throttle = -PestoLink.getAxis(1) * Config::driveScale;
    float stick = PestoLink.getAxis(0);
    driverTurning = fabsf(stick) > 0.1f;
    float rotation;
    if (driverTurning || !Config::holdHeading) {
      // The driver is turning: follow the stick, and hold the new heading on release.
      rotation = stick * Config::driveScale;
      targetDeg = headingDeg;
      pid.reset();
      turnOutput = 0;
    } else {
      pid.kP = Config::turnKp;
      pid.kI = Config::turnKi;
      pid.kD = Config::turnKd;
      pid.limit = Config::maxTurn;
      if (pidStep) turnOutput = pid.update(targetDeg, headingDeg, dt);
      rotation = Config::reverseTurn ? -turnOutput : turnOutput;
    }
    drivetrain.arcadeDrive(throttle, rotation);
    NoU3.setServiceLight(LIGHT_ENABLED);
  } else {
    NoU3.stopMotors();              // every loop while disabled: one call isn't enough
    NoU3.setServiceLight(LIGHT_DISABLED);
    pid.reset();
    turnOutput = 0;
    driverTurning = false;
  }

  onTarget = fabsf(wrapDegrees(targetDeg - headingDeg)) < 2.0f && fabsf(pid.rate) < 10.0f;

  // The same numbers on the USB serial monitor (115200), twice a second.
  static uint32_t lastPrint = 0;
  if (millis() - lastPrint >= 500) {
    lastPrint = millis();
    Serial.printf("enabled=%d heading=%.1f target=%.1f output=%.2f kP=%.4f kI=%.4f kD=%.4f max=%.2f reverse=%d\n",
                  (int)enabled, headingDeg, targetDeg, turnOutput, Config::turnKp, Config::turnKi, Config::turnKd,
                  Config::maxTurn, (int)Config::reverseTurn);
    // Bluetooth health: the website says "timeout?" if telemetry gaps reach 1000 ms.
    PestoDash::Stats st = Dash.takeStats();
    static uint32_t lastSent = 0;
    uint32_t sent = Dash.sentCount();
    Serial.printf("link: dash=%lu msg/s telemetryGapMax=%lu ms radioFull=%lu heartbeatAge=%lu ms\n",
                  (unsigned long)((sent - lastSent) * 2), (unsigned long)st.telemetryGapMax,
                  (unsigned long)st.radioFullSkips, (unsigned long)Dash.msSinceHeartbeat());
    lastSent = sent;
  }
}
