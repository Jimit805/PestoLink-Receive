#pragma once

// A small PID controller for turning a robot to a heading, in degrees.
// Plain C++ (no Arduino calls) so it can be tested on a computer:
// see extras/tests/host/heading_pid_test.cpp.

#include <math.h>

// Angle difference folded into -180..180, so "350° to 10°" is +20°, not -340°.
inline float wrapDegrees(float a) {
  a = fmodf(a + 180.0f, 360.0f);
  if (a < 0) a += 360.0f;
  return a - 180.0f;
}

struct HeadingPid {
  float kP = 0, kI = 0, kD = 0;
  float limit = 1;         // output is kept within -limit..limit
  static constexpr float RATE_SMOOTHING = 0.5f;   // 1 = no smoothing

  // Read-only, for graphs and readouts.
  float error = 0;         // target - heading, degrees (wrapped)
  float rate = 0;          // how fast the heading is changing, degrees/s
  float output = 0;

  // Forget the past: call when the robot gets enabled, or the driver takes over.
  void reset() {
    integral = 0;
    haveLast = false;
    rate = 0;
    output = 0;
  }

  // One step. dtSeconds = time since the last call.
  float update(float targetDeg, float headingDeg, float dtSeconds) {
    error = wrapDegrees(targetDeg - headingDeg);
    // A long gap (or the first call) makes the D and I terms meaningless: skip them once.
    bool dtOk = haveLast && dtSeconds > 0 && dtSeconds < 0.1f;
    // D uses how fast the heading moves, not how fast the error moves, so changing the
    // target (a +90° step) doesn't cause a sudden kick.
    // The gyro angle updates ~100 times/s in small steps, so the raw rate is noisy; average
    // it with the previous value (a simple low-pass filter) before using it.
    float rawRate = dtOk ? wrapDegrees(headingDeg - lastHeading) / dtSeconds : 0;
    rate = dtOk ? rate + RATE_SMOOTHING * (rawRate - rate) : 0;
    lastHeading = headingDeg;
    haveLast = true;

    float p = kP * error;
    float d = -kD * rate;
    if (kI > 0 && dtOk) {
      integral += error * dtSeconds;
      // Anti-windup: the I term alone can never ask for more than the output limit.
      float maxIntegral = limit / kI;
      if (integral > maxIntegral) integral = maxIntegral;
      if (integral < -maxIntegral) integral = -maxIntegral;
    } else if (kI <= 0) {
      integral = 0;       // kI set to 0 from the dashboard: drop what was stored
    }
    float out = p + kI * integral + d;
    if (out > limit) out = limit;
    if (out < -limit) out = -limit;
    output = out;
    return out;
  }

 private:
  float integral = 0;
  float lastHeading = 0;
  bool haveLast = false;
};
