// Host test for examples/Dashboard_Tuning/HeadingPid.h (the example's PID loop).
#include "../../../examples/Dashboard_Tuning/HeadingPid.h"
#include <cstdio>
#include <cstdlib>

static int failures = 0;
#define CHECK(cond)                                                   \
  do {                                                                \
    if (!(cond)) {                                                    \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);     \
      failures++;                                                     \
    }                                                                 \
  } while (0)
static bool near(float a, float b, float tol = 1e-3f) { return fabsf(a - b) <= tol; }

// A toy robot: turn rate (deg/s) = 360 * output, with heading wrapped to -180..180.
struct Plant {
  float heading = 0;
  void step(float output, float dt) { heading = wrapDegrees(heading + 360.0f * output * dt); }
};

int main() {
  // wrapDegrees
  CHECK(near(wrapDegrees(0), 0));
  CHECK(near(wrapDegrees(190), -170));
  CHECK(near(wrapDegrees(-190), 170));
  CHECK(near(wrapDegrees(720 + 30), 30));
  CHECK(near(wrapDegrees(10 - 350), 20));          // 350° -> 10° is a +20° turn
  CHECK(wrapDegrees(180) >= -180 && wrapDegrees(180) <= 180);

  // P only, first call: output = kP * error, sign follows the error, wraps the short way.
  {
    HeadingPid p; p.kP = 0.01f; p.limit = 1;
    CHECK(near(p.update(30, 0, 0.01f), 0.3f));
    p.reset();
    CHECK(near(p.update(-30, 0, 0.01f), -0.3f));
    p.reset();
    CHECK(near(p.update(10, 350, 0.01f), 0.2f));     // 20° to the left, not 340° right
    CHECK(near(p.error, 20));
  }
  // Output limit.
  {
    HeadingPid p; p.kP = 1; p.limit = 0.6f;
    CHECK(near(p.update(90, 0, 0.01f), 0.6f));
    CHECK(near(p.update(-90, 0, 0.01f), -0.6f));
  }
  // D uses the heading's rate, not the error's: a target step causes no kick, motion is damped.
  {
    HeadingPid p; p.kD = 0.01f; p.limit = 1;
    p.update(0, 0, 0.01f);
    CHECK(near(p.update(90, 0, 0.01f), 0));          // target jumped, heading didn't
    float out = p.update(90, 1, 0.01f);              // moving +100 deg/s (smoothed to 50)
    CHECK(out < 0);                                  // D pushes against the motion
    CHECK(near(p.rate, 50, 0.01f));
    p.update(90, 179, 0.01f);
    float r = p.update(90, -179, 0.01f);             // crossing ±180 is +2°, not -358°
    (void)r;
    CHECK(p.rate > 0);
  }
  // Long gap (or first call): no D, no I that step.
  {
    HeadingPid p; p.kD = 0.01f; p.kI = 0.1f; p.limit = 1;
    p.update(10, 0, 0.01f);
    CHECK(near(p.update(10, 50, 0.5f), 0));          // dt too long: D and I skipped
    CHECK(near(p.rate, 0));
  }
  // I accumulates, is limited (anti-windup), and is dropped when kI becomes 0.
  {
    HeadingPid p; p.kI = 0.1f; p.limit = 0.5f;
    p.update(10, 0, 0.01f);                          // first call: no I yet
    float o = p.update(10, 0, 0.01f);
    CHECK(near(o, 0.1f * 10 * 0.01f));
    for (int i = 0; i < 100000; i++) p.update(10, 0, 0.01f);
    CHECK(near(p.output, 0.5f));
    // Error reverses: with anti-windup it reacts within a short time, not after minutes.
    int steps = 0;
    while (p.update(-10, 0, 0.01f) > 0 && steps < 10000) steps++;
    CHECK(steps < 600);
    p.kI = 0;
    p.update(-10, 0, 0.01f);
    p.kI = 0.1f;
    p.update(10, 0, 0.01f);
    CHECK(near(p.output, 0.1f * 10 * 0.01f));         // stored I was dropped
  }
  // reset() forgets everything.
  {
    HeadingPid p; p.kI = 0.1f; p.kD = 0.01f; p.limit = 1;
    for (int i = 0; i < 100; i++) p.update(10, i * 0.1f, 0.01f);
    p.reset();
    CHECK(near(p.output, 0) && near(p.rate, 0));
    CHECK(near(p.update(10, 0, 0.01f), 0));          // first call after reset: no I, no D
  }
  // Closed loop on the toy robot: reaches a +90° step and settles, no runaway.
  {
    HeadingPid p; p.kP = 0.02f; p.kD = 0.001f; p.limit = 0.6f;
    Plant robot;
    float target = 90;
    for (int i = 0; i < 300; i++) robot.step(p.update(target, robot.heading, 0.01f), 0.01f);
    CHECK(near(robot.heading, 90, 1.0f));
    target = wrapDegrees(target + 180);              // -90, across ±180
    for (int i = 0; i < 300; i++) robot.step(p.update(target, robot.heading, 0.01f), 0.01f);
    CHECK(near(robot.heading, -90, 1.0f));
  }

  if (failures) {
    std::printf("heading_pid_test: %d failure(s)\n", failures);
    return 1;
  }
  std::printf("heading_pid_test: all checks passed\n");
  return 0;
}
