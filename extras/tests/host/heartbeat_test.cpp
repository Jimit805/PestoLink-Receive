// Unit test for the Enable/Disable heartbeat logic (src/PestoDashHeartbeat.h).
// Runs on a normal computer, no robot needed:
//
//   extras/tests/host/run.sh
//
// Plain asserts, no test framework, so it builds with any C++11 compiler.

#include <cstdio>
#include <cstdlib>
#include "../../../src/PestoDashHeartbeat.h"

using PestoDashHeartbeat::State;
using PestoDashHeartbeat::TIMEOUT_MS;

static int failures = 0;
#define CHECK(cond)                                                       \
  do {                                                                    \
    if (!(cond)) {                                                        \
      std::printf("FAIL line %d: %s\n", __LINE__, #cond);                 \
      failures++;                                                         \
    }                                                                     \
  } while (0)

// CONTROL message bytes: [0x84][seq][enable][counter]
static bool control(State& s, uint8_t enable, uint8_t counter, uint32_t now) {
  const uint8_t msg[4] = {0x84, 0, enable, counter};
  return s.onMessage(msg, 4, now);
}

int main() {
  // Starts disabled, even right after boot (millis() near 0).
  {
    State s;
    CHECK(!s.received);
    CHECK(!s.enabledAt(0));
    CHECK(!s.enabledAt(100));
  }
  // Enable heartbeat -> enabled; stays enabled up to exactly 500 ms, then times out.
  {
    State s;
    CHECK(control(s, 1, 7, 1000));
    CHECK(s.enabledAt(1000));
    CHECK(s.enabledAt(1000 + TIMEOUT_MS));
    CHECK(!s.enabledAt(1000 + TIMEOUT_MS + 1));
    CHECK(s.counter == 7);
  }
  // A fresh heartbeat extends it.
  {
    State s;
    control(s, 1, 1, 1000);
    control(s, 1, 2, 1400);
    CHECK(s.enabledAt(1800));
    CHECK(!s.enabledAt(1901));
  }
  // Disable heartbeat wins immediately, however recent the enable was.
  {
    State s;
    control(s, 1, 1, 1000);
    control(s, 0, 2, 1010);
    CHECK(!s.enabledAt(1010));
    CHECK(s.counter == 2);
  }
  // Only exactly 1 enables (fail safe on garbage).
  {
    State s;
    control(s, 2, 1, 1000);
    CHECK(!s.enabledAt(1000));
    control(s, 0xFF, 1, 1000);
    CHECK(!s.enabledAt(1000));
  }
  // Other message types and short messages are not CONTROL and change nothing.
  {
    State s;
    control(s, 1, 9, 1000);
    const uint8_t set[8] = {0x82, 0, 1, 2, 0, 0, 0, 0};
    CHECK(!s.onMessage(set, 8, 1200));
    const uint8_t shortCtl[3] = {0x84, 0, 1};
    CHECK(!s.onMessage(shortCtl, 3, 1200));
    CHECK(s.counter == 9 && s.atMs == 1000);
  }
  // reset() (new connection / disconnect) disables.
  {
    State s;
    control(s, 1, 1, 1000);
    s.reset();
    CHECK(!s.enabledAt(1000));
    CHECK(!s.enabledAt(1001));
    CHECK(s.received && s.atMs == 1000);   // timing kept for diagnostics
  }
  // millis() wrapping past 2^32 (after ~49.7 days) doesn't break the timeout.
  {
    State s;
    const uint32_t nearWrap = 0xFFFFFF00u;
    control(s, 1, 1, nearWrap);
    CHECK(s.enabledAt(nearWrap + 100));          // not wrapped yet, but heartbeat + 500 has
    CHECK(s.enabledAt(nearWrap + 300));          // wrapped to a small number
    CHECK(!s.enabledAt(nearWrap + TIMEOUT_MS + 1));
  }

  if (failures) {
    std::printf("%d check(s) failed\n", failures);
    return 1;
  }
  std::printf("heartbeat_test: all checks passed\n");
  return 0;
}
