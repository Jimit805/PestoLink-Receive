// Unit test for SET / PRESS decisions (src/PestoDashApply.h). Run: extras/tests/host/run.sh

#include <cstdio>
#include <cstring>
#include <cmath>
#include <limits>
#include "../../../src/PestoDashApply.h"

using namespace PestoDashApply;

static int failures = 0;
#define CHECK(cond)                                                       \
  do {                                                                    \
    if (!(cond)) {                                                        \
      std::printf("FAIL line %d: %s\n", __LINE__, #cond);                 \
      failures++;                                                         \
    }                                                                     \
  } while (0)

static void rawF(uint8_t out[4], float f) { std::memcpy(out, &f, 4); }
static void rawI(uint8_t out[4], int32_t i) { std::memcpy(out, &i, 4); }

static Target numberF(float lo, float hi, uint8_t flags = 0) {
  Target t = {};
  t.kind = KIND_TUNE_NUMBER; t.valueType = VT_F32; t.flags = flags; t.hasVariable = true;
  rawF(t.minRaw, lo); rawF(t.maxRaw, hi);
  return t;
}
static Target numberI(int32_t lo, int32_t hi) {
  Target t = {};
  t.kind = KIND_TUNE_NUMBER; t.valueType = VT_I32; t.hasVariable = true;
  rawI(t.minRaw, lo); rawI(t.maxRaw, hi);
  return t;
}

static Decision setF(const Target& t, float v, bool enabled = false) {
  uint8_t r[4]; rawF(r, v);
  return decideSet(true, t, r, enabled);
}
static Decision setI(const Target& t, int32_t v, bool enabled = false) {
  uint8_t r[4]; rawI(r, v);
  return decideSet(true, t, r, enabled);
}

int main() {
  // Float in range: applied unchanged.
  {
    Decision d = setF(numberF(0, 1), 0.42f);
    CHECK(d.status == STATUS_OK && d.write && f32(d.raw) == 0.42f);
  }
  // PROTOCOL.md §8 example: 0.42 into a 0..0.4 tunable -> CLAMPED to 0.4.
  {
    Decision d = setF(numberF(0, 0.4f), 0.42f);
    CHECK(d.status == STATUS_CLAMPED && d.write && f32(d.raw) == 0.4f);
    d = setF(numberF(-1, 1), -5);
    CHECK(d.status == STATUS_CLAMPED && f32(d.raw) == -1.0f);
  }
  // Exactly at the limit is OK, not CLAMPED.
  {
    CHECK(setF(numberF(0, 1), 1.0f).status == STATUS_OK);
    CHECK(setF(numberF(0, 1), 0.0f).status == STATUS_OK);
  }
  // NaN and infinity are rejected, nothing written.
  {
    Decision d = setF(numberF(0, 1), std::numeric_limits<float>::quiet_NaN());
    CHECK(d.status == STATUS_REJECTED_INVALID && !d.write);
    d = setF(numberF(0, 1), std::numeric_limits<float>::infinity());
    CHECK(d.status == STATUS_REJECTED_INVALID && !d.write);
  }
  // Integers clamp too (including negative ranges).
  {
    CHECK(setI(numberI(-10, 10), 3).status == STATUS_OK);
    Decision d = setI(numberI(-10, 10), 99);
    CHECK(d.status == STATUS_CLAMPED && i32(d.raw) == 10);
    d = setI(numberI(-10, 10), -99);
    CHECK(d.status == STATUS_CLAMPED && i32(d.raw) == -10);
  }
  // Dropdown: valid index OK; out of range is INVALID (not rounded to the nearest option).
  {
    Target t = {};
    t.kind = KIND_CHOICE; t.valueType = VT_I32; t.optionCount = 3; t.hasVariable = true;
    rawI(t.minRaw, 0); rawI(t.maxRaw, 2);
    CHECK(setI(t, 2).status == STATUS_OK);
    Decision d = setI(t, 3);
    CHECK(d.status == STATUS_REJECTED_INVALID && !d.write);
    CHECK(setI(t, -1).status == STATUS_REJECTED_INVALID);
  }
  // Toggle: byte 0 nonzero = true (matches the website), stored as exactly 1/0.
  {
    Target t = {};
    t.kind = KIND_TOGGLE; t.valueType = VT_BOOL; t.hasVariable = true;
    uint8_t on[4] = {7, 9, 9, 9}, off[4] = {0, 0, 0, 0};
    Decision d = decideSet(true, t, on, false);
    CHECK(d.status == STATUS_OK && d.raw[0] == 1 && d.raw[1] == 0 && d.raw[3] == 0);
    d = decideSet(true, t, off, false);
    CHECK(d.status == STATUS_OK && d.raw[0] == 0);
  }
  // disabledOnly: refused while enabled (nothing written), accepted while disabled.
  {
    Target t = numberF(0, 1, FLAG_DISABLED_ONLY);
    Decision d = setF(t, 0.5f, true);
    CHECK(d.status == STATUS_REJECTED_ENABLED && !d.write);
    CHECK(setF(t, 0.5f, false).status == STATUS_OK);
    // Without the flag, enabled doesn't matter.
    CHECK(setF(numberF(0, 1), 0.5f, true).status == STATUS_OK);
  }
  // Not tunable / unknown id / no variable -> INVALID.
  {
    uint8_t r[4] = {0};
    Target t = numberF(0, 1);
    CHECK(decideSet(false, t, r, false).status == STATUS_REJECTED_INVALID);
    t.kind = KIND_GRAPH;
    CHECK(decideSet(true, t, r, false).status == STATUS_REJECTED_INVALID);
    t.kind = KIND_BUTTON;
    CHECK(decideSet(true, t, r, false).status == STATUS_REJECTED_INVALID);
    t = numberF(0, 1);
    t.hasVariable = false;
    CHECK(decideSet(true, t, r, false).status == STATUS_REJECTED_INVALID);
  }
  // PRESS.
  {
    CHECK(decidePress(true, KIND_BUTTON, 0, true, false) == STATUS_OK);
    CHECK(decidePress(true, KIND_BUTTON, 0, true, true) == STATUS_OK);
    CHECK(decidePress(true, KIND_BUTTON, FLAG_DISABLED_ONLY, true, true) == STATUS_REJECTED_ENABLED);
    CHECK(decidePress(true, KIND_BUTTON, FLAG_DISABLED_ONLY, true, false) == STATUS_OK);
    CHECK(decidePress(true, KIND_TUNE_NUMBER, 0, true, false) == STATUS_REJECTED_INVALID);
    CHECK(decidePress(false, KIND_BUTTON, 0, true, false) == STATUS_REJECTED_INVALID);
    CHECK(decidePress(true, KIND_BUTTON, 0, false, false) == STATUS_REJECTED_INVALID);
  }

  if (failures) {
    std::printf("%d check(s) failed\n", failures);
    return 1;
  }
  std::printf("apply_test: all checks passed\n");
  return 0;
}
