#pragma once

// Decides what to do with a SET from the website (PROTOCOL.md §6, §5.5.1): reject it,
// apply it as-is, or apply it clamped to min/max. Internal to PestoDash.
//
// Plain C++ with no Arduino or Bluetooth code, so it can be unit-tested on a computer
// (extras/tests/host/apply_test.cpp). It only works on the 4 raw value bytes; actually
// writing the user's variable happens in PestoDash.cpp, inside Dash.update().

#include <stdint.h>
#include <string.h>
#include <math.h>
#include "PestoDashProtocol.h"

namespace PestoDashApply {

using namespace PestoDashProtocol;

// What the robot knows about one tunable entry.
struct Target {
  uint8_t kind;
  uint8_t valueType;
  uint8_t flags;
  uint8_t optionCount;     // CHOICE only
  bool hasVariable;        // registered with a real pointer
  uint8_t minRaw[4];
  uint8_t maxRaw[4];
};

struct Decision {
  uint8_t status;          // STATUS_OK / CLAMPED / REJECTED_ENABLED / REJECTED_INVALID
  bool write;              // true = store `raw` into the variable
  uint8_t raw[4];          // the value to store (after clamping), in the entry's value type
};

inline float f32(const uint8_t r[4]) { float f; memcpy(&f, r, 4); return f; }
inline int32_t i32(const uint8_t r[4]) { int32_t i; memcpy(&i, r, 4); return i; }

inline bool isTunable(uint8_t kind) {
  return kind == KIND_TUNE_NUMBER || kind == KIND_CHOICE || kind == KIND_TOGGLE;
}

// `entryExists` is false for an id the robot never registered.
inline Decision decideSet(bool entryExists, const Target& t, const uint8_t value[4], bool robotEnabled) {
  Decision d = {STATUS_REJECTED_INVALID, false, {0, 0, 0, 0}};
  if (!entryExists || !isTunable(t.kind) || !t.hasVariable) return d;
  if ((t.flags & FLAG_DISABLED_ONLY) && robotEnabled) {
    d.status = STATUS_REJECTED_ENABLED;
    return d;
  }
  memcpy(d.raw, value, 4);
  bool clamped = false;
  switch (t.valueType) {
    case VT_F32: {
      float v = f32(value);
      if (!isfinite(v)) return d;                 // NaN / infinity
      const float lo = f32(t.minRaw), hi = f32(t.maxRaw);
      if (v < lo) { v = lo; clamped = true; }
      if (v > hi) { v = hi; clamped = true; }
      memcpy(d.raw, &v, 4);
      break;
    }
    case VT_I32: {
      int32_t v = i32(value);
      if (t.kind == KIND_CHOICE) {
        // A dropdown index outside the list is a mistake, not something to round off.
        if (v < 0 || v >= (int32_t)t.optionCount) return d;
        break;
      }
      const int32_t lo = i32(t.minRaw), hi = i32(t.maxRaw);
      if (v < lo) { v = lo; clamped = true; }
      if (v > hi) { v = hi; clamped = true; }
      memcpy(d.raw, &v, 4);
      break;
    }
    case VT_BOOL:
      // Same rule as the website's decoder: first byte 0 = false, anything else = true.
      d.raw[0] = value[0] != 0 ? 1 : 0;
      d.raw[1] = d.raw[2] = d.raw[3] = 0;
      break;
    default:
      return d;
  }
  d.status = clamped ? STATUS_CLAMPED : STATUS_OK;
  d.write = true;
  return d;
}

// A saved value being loaded on boot (PRD §8): the same checks as a SET from the website
// (clamped to the current min/max; NaN or a dropdown index that no longer exists is skipped),
// but never refused for being enabled. A value saved as a different type is skipped too.
// Returns true and fills `out` if the value should be written.
inline bool decideLoad(const Target& t, uint8_t savedType, const uint8_t saved[4], uint8_t out[4]) {
  if (savedType != t.valueType) return false;
  const Decision d = decideSet(true, t, saved, false);
  if (!d.write) return false;
  memcpy(out, d.raw, 4);
  return true;
}

// PRESS on a BUTTON: OK (run the callback), REJECTED_ENABLED or REJECTED_INVALID.
inline uint8_t decidePress(bool entryExists, uint8_t kind, uint8_t flags, bool hasCallback, bool robotEnabled) {
  if (!entryExists || kind != KIND_BUTTON || !hasCallback) return STATUS_REJECTED_INVALID;
  if ((flags & FLAG_DISABLED_ONLY) && robotEnabled) return STATUS_REJECTED_ENABLED;
  return STATUS_OK;
}

}  // namespace PestoDashApply
