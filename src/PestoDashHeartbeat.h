#pragma once

// The Enable/Disable heartbeat (PRD §7, PROTOCOL.md §6 CONTROL). Internal; robot code
// uses PestoLink.isEnabled() instead.
//
// The website sends a CONTROL message every 100 ms saying "enabled" or "disabled".
// The robot counts as enabled only while those messages keep saying "enabled" AND keep
// arriving: if none arrives for more than 500 ms (tab closed, laptop Bluetooth off,
// page frozen), the robot is disabled automatically.
//
// This file is plain C++ with no Arduino or Bluetooth code, so its logic can be unit-tested
// on a computer (extras/tests/host/heartbeat_test.cpp). Locking is the caller's job.

#include <stdint.h>
#include "PestoDashProtocol.h"

namespace PestoDashHeartbeat {

constexpr uint32_t TIMEOUT_MS = 500;   // PRD §7: disabled within 500 ms of the last heartbeat

struct State {
  bool received = false;   // any CONTROL on this connection yet? (diagnostics only)
  bool enable = false;     // what the most recent CONTROL said (false until one arrives)
  uint8_t counter = 0;     // its heartbeat counter (echoed back in STATUS)
  uint32_t atMs = 0;       // millis() when it arrived

  // New connection or disconnect: disabled until a new "enable" heartbeat arrives.
  // The arrival time is kept on purpose, so diagnostics can still say how long before a
  // disconnect the last heartbeat came (Dash.msSinceHeartbeat()).
  void reset() { enable = false; }

  // Handles one Dash In message if it's a CONTROL. Returns true if it was one.
  // Only the exact value 1 means "enable"; anything else counts as disabled (fail safe).
  bool onMessage(const uint8_t* d, uint8_t len, uint32_t nowMs) {
    if (len < 4 || d[0] != PestoDashProtocol::MSG_CONTROL) return false;
    received = true;
    enable = d[2] == 1;
    counter = d[3];
    atMs = nowMs;
    return true;
  }

  // Enabled = the latest heartbeat said so and it's at most 500 ms old.
  // (Unsigned subtraction keeps this right when millis() wraps after ~49 days.)
  bool enabledAt(uint32_t nowMs) const {
    return enable && (uint32_t)(nowMs - atMs) <= TIMEOUT_MS;
  }
};

}  // namespace PestoDashHeartbeat
