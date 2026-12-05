#pragma once

// Every value you might want to tune lives here, and nothing else (pin numbers and
// fixed constants belong in a separate Constants.h). The dashboard's "Config.h ⬇" button
// downloads a new copy of this file with the values you tuned.
//
// "inline" lets this file be included from more than one .cpp file.

namespace Config {
  // Heading PID. Units: motor output (-1..1) per degree of error.
  inline float turnKp = 0.02f;
  inline float turnKi = 0.0f;
  inline float turnKd = 0.001f;    // per degree/second
  inline float maxTurn = 0.6f;     // the PID never asks for more turning than this

  inline float driveScale = 0.8f;  // how fast the driver's sticks drive
  inline bool holdHeading = true;  // keep the heading when the driver isn't turning
  inline bool reverseTurn = false; // flip this if the robot turns AWAY from its target
  inline int turnStep = 1;         // the Turn buttons: 0 = 45°, 1 = 90°, 2 = 180°
}
