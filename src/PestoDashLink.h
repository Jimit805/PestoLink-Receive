#pragma once

// Internal glue between the PestoLink Bluetooth task (PestoLink-Receive.cpp) and the
// dashboard (PestoDash.cpp). Not part of the public API; robot code doesn't need this.

#include <ArduinoBLE.h>

namespace PestoDashLink {

// Adds the Dash Out / Dash In channels to the PestoLink service. Call before BLE.addService().
void addCharacteristics(BLEService& service);

// Called by the Bluetooth task every pass (~every 10 ms). Notices connects/disconnects,
// tracks the connection's packet size and sends queued Dash Out messages within the
// bandwidth cap. Never touches user variables.
void service(BLEDevice& central);

// Works around an ArduinoBLE bug on ESP32: outgoing packets go through a byte stream, and
// two packets written before ArduinoBLE's radio task reads them get glued into one, so the
// radio drops the second. Call before and after every BLE send to keep packets separate.
// Waits at most ~20 ms. Does nothing on boards where that stream doesn't exist.
void waitRadioIdle();

// True if the radio can take another packet right now. If false, a BLE write would spin
// inside ArduinoBLE until the radio frees a slot (measured: up to 200 ms). Check first and
// try again on a later pass instead.
bool radioHasRoom();

// ArduinoBLE's limit on packets held by the radio (0 before BLE.begin()). Diagnostics only.
uint8_t radioMaxPackets();

// The enable heartbeat (PestoDashHeartbeat.h): true while the website's latest CONTROL
// said "enabled" and arrived at most 500 ms ago. Safe to call from any task.
bool heartbeatEnabled();

// Milliseconds since the latest CONTROL arrived (0xFFFFFFFF if none on this connection).
uint32_t heartbeatAgeMs();

// Counter from the latest CONTROL (echoed in STATUS for round-trip timing).
uint8_t heartbeatCounter();

// Records how long a BLE write blocked the calling task (for Dash.stats()).
// `kind` is only used by the diagnostic send log: 0xF0 telemetry, 0xF1 terminal.
void noteWriteMicros(uint32_t us, uint8_t kind = 0, uint8_t len = 0);

}  // namespace PestoDashLink
