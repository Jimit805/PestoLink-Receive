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

// Records how long a BLE write blocked the calling task (for Dash.stats()).
void noteWriteMicros(uint32_t us);

}  // namespace PestoDashLink
