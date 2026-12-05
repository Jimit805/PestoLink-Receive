#pragma once

// PestoLink-Receive: lets a robot be driven from PestoLink-Online (pestol.ink) over Bluetooth.
//
// This header only *declares* things. The actual objects and code live in
// PestoLink-Receive.cpp, which the Arduino builder compiles exactly once. That means
// this header can be #included from as many of your files as you like.

#include "Arduino.h"
#include <inttypes.h>
#include <ArduinoBLE.h>
#include "Keys.h"
#include "PestoDash.h"   // the dashboard: Dash.graph(...), Dash.update(), ...

#define TERMINAL_CHAR_LENGTH 64
#define TERMINAL_CTRL_LENGTH 1
#define TERMINAL_RESULT_LENGTH (TERMINAL_CHAR_LENGTH + TERMINAL_CTRL_LENGTH)

// The Bluetooth service and its channels. Defined in PestoLink-Receive.cpp; declared
// here ("extern") so existing sketches that referenced them directly still compile.
extern BLEService ServicePestoBle;
extern BLECharacteristic CharacteristicGamepad;
extern BLECharacteristic CharacteristicTelemetry;
extern BLECharacteristic CharacteristicTerminal;

extern char terminalText[TERMINAL_CHAR_LENGTH];
extern uint8_t telemetryPacket[12];
extern portMUX_TYPE telemetryMux;

void taskUpdatePestoLink(void* pvParameters);

class PestoLinkParser {
  public:
    bool begin(const char *localName);
    [[deprecated("use isConnected() instead. This function will be removed soon!")]] bool update(){return _isConnected;};
    bool isConnected(){return _isConnected;};

    // Enable/Disable, like FRC's Driver Station. True only while:
    //   - the website is connected, and
    //   - its Enable button is on (it starts off on every connection), and
    //   - its heartbeat arrived within the last 500 ms.
    // Closing the tab, pressing spacebar, or losing Bluetooth makes this false within 500 ms.
    // PestoLink never moves or stops motors itself: while this is false, call
    // NoU3.stopMotors() every loop. Old websites (no dashboard) never enable.
    bool isEnabled();

    float getAxis(uint8_t axis_num);
    uint8_t getRawAxis(uint8_t axis_num);
    bool buttonHeld(uint8_t button_num);
    bool keyHeld(Key key);

    void printBatteryVoltage(float batteryVoltage);
    void printTelemetry(const char *telemetry, const char *hexCode = "0x808080");

    void rumble();
    void clearTerminal();
    void printTerminal(const char *text);
    void printfTerminal(const char *format, ...);
    void setTerminalPeriod(uint32_t period){_TerminalPeriodMs = period;};

  private:
    volatile bool _isConnected;
    uint32_t _TerminalPeriodMs;
    uint32_t _lastTerminalMs;
    TaskHandle_t _taskHandle;

    friend void taskUpdatePestoLink(void* pvParameters);
};

// The one PestoLink object your sketch uses (PestoLink.begin(), PestoLink.getAxis(), ...).
extern PestoLinkParser PestoLink;
