// Implementation of PestoLink-Receive. See PestoLink-Receive.h for the interface.

#include "PestoLink-Receive.h"
#include "PestoDashLink.h"

// Keep the ESP32's Bluetooth memory. At boot, the ESP32 Arduino core frees the Bluetooth
// memory (~36 KB) unless some library says it uses BLE; after that, BLE.begin() can't work.
// ArduinoBLE doesn't say so itself, so PestoLink does. The header that sets this flag was
// renamed between core versions:
//   - core 3.x: esp32-hal-bt-mem.h (just includes esp32-hal-alloc-ble-mem.h)
//   - core 4.x: esp32-hal-bt-mem.h was removed; only esp32-hal-alloc-ble-mem.h remains
// The header can be included from many files safely (it only sets a flag at startup).
#if __has_include("esp32-hal-alloc-ble-mem.h")
#include "esp32-hal-alloc-ble-mem.h"
#elif __has_include("esp32-hal-bt-mem.h")
#include "esp32-hal-bt-mem.h"
#endif

BLEService ServicePestoBle("27df26c5-83f4-4964-bae0-d7b7cb0a1f54");
BLECharacteristic CharacteristicGamepad("452af57e-ad27-422c-88ae-76805ea641a9", BLEWriteWithoutResponse, 18, true);
BLECharacteristic CharacteristicTelemetry("266d9d74-3e10-4fcd-88d2-cb63b5324d0c", BLERead | BLENotify, 12, true);
BLECharacteristic CharacteristicTerminal("433ec275-a494-40ab-98c2-4785a19bf830", BLERead | BLENotify, TERMINAL_RESULT_LENGTH, true);

char terminalText[TERMINAL_CHAR_LENGTH];
uint8_t telemetryPacket[12];
portMUX_TYPE telemetryMux = portMUX_INITIALIZER_UNLOCKED;

PestoLinkParser PestoLink;

void taskUpdatePestoLink(void* pvParameters) {
  while (true) {
    BLEDevice central = BLE.central();
    bool connected = central && central.connected() && (*(CharacteristicGamepad.value()) == 0x01);

    PestoLink._isConnected = connected;

    // Telemetry every 200 ms, sent BEFORE the dashboard's messages so a busy dashboard
    // can't starve it (the website shows "timeout?" after 1 s without telemetry). If the
    // radio is full, try again on the next pass (10 ms) instead of blocking inside ArduinoBLE.
    static uint32_t lastTelemetrySend = 0;
    if (millis() - lastTelemetrySend >= 200 && PestoDashLink::radioHasRoom()) {
      lastTelemetrySend = millis();

      uint8_t telemetryData[12];
      portENTER_CRITICAL(&telemetryMux);
      memcpy(telemetryData, telemetryPacket, sizeof(telemetryPacket));
      if (telemetryPacket[11] > 0) {
        telemetryPacket[11] = 0;
      }
      portEXIT_CRITICAL(&telemetryMux);

      PestoDashLink::waitRadioIdle();
      uint32_t t0 = micros();
      CharacteristicTelemetry.writeValue(telemetryData, 12, false);
      PestoDashLink::noteWriteMicros(micros() - t0, 0xF0, 12);
      PestoDashLink::waitRadioIdle();
    }

    // Dashboard: notice connects/disconnects and send queued Dash messages.
    PestoDashLink::service(central);

    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

bool PestoLinkParser::begin(const char *localName) {
  _isConnected = false;
  _lastTerminalMs = 0;
  _TerminalPeriodMs = 200;
  _taskHandle = NULL;
  memset(telemetryPacket, 0, sizeof(telemetryPacket));

  uint32_t startMs = millis();
  while (!BLE.begin()) {
    if (millis() - startMs >= 10000) {
      Serial.println("starting Bluetooth® Low Energy module failed!");
      return false;
    }
    delay(100);
  }

  BLE.setLocalName(localName);
  BLE.setAdvertisedService(ServicePestoBle);

  ServicePestoBle.addCharacteristic(CharacteristicGamepad);
  ServicePestoBle.addCharacteristic(CharacteristicTelemetry);
  ServicePestoBle.addCharacteristic(CharacteristicTerminal);
  PestoDashLink::addCharacteristics(ServicePestoBle);   // Dash Out / Dash In
  BLE.addService(ServicePestoBle);

  int8_t emptyGamepad[] = {0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0};
  CharacteristicGamepad.writeValue(emptyGamepad, 18, false);

  BLE.advertise();

  if (_taskHandle == NULL) {
    xTaskCreatePinnedToCore(taskUpdatePestoLink, "taskUpdatePestoLink", 8192, NULL, 2, &_taskHandle, 1);
  }
  return true;
}

bool PestoLinkParser::isEnabled() {
  return _isConnected && PestoDashLink::heartbeatEnabled();
}

float PestoLinkParser::getAxis(uint8_t axis_num) {
  float axis_raw = (float) getRawAxis(axis_num);
  return (axis_raw / 127.5) - 1;
}

uint8_t PestoLinkParser::getRawAxis(uint8_t axis_num) {
  if (axis_num >= 4) return 0;
  uint8_t value = (uint8_t)*(CharacteristicGamepad.value() + axis_num + 0x01);
  return value;
}

bool PestoLinkParser::buttonHeld(uint8_t button_num) {
  if (button_num >= 16) return false;
  uint8_t raw_buttons_LSB = (uint8_t)*(CharacteristicGamepad.value() + 5);
  uint8_t raw_buttons_MSB = (uint8_t)*(CharacteristicGamepad.value() + 6);

  uint16_t raw_buttons = (((uint16_t)(raw_buttons_MSB)) << 8) + (uint16_t)(raw_buttons_LSB);

  return (bool)((raw_buttons >> (button_num)) & 0x01);
}

bool PestoLinkParser::keyHeld(Key key) {
  for (int i = 7; i < 18; ++i) {
    uint8_t keyNum = (uint8_t)*(CharacteristicGamepad.value() + i);
    if (keyNum == static_cast<uint8_t>(key)) {
      return true;
    }
  }
  return false;
}

void PestoLinkParser::printBatteryVoltage(float batteryVoltage) {
  char voltageString[12];

  dtostrf(batteryVoltage, 5, 2, voltageString);
  strcat(voltageString, " V");

  if (batteryVoltage >= 7.6) {
    printTelemetry(voltageString, "00FF00");
  } else if (batteryVoltage >= 7) {
    printTelemetry(voltageString, "FFFF00");
  } else {
    printTelemetry(voltageString, "FF0000");
  }
}

void PestoLinkParser::printTelemetry(const char *telemetry, const char *hexCode) {
  if (hexCode[0] == '0' && hexCode[1] == 'x') hexCode += 2;
  long color = strtol(hexCode, nullptr, 16);

  portENTER_CRITICAL(&telemetryMux);
  memset(telemetryPacket, 0, 8);
  for (int i = 0; i < 8; i++) {
    if (telemetry[i] == '\0') break;
    telemetryPacket[i] = static_cast<uint8_t>(telemetry[i]);
  }
  telemetryPacket[8] = (color >> 16) & 0xFF;
  telemetryPacket[9] = (color >> 8) & 0xFF;
  telemetryPacket[10] = color & 0xFF;
  portEXIT_CRITICAL(&telemetryMux);
}

void PestoLinkParser::rumble() {
  portENTER_CRITICAL(&telemetryMux);
  telemetryPacket[11] = 1;
  portEXIT_CRITICAL(&telemetryMux);
}

void PestoLinkParser::clearTerminal() {
  if (millis() - _lastTerminalMs < _TerminalPeriodMs) return;

  uint8_t result[TERMINAL_RESULT_LENGTH];
  memset(result, 0, sizeof(result));
  result[0] = 2;

  PestoDashLink::waitRadioIdle();
  CharacteristicTerminal.writeValue(result, TERMINAL_RESULT_LENGTH, false);
  PestoDashLink::noteWriteMicros(0, 0xF1, TERMINAL_RESULT_LENGTH);
  PestoDashLink::waitRadioIdle();
  _lastTerminalMs = millis();
}

void PestoLinkParser::printTerminal(const char *text) {
  if (millis() - _lastTerminalMs < _TerminalPeriodMs) return;

  uint8_t result[TERMINAL_RESULT_LENGTH];
  memset(result, 0, sizeof(result));
  result[0] = 1;

  int index = 0;
  while (index < TERMINAL_CHAR_LENGTH) {
    if (text[index] == '\0') break;
    result[index + 1] = static_cast<uint8_t>(text[index]);
    index++;
  }

  PestoDashLink::waitRadioIdle();
  CharacteristicTerminal.writeValue(result, TERMINAL_RESULT_LENGTH, false);
  PestoDashLink::noteWriteMicros(0, 0xF1, TERMINAL_RESULT_LENGTH);
  PestoDashLink::waitRadioIdle();
  _lastTerminalMs = millis();
}

void PestoLinkParser::printfTerminal(const char *format, ...) {
  va_list args;
  va_start(args, format);
  vsnprintf(terminalText, TERMINAL_CHAR_LENGTH, format, args);
  va_end(args);
  printTerminal(terminalText);
}

