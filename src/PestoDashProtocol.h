#pragma once

// PestoLink Dash protocol constants. Must match PROTOCOL.md (the source of truth) and
// src/dashboard/protocol.js in PestoLink-Online. If you change a number here, change all three.

#include <stdint.h>

namespace PestoDashProtocol {

constexpr uint8_t VERSION = 1;

constexpr const char* UUID_DASH_OUT = "0e020055-381a-4427-804b-1922fd8f3811";  // robot -> website, notify
constexpr const char* UUID_DASH_IN  = "0acd8020-a612-4f70-85dd-52ad30abb75a";  // website -> robot, write

// Dash Out message types (§5).
constexpr uint8_t MSG_HELLO        = 0x01;
constexpr uint8_t MSG_SCHEMA_ENTRY = 0x02;
constexpr uint8_t MSG_SCHEMA_END   = 0x03;
constexpr uint8_t MSG_DATA         = 0x04;
constexpr uint8_t MSG_ACK          = 0x05;
constexpr uint8_t MSG_STATUS       = 0x06;

// Dash In message types (§6).
constexpr uint8_t MSG_REQUEST_SCHEMA = 0x81;
constexpr uint8_t MSG_SET            = 0x82;
constexpr uint8_t MSG_PRESS          = 0x83;
constexpr uint8_t MSG_CONTROL        = 0x84;
constexpr uint8_t MSG_SAVE           = 0x85;
constexpr uint8_t MSG_CLEAR_SAVED    = 0x86;
constexpr uint8_t MSG_REQUEST_VALUES = 0x87;

// Entry kinds (§5.2.1).
constexpr uint8_t KIND_READOUT     = 0;
constexpr uint8_t KIND_GRAPH       = 1;
constexpr uint8_t KIND_INDICATOR   = 2;
constexpr uint8_t KIND_TUNE_NUMBER = 3;
constexpr uint8_t KIND_CHOICE      = 4;
constexpr uint8_t KIND_TOGGLE      = 5;
constexpr uint8_t KIND_BUTTON      = 6;

// Value types (§2).
constexpr uint8_t VT_F32  = 0;
constexpr uint8_t VT_I32  = 1;
constexpr uint8_t VT_BOOL = 2;

// Entry flags (§5.2.2).
constexpr uint8_t FLAG_DISABLED_ONLY = 0x01;
constexpr uint8_t FLAG_HAS_VAR_NAME  = 0x02;

// HELLO flags (§5.1).
constexpr uint8_t HELLO_FLAG_SAVE_SUPPORTED = 0x01;

// ACK status codes (§5.5.1).
constexpr uint8_t STATUS_OK               = 0;
constexpr uint8_t STATUS_CLAMPED          = 1;
constexpr uint8_t STATUS_REJECTED_ENABLED = 2;
constexpr uint8_t STATUS_REJECTED_INVALID = 3;
constexpr uint8_t STATUS_FAILED           = 4;

constexpr uint8_t VALUES_SOURCE_CODE  = 0;
constexpr uint8_t VALUES_SOURCE_SAVED = 1;

constexpr uint8_t ROBOT_ENTRY_ID = 0xFF;

// String limits in bytes (§5.2).
constexpr uint8_t LIMIT_NAME     = 24;
constexpr uint8_t LIMIT_UNITS    = 8;
constexpr uint8_t LIMIT_GROUP    = 16;
constexpr uint8_t LIMIT_GRAPH    = 24;
constexpr uint8_t LIMIT_VAR_NAME = 40;
constexpr uint8_t LIMIT_OPTION   = 16;
constexpr uint8_t MAX_OPTIONS    = 8;

constexpr uint8_t MIN_PAYLOAD        = 20;  // MTU 23 - 3
constexpr uint8_t DASH_IN_MAX        = 20;
constexpr uint8_t SCHEMA_PART_HEADER = 6;
constexpr uint8_t DATA_HEADER        = 7;
constexpr uint8_t DATA_ITEM          = 5;

// Largest schema body (§5.2 worst case is 275 bytes).
constexpr uint16_t MAX_SCHEMA_BODY = 21 + 5 + LIMIT_NAME + LIMIT_UNITS + LIMIT_GROUP + LIMIT_GRAPH +
                                     LIMIT_VAR_NAME + 1 + MAX_OPTIONS * (1 + LIMIT_OPTION);

}  // namespace PestoDashProtocol
