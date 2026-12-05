#pragma once

// The saved-values record kept in flash (PRD §8). Internal to PestoDash.
//
// Plain C++ with no Arduino code, so it can be unit-tested on a computer
// (extras/tests/host/save_test.cpp). PestoDash.cpp does the actual flash reads/writes
// (Preferences, namespace "pestodash", key "values").
//
// Layout, little-endian:
//   [0]      format          u8   = FORMAT
//   [1..32]  program id      32 B   the ELF SHA-256 of the program that saved it
//   [33..36] saved time      u32    unix seconds, from the website's SAVE
//   [37]     record count    u8
//   then per record:
//     name length u8, name bytes (the C++ name from DASH_TUNE if there is one, else the
//     display name), value type u8, value 4 B (same encoding as on the wire)
//
// Records are matched by name on boot, so a renamed or removed tunable is simply skipped.

#include <stdint.h>
#include <string.h>

namespace PestoDashSave {

constexpr uint8_t FORMAT = 1;
constexpr uint16_t PROGRAM_ID_LEN = 32;
constexpr uint16_t HEADER_LEN = 1 + PROGRAM_ID_LEN + 4 + 1;
constexpr uint16_t RECORD_OVERHEAD = 1 + 1 + 4;   // name length + value type + value
constexpr uint8_t MAX_NAME = 255;

// Bytes needed for one record with this name (names over 255 bytes can't be saved).
inline uint16_t recordSize(const char* name) {
  size_t n = strlen(name);
  return n > MAX_NAME ? 0 : (uint16_t)(RECORD_OVERHEAD + n);
}

// Builds a record set in `out`. Call begin() once, then add() per value.
class Builder {
 public:
  Builder(uint8_t* out, size_t cap) : _out(out), _cap(cap) {}

  bool begin(const uint8_t programId[PROGRAM_ID_LEN], uint32_t savedTime) {
    if (_cap < HEADER_LEN) return _ok = false;
    _out[0] = FORMAT;
    memcpy(_out + 1, programId, PROGRAM_ID_LEN);
    for (int i = 0; i < 4; i++) _out[1 + PROGRAM_ID_LEN + i] = (uint8_t)(savedTime >> (8 * i));
    _out[HEADER_LEN - 1] = 0;
    _len = HEADER_LEN;
    return _ok = true;
  }

  bool add(const char* name, uint8_t valueType, const uint8_t value[4]) {
    size_t n = strlen(name);
    if (!_ok || n > MAX_NAME || _out[HEADER_LEN - 1] == 255 || _len + RECORD_OVERHEAD + n > _cap) return _ok = false;
    _out[_len++] = (uint8_t)n;
    memcpy(_out + _len, name, n);
    _len += n;
    _out[_len++] = valueType;
    memcpy(_out + _len, value, 4);
    _len += 4;
    _out[HEADER_LEN - 1]++;
    return true;
  }

  bool ok() const { return _ok; }
  size_t length() const { return _len; }

 private:
  uint8_t* _out;
  size_t _cap;
  size_t _len = 0;
  bool _ok = false;
};

// A record set read back from flash. valid() is false for anything damaged or of an
// unknown format, and then nothing in it is used.
class Reader {
 public:
  Reader(const uint8_t* data, size_t len) : _d(data), _len(len) {
    if (!data || len < HEADER_LEN || data[0] != FORMAT) return;
    // Walk every record once, so later lookups never run off the end.
    size_t p = HEADER_LEN;
    for (uint8_t i = 0; i < data[HEADER_LEN - 1]; i++) {
      if (p >= len) return;
      size_t n = data[p];
      if (p + 1 + n + 1 + 4 > len) return;
      p += 1 + n + 1 + 4;
    }
    if (p != len) return;   // trailing bytes: not something we wrote
    _valid = true;
  }

  bool valid() const { return _valid; }
  bool sameProgram(const uint8_t programId[PROGRAM_ID_LEN]) const {
    return _valid && memcmp(_d + 1, programId, PROGRAM_ID_LEN) == 0;
  }
  uint32_t savedTime() const {
    if (!_valid) return 0;
    uint32_t t = 0;
    for (int i = 0; i < 4; i++) t |= (uint32_t)_d[1 + PROGRAM_ID_LEN + i] << (8 * i);
    return t;
  }
  uint8_t count() const { return _valid ? _d[HEADER_LEN - 1] : 0; }

  // Finds the record with exactly this name.
  bool find(const char* name, uint8_t& valueType, uint8_t value[4]) const {
    if (!_valid) return false;
    size_t want = strlen(name);
    size_t p = HEADER_LEN;
    for (uint8_t i = 0; i < count(); i++) {
      size_t n = _d[p];
      if (n == want && memcmp(_d + p + 1, name, n) == 0) {
        valueType = _d[p + 1 + n];
        memcpy(value, _d + p + 2 + n, 4);
        return true;
      }
      p += 1 + n + 1 + 4;
    }
    return false;
  }

 private:
  const uint8_t* _d;
  size_t _len;
  bool _valid = false;
};

}  // namespace PestoDashSave
