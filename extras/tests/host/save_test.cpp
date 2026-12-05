// Host test for PestoDashSave.h (the saved-values record) and PestoDashApply::decideLoad.
#include "../../../src/PestoDashSave.h"
#include "../../../src/PestoDashApply.h"
#include <cstdio>
#include <vector>
#include <string>

static int failures = 0;
#define CHECK(cond)                                                   \
  do {                                                                \
    if (!(cond)) {                                                    \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);     \
      failures++;                                                     \
    }                                                                 \
  } while (0)

using namespace PestoDashSave;
using namespace PestoDashProtocol;

static void f32raw(float f, uint8_t r[4]) { memcpy(r, &f, 4); }
static void i32raw(int32_t i, uint8_t r[4]) { memcpy(r, &i, 4); }
static float rawf(const uint8_t r[4]) { float f; memcpy(&f, r, 4); return f; }
static int32_t rawi(const uint8_t r[4]) { int32_t i; memcpy(&i, r, 4); return i; }

static uint8_t ID_A[32], ID_B[32];

static std::vector<uint8_t> sample() {
  std::vector<uint8_t> buf(200);
  Builder b(buf.data(), buf.size());
  CHECK(b.begin(ID_A, 1796500000u));
  uint8_t r[4];
  f32raw(0.42f, r);
  CHECK(b.add("Config::shooterKp", VT_F32, r));
  i32raw(2, r);
  CHECK(b.add("Auto", VT_I32, r));
  uint8_t t[4] = {1, 0, 0, 0};
  CHECK(b.add("Config::fieldCentric", VT_BOOL, t));
  CHECK(b.ok());
  CHECK(b.length() == (size_t)HEADER_LEN + recordSize("Config::shooterKp") + recordSize("Auto") + recordSize("Config::fieldCentric"));
  buf.resize(b.length());
  return buf;
}

int main() {
  for (int i = 0; i < 32; i++) { ID_A[i] = (uint8_t)i; ID_B[i] = (uint8_t)i; }
  ID_B[31] ^= 1;

  // Round trip.
  {
    std::vector<uint8_t> buf = sample();
    Reader r(buf.data(), buf.size());
    CHECK(r.valid());
    CHECK(r.sameProgram(ID_A));
    CHECK(!r.sameProgram(ID_B));        // one bit different = a different program
    CHECK(r.savedTime() == 1796500000u);
    CHECK(r.count() == 3);
    uint8_t vt, v[4];
    CHECK(r.find("Config::shooterKp", vt, v) && vt == VT_F32 && rawf(v) == 0.42f);
    CHECK(r.find("Auto", vt, v) && vt == VT_I32 && rawi(v) == 2);
    CHECK(r.find("Config::fieldCentric", vt, v) && vt == VT_BOOL && v[0] == 1);
    CHECK(!r.find("Config::shooterK", vt, v));   // prefix isn't a match
    CHECK(!r.find("Config::shooterKpX", vt, v));
    CHECK(!r.find("auto", vt, v));               // case matters
    CHECK(!r.find("", vt, v));
  }
  // Empty record set (nothing tunable) is still valid.
  {
    uint8_t buf[HEADER_LEN];
    Builder b(buf, sizeof(buf));
    CHECK(b.begin(ID_A, 7));
    Reader r(buf, b.length());
    CHECK(r.valid() && r.count() == 0 && r.savedTime() == 7);
  }
  // Builder refuses to overflow and remembers it failed.
  {
    uint8_t buf[HEADER_LEN + 8];
    Builder b(buf, sizeof(buf));
    CHECK(b.begin(ID_A, 1));
    uint8_t r[4] = {0};
    CHECK(!b.add("a-long-name", VT_I32, r));
    CHECK(!b.ok());
    CHECK(!b.add("x", VT_I32, r));               // stays failed
    uint8_t small[10];
    Builder s(small, sizeof(small));
    CHECK(!s.begin(ID_A, 1));
    // Exactly enough room fits; one byte less doesn't.
    uint8_t exact[HEADER_LEN + RECORD_OVERHEAD + 2];
    Builder e(exact, sizeof(exact));
    CHECK(e.begin(ID_A, 1) && e.add("ab", VT_I32, r) && e.length() == sizeof(exact));
    Builder e2(exact, sizeof(exact) - 1);
    CHECK(e2.begin(ID_A, 1) && !e2.add("ab", VT_I32, r));
  }
  // Names over 255 bytes can't be saved.
  {
    std::string longName(256, 'x');
    CHECK(recordSize(longName.c_str()) == 0);
    std::string ok(255, 'x');
    CHECK(recordSize(ok.c_str()) == RECORD_OVERHEAD + 255);
  }
  // Damaged data is rejected as a whole: every truncation, bad format, trailing bytes, bad counts.
  {
    std::vector<uint8_t> buf = sample();
    for (size_t n = 0; n < buf.size(); n++) {
      Reader r(buf.data(), n);
      CHECK(!r.valid());
      uint8_t vt, v[4];
      CHECK(!r.find("Auto", vt, v));
      CHECK(!r.sameProgram(ID_A));
    }
    std::vector<uint8_t> bad = buf;
    bad[0] = FORMAT + 1;
    CHECK(!Reader(bad.data(), bad.size()).valid());
    bad = buf;
    bad.push_back(0);
    CHECK(!Reader(bad.data(), bad.size()).valid());
    bad = buf;
    bad[HEADER_LEN - 1]++;                       // claims one record more than it has
    CHECK(!Reader(bad.data(), bad.size()).valid());
    bad = buf;
    bad[HEADER_LEN - 1]--;                       // claims one fewer: leftover bytes
    CHECK(!Reader(bad.data(), bad.size()).valid());
    bad = buf;
    bad[HEADER_LEN] = 250;                       // first name length runs past the end
    CHECK(!Reader(bad.data(), bad.size()).valid());
    CHECK(!Reader(nullptr, 0).valid());
  }

  // decideLoad: same checks as SET, never refused for being enabled, type must match.
  {
    PestoDashApply::Target t = {};
    t.kind = KIND_TUNE_NUMBER;
    t.valueType = VT_F32;
    t.hasVariable = true;
    t.flags = FLAG_DISABLED_ONLY;
    f32raw(0, t.minRaw);
    f32raw(1, t.maxRaw);
    uint8_t in[4], out[4];
    f32raw(0.5f, in);
    CHECK(PestoDashApply::decideLoad(t, VT_F32, in, out) && rawf(out) == 0.5f);
    f32raw(7, in);
    CHECK(PestoDashApply::decideLoad(t, VT_F32, in, out) && rawf(out) == 1.0f);   // clamped to new max
    f32raw(NAN, in);
    CHECK(!PestoDashApply::decideLoad(t, VT_F32, in, out));
    i32raw(1, in);
    CHECK(!PestoDashApply::decideLoad(t, VT_I32, in, out));    // saved as int, now a float: skipped

    PestoDashApply::Target c = {};
    c.kind = KIND_CHOICE;
    c.valueType = VT_I32;
    c.hasVariable = true;
    c.optionCount = 2;
    i32raw(1, in);
    CHECK(PestoDashApply::decideLoad(c, VT_I32, in, out) && rawi(out) == 1);
    i32raw(2, in);
    CHECK(!PestoDashApply::decideLoad(c, VT_I32, in, out));    // option was removed: code value stays

    PestoDashApply::Target b = {};
    b.kind = KIND_TOGGLE;
    b.valueType = VT_BOOL;
    b.hasVariable = true;
    uint8_t t5[4] = {5, 9, 9, 9};
    CHECK(PestoDashApply::decideLoad(b, VT_BOOL, t5, out) && out[0] == 1 && out[1] == 0);
  }

  if (failures) {
    std::printf("save_test: %d failure(s)\n", failures);
    return 1;
  }
  std::printf("save_test: all checks passed\n");
  return 0;
}
