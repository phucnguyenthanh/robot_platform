// Minimal test framework with test case IDs, exports JSON (same format as robot_core).
#pragma once

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace tc
{
struct Entry
{
  const char * id;
  const char * title;
  void (*fn)();
};
std::vector<Entry> & registry();
struct Reg
{
  Reg(const char * id, const char * title, void (*fn)()) { registry().push_back({id, title, fn}); }
};
void pass();
void fail(const char * file, int line, const std::string & msg);

// Shared configuration set by tc_main from the command line
extern std::string sim_path;
extern std::string ctl_path;
}  // namespace tc

#define TC_CAT2(a, b) a##b
#define TC_CAT(a, b) TC_CAT2(a, b)
/// TEST_CASE("TC-HOST-001", "description") { ... }
#define TEST_CASE(id, title)                                         \
  static void TC_CAT(tc_fn_, __LINE__)();                            \
  static tc::Reg TC_CAT(tc_reg_, __LINE__)(id, title, TC_CAT(tc_fn_, __LINE__)); \
  static void TC_CAT(tc_fn_, __LINE__)()

#define CHECK(c)                             \
  do {                                       \
    if (c) {                                 \
      tc::pass();                            \
    } else {                                 \
      tc::fail(__FILE__, __LINE__, #c);      \
    }                                        \
  } while (0)

#define CHECK_NEAR(a, b, eps)                                                                  \
  do {                                                                                         \
    double _a = (double)(a), _b = (double)(b);                                                 \
    if (std::fabs(_a - _b) <= (double)(eps)) {                                                 \
      tc::pass();                                                                              \
    } else {                                                                                   \
      char _m[256];                                                                            \
      std::snprintf(_m, sizeof _m, "%s = %.6f, expected %.6f (±%g)", #a, _a, _b, (double)(eps)); \
      tc::fail(__FILE__, __LINE__, _m);                                                        \
    }                                                                                          \
  } while (0)
