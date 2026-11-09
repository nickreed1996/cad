// version_test.cpp — checks cad::core::version() has the "MAJOR.MINOR.PATCH" shape.
//
// Also the smallest end-to-end check of the build: library, harness and ctest registration.
#include "cad/core/version.hpp"
#include "cad_test.hpp"

#include <string_view>

CAD_TEST(version_is_major_minor_patch) {
  const std::string_view v = cad::core::version();
  CAD_REQUIRE(!v.empty());
  int dots = 0;
  bool digit_run = false;
  for (const char ch : v) {
    if (ch == '.') {
      CAD_CHECK(digit_run);  // no empty component
      digit_run = false;
      ++dots;
    } else {
      CAD_CHECK(ch >= '0' && ch <= '9');
      digit_run = true;
    }
  }
  CAD_CHECK(digit_run);
  CAD_CHECK(dots == 2);
}
