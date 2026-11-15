// step_text_test.cpp — acceptance tests for T-164: step_real and step_string in cad/io/step_text.hpp,
// the value text of an ISO 10303-21 (STEP) file (docs/algorithms/step.md, "Text of values").
//
// - step_real: zero and -0.0; whole numbers ("3."); the fewest digits that read back (6.35, 0.1, 2.1,
//   109668.881, 1/3 at 16 digits, 0.30000000000000004 at 17); fixed notation inside [1e-4, 1e15) and
//   exponent notation outside, at both boundaries; negative values; the smallest denormal; every
//   result reads back as the same double;
// - step_string: quotes around; ' and \ doubled; printable ASCII kept; other characters as \X2\ (BMP)
//   and \X4\ (beyond) escapes, one escape per run of the same width, uppercase hex; control
//   characters escaped; invalid UTF-8 (a stray byte, a truncated sequence, an overlong form, a
//   surrogate) as U+FFFD, one per byte.
#include "cad/io/step_text.hpp"
#include "cad_test.hpp"

#include <cstdlib>
#include <string>

namespace io = cad::io;

namespace {

bool reads_back(double x) {
  const std::string s = io::step_real(x);
  const double back = std::strtod(s.c_str(), nullptr);
  return !(back < x) && !(back > x);
}

}  // namespace

CAD_TEST(real_basics) {
  CAD_CHECK(io::step_real(0.0) == "0.");
  CAD_CHECK(io::step_real(-0.0) == "0.");
  CAD_CHECK(io::step_real(1.0) == "1.");
  CAD_CHECK(io::step_real(3.0) == "3.");
  CAD_CHECK(io::step_real(-3.0) == "-3.");
  CAD_CHECK(io::step_real(100.0) == "100.");
  CAD_CHECK(io::step_real(20.0) == "20.");
  CAD_CHECK(io::step_real(-0.5) == "-0.5");
}

CAD_TEST(real_shortest) {
  CAD_CHECK(io::step_real(6.35) == "6.35");
  CAD_CHECK(io::step_real(0.1) == "0.1");
  CAD_CHECK(io::step_real(2.1) == "2.1");
  CAD_CHECK(io::step_real(4.2) == "4.2");
  CAD_CHECK(io::step_real(109668.881) == "109668.881");
  CAD_CHECK(io::step_real(123456789012.5) == "123456789012.5");
  CAD_CHECK(io::step_real(1.0 / 3.0) == "0.3333333333333333");
  CAD_CHECK(io::step_real(0.1 + 0.2) == "0.30000000000000004");
  CAD_CHECK(io::step_real(-1.0 / 3.0) == "-0.3333333333333333");
}

CAD_TEST(real_notation) {
  // Fixed inside [1e-4, 1e15), exponent outside.
  CAD_CHECK(io::step_real(1e-4) == "0.0001");
  CAD_CHECK(io::step_real(0.0001234) == "0.0001234");
  CAD_CHECK(io::step_real(0.000125) == "0.000125");
  CAD_CHECK(io::step_real(9.9999e-5) == "9.9999E-05");
  CAD_CHECK(io::step_real(1e-6) == "1.E-06");
  CAD_CHECK(io::step_real(-1e-7) == "-1.E-07");
  CAD_CHECK(io::step_real(999999999999999.0) == "999999999999999.");
  CAD_CHECK(io::step_real(1e14) == "100000000000000.");
  CAD_CHECK(io::step_real(1e15) == "1.E+15");
  CAD_CHECK(io::step_real(2.5e15) == "2.5E+15");
  CAD_CHECK(io::step_real(1e100) == "1.E+100");
  CAD_CHECK(io::step_real(1e300) == "1.E+300");
  CAD_CHECK(io::step_real(5e-324) == "5.E-324");
  CAD_CHECK(io::step_real(-2.5e-9) == "-2.5E-09");
}

CAD_TEST(real_round_trip) {
  const double values[] = {0.1, 6.35, 1.0 / 3.0, 2.0 / 3.0, 1e-4, 9.9999e-5, 1e15, 1e-300, 1.7976931348623157e308,
                           -123.456, 0.1 + 0.2, 3.141592653589793, 2.718281828459045, 1e-5 / 3.0, 7e22};
  for (const double x : values) CAD_CHECK(reads_back(x));
  // A spread of values over many magnitudes, positive and negative.
  double x = 1.234567890123e-12;
  for (int k = 0; k < 60; ++k) {
    CAD_CHECK(reads_back(x) && reads_back(-x));
    const std::string s = io::step_real(x);
    CAD_CHECK(s.find('.') != std::string::npos);
    x *= 3.7;
  }
}

CAD_TEST(string_ascii) {
  CAD_CHECK(io::step_string("") == "''");
  CAD_CHECK(io::step_string("bracket") == "'bracket'");
  CAD_CHECK(io::step_string("mount[3].bore") == "'mount[3].bore'");
  CAD_CHECK(io::step_string("top_face.floor{slot.wall[+X]}#1") == "'top_face.floor{slot.wall[+X]}#1'");
  CAD_CHECK(io::step_string("it's") == "'it''s'");
  CAD_CHECK(io::step_string("''") == "''''''");
  CAD_CHECK(io::step_string("a\\b") == "'a\\\\b'");
  CAD_CHECK(io::step_string(" ~") == "' ~'");
  CAD_CHECK(io::step_string("1/4in endmill \"x\"") == "'1/4in endmill \"x\"'");
}

CAD_TEST(string_escapes) {
  CAD_CHECK(io::step_string("caf\xC3\xA9") == "'caf\\X2\\00E9\\X0\\'");
  CAD_CHECK(io::step_string("\xE2\x86\x92") == "'\\X2\\2192\\X0\\'");
  CAD_CHECK(io::step_string("\xC3\xA9\xE2\x86\x92") == "'\\X2\\00E92192\\X0\\'");  // one run, one escape
  CAD_CHECK(io::step_string("x\xF0\x9F\x98\x80y") == "'x\\X4\\0001F600\\X0\\y'");
  // Runs of different widths get their own escapes.
  CAD_CHECK(io::step_string("\xC3\xA9\xF0\x9F\x98\x80\xC3\xA9") ==
            "'\\X2\\00E9\\X0\\\\X4\\0001F600\\X0\\\\X2\\00E9\\X0\\'");
  // Control characters and DEL are not printable ASCII.
  CAD_CHECK(io::step_string("tab\there") == "'tab\\X2\\0009\\X0\\here'");
  CAD_CHECK(io::step_string("a\x7F") == "'a\\X2\\007F\\X0\\'");
  CAD_CHECK(io::step_string("\xEF\xBC\xA1") == "'\\X2\\FF21\\X0\\'");  // uppercase hex
}

CAD_TEST(string_invalid_utf8) {
  CAD_CHECK(io::step_string("\xFF") == "'\\X2\\FFFD\\X0\\'");
  CAD_CHECK(io::step_string("a\x80z") == "'a\\X2\\FFFD\\X0\\z'");
  CAD_CHECK(io::step_string("\xE2\x82") == "'\\X2\\FFFDFFFD\\X0\\'");        // truncated: one per byte
  CAD_CHECK(io::step_string("\xE2\x82z") == "'\\X2\\FFFDFFFD\\X0\\z'");
  CAD_CHECK(io::step_string("\xC0\xAF") == "'\\X2\\FFFDFFFD\\X0\\'");        // overlong
  CAD_CHECK(io::step_string("\xED\xA0\x80") == "'\\X2\\FFFDFFFDFFFD\\X0\\'");  // a surrogate
  CAD_CHECK(io::step_string("\xF4\x90\x80\x80") == "'\\X2\\FFFDFFFDFFFDFFFD\\X0\\'");  // past U+10FFFF
  CAD_CHECK(io::step_string("\xF4\x8F\xBF\xBF") == "'\\X4\\0010FFFF\\X0\\'");  // U+10FFFF itself
}
