// step_decode_test.cpp — acceptance tests for T-440: step_decode_string in cad/io/step_decode.hpp
// (D-066 point 5).
//
// - the inverse of step_string (cad/io/step_text.hpp): every valid UTF-8 string written by
//   step_string decodes to itself, for hand-picked strings and random code points;
// - each directive by hand: '' and \\, \X\hh, \X2\..\X0\ with a surrogate pair, \X4\..\X0\, \S\ with
//   its three forms, \PA\, \N\ and \F\ dropped, line ends dropped, lower-case hex;
// - each error with its offset in the token: not a string, a lone quote, malformed or unknown
//   directives, bad code points (lone or reversed surrogates, beyond U+10FFFF, a surrogate in \X4\),
//   a code page other than A.
#include "cad/io/step_decode.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "cad/io/step_text.hpp"

namespace io = cad::io;
using E = io::StepDecodeError;

namespace {

bool decodes_to(std::string_view token, std::string_view want) {
  const io::StepDecoded d = io::step_decode_string(token);
  return d.error == E::none && d.offset == 0u && d.text == want;
}

bool fails(std::string_view token, E e, std::size_t offset) {
  const io::StepDecoded d = io::step_decode_string(token);
  return d.error == e && d.offset == offset && d.text.empty();
}

void utf8(std::string& out, std::uint32_t cp) {
  if (cp < 0x80U) {
    out.push_back(static_cast<char>(cp));
  } else if (cp < 0x800U) {
    out.push_back(static_cast<char>(0xC0U | (cp >> 6)));
    out.push_back(static_cast<char>(0x80U | (cp & 0x3FU)));
  } else if (cp < 0x10000U) {
    out.push_back(static_cast<char>(0xE0U | (cp >> 12)));
    out.push_back(static_cast<char>(0x80U | ((cp >> 6) & 0x3FU)));
    out.push_back(static_cast<char>(0x80U | (cp & 0x3FU)));
  } else {
    out.push_back(static_cast<char>(0xF0U | (cp >> 18)));
    out.push_back(static_cast<char>(0x80U | ((cp >> 12) & 0x3FU)));
    out.push_back(static_cast<char>(0x80U | ((cp >> 6) & 0x3FU)));
    out.push_back(static_cast<char>(0x80U | (cp & 0x3FU)));
  }
}

std::uint64_t rng_state = 0xDEC0DEULL;
std::uint64_t rnd64() {
  rng_state = rng_state * 6364136223846793005ULL + 1442695040888963407ULL;
  return rng_state >> 17;
}

}  // namespace

CAD_TEST(inverse_of_step_string) {
  const std::vector<std::string> samples = {
      "",
      "bracket",
      "it's a \\ backslash",
      "''",
      "\\X2\\ written literally",
      "caf\xC3\xA9 \xE2\x86\x92 \xE6\x9D\xB1\xE4\xBA\xAC",  // café → 東京
      "\xF0\x9F\x98\x80 grin and \xF0\x90\x8D\x88",           // U+1F600, U+10348
      "tab\there\nnewline\r\x01\x7F",                        // controls go through \X2\ escapes
      std::string("nul\0inside", 10),
      "mount[3].bore",
      "\xC2\xA0\xC3\xBF\xC4\x80\xEF\xBF\xBF\xF4\x8F\xBF\xBF",  // U+00A0 U+00FF U+0100 U+FFFF U+10FFFF
  };
  for (const std::string& s : samples) {
    const std::string token = io::step_string(s);
    CAD_CHECK(decodes_to(token, s));
  }
  // Random strings of code points from every range (no surrogates), mixed with printable ASCII,
  // quotes and backslashes.
  for (int trial = 0; trial < 500; ++trial) {
    std::string s;
    const std::size_t len = rnd64() % 24;
    for (std::size_t k = 0; k < len; ++k) {
      std::uint32_t cp = 0;
      switch (rnd64() % 6) {
        case 0: cp = static_cast<std::uint32_t>(0x20 + rnd64() % 0x5F); break;
        case 1: cp = (rnd64() % 2 == 0) ? 0x27U : 0x5CU; break;
        case 2: cp = static_cast<std::uint32_t>(rnd64() % 0x20); break;
        case 3: cp = static_cast<std::uint32_t>(0x80 + rnd64() % 0x780); break;
        case 4: do { cp = static_cast<std::uint32_t>(0x800 + rnd64() % 0xF800); } while (cp >= 0xD800U && cp <= 0xDFFFU); break;
        default: cp = static_cast<std::uint32_t>(0x10000 + rnd64() % 0x100000); break;
      }
      utf8(s, cp);
    }
    CAD_CHECK(decodes_to(io::step_string(s), s));
  }
}

CAD_TEST(directives_by_hand) {
  CAD_CHECK(decodes_to("''", ""));
  CAD_CHECK(decodes_to("'it''s'", "it's"));
  CAD_CHECK(decodes_to("''''", "'"));
  CAD_CHECK(decodes_to("'a\\\\b'", "a\\b"));
  CAD_CHECK(decodes_to("'\\X\\E9t\\X\\e9'", "\xC3\xA9t\xC3\xA9"));          // ISO 8859-1, lower hex
  CAD_CHECK(decodes_to("'\\X\\41\\X\\00'", std::string("A\0", 2)));
  CAD_CHECK(decodes_to("'\\X2\\00E9004100e9\\X0\\x'", "\xC3\xA9" "A" "\xC3\xA9x"));
  CAD_CHECK(decodes_to("'\\X2\\\\X0\\'", ""));                                // an empty run
  CAD_CHECK(decodes_to("'\\X2\\D83DDE00\\X0\\'", "\xF0\x9F\x98\x80"));         // a surrogate pair
  CAD_CHECK(decodes_to("'\\X2\\d83dde00\\X0\\'", "\xF0\x9F\x98\x80"));
  CAD_CHECK(decodes_to("'\\X4\\0001F6000010FFFF\\X0\\'", "\xF0\x9F\x98\x80\xF4\x8F\xBF\xBF"));
  CAD_CHECK(decodes_to("'\\X4\\00000041\\X0\\'", "A"));
  // \S\: the next character plus 0x80 in ISO 8859-1 (code page A); a doubled quote or a doubled
  // backslash after it counts as one character.
  CAD_CHECK(decodes_to("'\\S\\A'", "\xC3\x81"));               // U+00C1
  CAD_CHECK(decodes_to("'\\S\\''x'", "\xC2\xA7x"));            // ' + 0x80 = U+00A7
  CAD_CHECK(decodes_to("'\\S\\\\\\'", "\xC3\x9C"));            // \ + 0x80 = U+00DC
  CAD_CHECK(decodes_to("'\\PA\\\\S\\~'", "\xC3\xBE"));         // page A selected again; ~ + 0x80 = U+00FE
  CAD_CHECK(decodes_to("'a\\N\\b\\F\\c'", "abc"));             // print controls dropped
  CAD_CHECK(decodes_to("'long na\r\nme\n'", "long name"));     // writers wrap lines inside strings
  CAD_CHECK(decodes_to("'\t\xC3\xA9'", "\t\xC3\xA9"));         // other bytes copied as they are
}

CAD_TEST(errors_with_offsets) {
  CAD_CHECK(fails("", E::not_a_string, 0));
  CAD_CHECK(fails("'", E::not_a_string, 0));
  CAD_CHECK(fails("abc", E::not_a_string, 0));
  CAD_CHECK(fails("'abc", E::not_a_string, 0));
  CAD_CHECK(fails("abc'", E::not_a_string, 0));
  CAD_CHECK(fails("'a'b'", E::not_a_string, 2));
  CAD_CHECK(fails("'''", E::not_a_string, 1));
  CAD_CHECK(fails("'x\\'", E::bad_escape, 2));               // a backslash with nothing after it
  CAD_CHECK(fails("'ab\\Q\\'", E::bad_escape, 3));
  CAD_CHECK(fails("'\\X\\G1'", E::bad_escape, 1));
  CAD_CHECK(fails("'\\X\\4'", E::bad_escape, 1));            // one hex digit, then the end
  CAD_CHECK(fails("'\\X2\\00E9'", E::bad_escape, 1));        // no \X0\.
  CAD_CHECK(fails("'\\X2\\00E\\X0\\'", E::bad_escape, 1));   // not a whole group of 4
  CAD_CHECK(fails("'\\X4\\0041\\X0\\'", E::bad_escape, 1));  // not a whole group of 8
  CAD_CHECK(fails("'\\X3\\0041\\X0\\'", E::bad_escape, 1));
  CAD_CHECK(fails("'ok\\X2\\D83D\\X0\\'", E::bad_code_point, 3));       // lone high surrogate
  CAD_CHECK(fails("'\\X2\\DE00\\X0\\'", E::bad_code_point, 1));         // lone low surrogate
  CAD_CHECK(fails("'\\X2\\DE00D83D\\X0\\'", E::bad_code_point, 1));     // reversed pair
  CAD_CHECK(fails("'\\X2\\D83D0041\\X0\\'", E::bad_code_point, 1));     // high then not low
  CAD_CHECK(fails("'\\X2\\D83DD83D\\X0\\'", E::bad_code_point, 1));     // high then high
  CAD_CHECK(fails("'\\X2\\D83DD83DDE00\\X0\\'", E::bad_code_point, 1)); // high, high, low
  CAD_CHECK(fails("'\\X2\\D83D\\X0\\\\X2\\DE00\\X0\\'", E::bad_code_point, 1));  // split pair
  CAD_CHECK(fails("'\\X4\\00110000\\X0\\'", E::bad_code_point, 1));
  CAD_CHECK(fails("'\\X4\\0000D800\\X0\\'", E::bad_code_point, 1));
  CAD_CHECK(fails("'\\PB\\x'", E::unsupported_page, 1));
  CAD_CHECK(fails("'a\\PI\\'", E::unsupported_page, 2));
  CAD_CHECK(fails("'\\PJ\\'", E::bad_escape, 1));
  CAD_CHECK(fails("'\\P1\\'", E::bad_escape, 1));
  CAD_CHECK(fails("'\\S\\'", E::bad_escape, 1));             // nothing after \S\.
  CAD_CHECK(fails("'\\S\\\xC3\xA9'", E::bad_escape, 1));     // not printable ASCII after \S\.
  CAD_CHECK(fails("'\\S\\\\X\\41'", E::bad_escape, 1));      // a lone backslash after \S\.
  // The first error in the token is the one reported.
  CAD_CHECK(fails("'\\Q\\ \\X2\\D83D\\X0\\'", E::bad_escape, 1));
  CAD_CHECK(fails("'\\PB\\ ' '", E::unsupported_page, 1));
}
