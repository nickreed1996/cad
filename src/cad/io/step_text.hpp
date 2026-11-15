// step_text.hpp — step_real and step_string: the text of a real number and of a string inside an
// ISO 10303-21 (STEP Part 21) file, in cad::io. Every STEP writer task writes its numbers and names
// through these two functions, so the notation of a STEP file is fixed in one place
// (docs/algorithms/step.md, "Text of values").
//
// Reals — step_real.
//
// Fewest significant digits. The digits written are the smallest d in 1..17 for which the
// std::snprintf "%.*e" text with d significant digits reads back with std::strtod as exactly the same
// double (if none does, d = 17). A reader therefore gets every bit back — the file holds the exact
// geometry — and 6.35 reads as "6.35" rather than the 17 digits of the binary value.
//
// Fixed notation inside a wide range. For 1e-4 <= |x| < 1e15 the value is written with "%.*f"
// because that is how people and most writers show a length in mm; outside that range the "%.*e"
// text is used, reformatted to what Part 21 allows ("1e-6" is written "1.E-06").
//
// Always a decimal point. Part 21 requires one in a real, hence the '.' appended to a whole number
// ("3.") and to an exponent mantissa with no fraction ("1.E-06"). Zero and -0.0 both give "0.".
//
// Reproducible text (D-004). Every character comes from the fixed "%.*e" and "%.*f" formats, from
// std::atoi and from std::strtod, in the "C" locale — cad never calls setlocale — so the same double
// gives the same text in every build.
//
// Strings — step_string.
//
// What stays as it is. Part 21 allows only printable ASCII (0x20 .. 0x7E) between the quotes, and
// doubles a quote; a backslash is doubled too. A byte that is printable and neither of those two is
// written as itself.
//
// What is escaped. Any other byte belongs to a run that lasts to the next printable ASCII byte or the
// end of s. The run is decoded as UTF-8 and written in \X2\..\X0\ escapes (4 uppercase hex digits per
// code point), or \X4\..\X0\ (8 digits) for a code point above 0xFFFF. Each consecutive group of
// same-width code points in the run gets one escape, so `café→` costs one \X2\ escape, not two.
//
// Bad input. A byte that does not start a valid UTF-8 sequence — a stray continuation byte, a lead
// byte whose continuation bytes are missing or are not continuation bytes, an overlong or out-of-range
// sequence — becomes U+FFFD and advances one byte, so one bad byte in a name never stops an export.
//
// Cost: step_real tries at most 17 formats, so its cost does not grow with the value; step_string is
// linear in s.size().
//
// Thread safety: both functions read only their argument and write nothing outside the string they
// return, so calls from several threads are safe.
//
// Only <cstddef>, <cstdint>, <cstdio>, <cstdlib>, <string>, <string_view> and <vector>.
#pragma once

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <string_view>
#include <vector>

namespace cad::io {

namespace detail {

// True for the bytes written as themselves: 0x20 .. 0x7E.
inline bool is_step_printable(unsigned char b) { return b >= 0x20U && b <= 0x7EU; }

// True for a UTF-8 continuation byte.
inline bool is_utf8_cont(unsigned char b) { return (b & 0xC0U) == 0x80U; }

// The low 6 bits of a continuation byte.
inline std::uint32_t utf8_low6(unsigned char b) { return static_cast<std::uint32_t>(b & 0x3FU); }

// The code point at s[i], with i advanced past it. Invalid input gives U+FFFD and advances 1.
inline std::uint32_t next_code_point(std::string_view s, std::size_t& i) {
  const std::size_t n = s.size();
  const unsigned char b0 = static_cast<unsigned char>(s[i]);
  if (b0 < 0x80U) {
    i += 1;
    return static_cast<std::uint32_t>(b0);
  }
  if (b0 >= 0xC2U && b0 <= 0xDFU && i + 1 < n && is_utf8_cont(static_cast<unsigned char>(s[i + 1]))) {
    const std::uint32_t cp =
        (static_cast<std::uint32_t>(b0 & 0x1FU) << 6) | utf8_low6(static_cast<unsigned char>(s[i + 1]));
    i += 2;
    return cp;
  }
  if (b0 >= 0xE0U && b0 <= 0xEFU && i + 2 < n && is_utf8_cont(static_cast<unsigned char>(s[i + 1])) &&
      is_utf8_cont(static_cast<unsigned char>(s[i + 2]))) {
    const std::uint32_t cp = (static_cast<std::uint32_t>(b0 & 0x0FU) << 12) |
                             (utf8_low6(static_cast<unsigned char>(s[i + 1])) << 6) |
                             utf8_low6(static_cast<unsigned char>(s[i + 2]));
    if (cp >= 0x800U && !(cp >= 0xD800U && cp <= 0xDFFFU)) {
      i += 3;
      return cp;
    }
    i += 1;
    return 0xFFFDU;
  }
  if (b0 >= 0xF0U && b0 <= 0xF4U && i + 3 < n && is_utf8_cont(static_cast<unsigned char>(s[i + 1])) &&
      is_utf8_cont(static_cast<unsigned char>(s[i + 2])) && is_utf8_cont(static_cast<unsigned char>(s[i + 3]))) {
    const std::uint32_t cp = (static_cast<std::uint32_t>(b0 & 0x07U) << 18) |
                             (utf8_low6(static_cast<unsigned char>(s[i + 1])) << 12) |
                             (utf8_low6(static_cast<unsigned char>(s[i + 2])) << 6) |
                             utf8_low6(static_cast<unsigned char>(s[i + 3]));
    if (cp >= 0x10000U && cp <= 0x10FFFFU) {
      i += 4;
      return cp;
    }
  }
  i += 1;
  return 0xFFFDU;
}

// Appends value to out as digits uppercase hex digits, most significant first.
inline void push_hex(std::string& out, std::uint32_t value, int digits) {
  static const char kHex[] = "0123456789ABCDEF";
  for (int k = digits - 1; k >= 0; --k) {
    out.push_back(kHex[static_cast<std::size_t>((value >> (4 * k)) & 0xFU)]);
  }
}

}  // namespace detail

// The text of the real x in a STEP file: the fewest significant digits that read back as exactly x,
// in fixed notation for 1e-4 <= |x| < 1e15 and in exponent notation outside it, always with a decimal
// point.
// In: x, a finite double — a length in mm, an angle or a parameter value. No tolerance is involved;
//   the text is compared by reading it back, never by comparing doubles.
// Out: "0." for zero and for -0.0; "6.35", "3.", "100.", "0.0001" in the fixed range; "1.E-06",
//   "9.9999E-05", "2.5E+15", "1.E+100" outside it, the exponent carrying its sign and at least two
//   digits.
// Cost: at most 17 std::snprintf formats and 17 std::strtod reads. Thread safety: x is read only.
inline std::string step_real(double x) {
  if (!(x < 0.0) && !(x > 0.0)) return "0.";

  char buf[64];
  std::string e_text;
  int digits = 17;
  for (int k = 1; k <= 17; ++k) {
    const int len = std::snprintf(buf, sizeof buf, "%.*e", k - 1, x);
    e_text.assign(buf, static_cast<std::size_t>(len));
    digits = k;
    const double back = std::strtod(e_text.c_str(), nullptr);
    if (!(back < x) && !(back > x)) break;
  }

  const std::size_t epos = e_text.find('e');
  const int e10 = std::atoi(e_text.c_str() + epos + 1);
  const double ax = (x < 0.0) ? -x : x;

  if (ax >= 1e-4 && ax < 1e15) {
    const int prec = (digits - 1 - e10 > 0) ? (digits - 1 - e10) : 0;
    const int len = std::snprintf(buf, sizeof buf, "%.*f", prec, x);
    std::string out(buf, static_cast<std::size_t>(len));
    if (out.find('.') == std::string::npos) out.push_back('.');
    return out;
  }

  std::string out = e_text.substr(0, epos);
  if (out.find('.') == std::string::npos) out.push_back('.');
  out.push_back('E');
  out.append(e_text, epos + 1, std::string::npos);
  return out;
}

// The text of the string s in a STEP file: "'" + the converted text + "'".
// In: s, the bytes of a name or label — any bytes at all. A byte 0x20 .. 0x7E is written as itself
//   except '\'' which is written "''" and '\\' which is written "\\" (two backslashes). Any other byte
//   starts a run, decoded as UTF-8 and written in \X2\..\X0\ escapes (4 uppercase hex digits per code
//   point) or, for a code point above 0xFFFF, \X4\..\X0\ (8 digits); bytes that are not valid UTF-8
//   give U+FFFD, one per byte, so no input is refused.
// Out: "" → "''", "it's" → "'it''s'", "a\b" → "'a\\b'", "café" → "'caf\X2\00E9\X0\'",
//   "é→" → "'\X2\00E92192\X0\'", "é😀é" → "'\X2\00E9\X0\\X4\0001F600\X0\\X2\00E9\X0\'",
//   the byte 0xE2 followed by 0x82 → "'\X2\FFFDFFFD\X0\'".
// Cost: linear in s.size(). Thread safety: s is read only.
inline std::string step_string(std::string_view s) {
  std::string out;
  out.push_back('\'');
  std::size_t i = 0;
  while (i < s.size()) {
    const unsigned char b = static_cast<unsigned char>(s[i]);
    if (detail::is_step_printable(b)) {
      if (b == '\'') {
        out.append("''");
      } else if (b == '\\') {
        out.append("\\\\");
      } else {
        out.push_back(static_cast<char>(b));
      }
      i += 1;
      continue;
    }
    std::vector<std::uint32_t> cps;
    while (i < s.size() && !detail::is_step_printable(static_cast<unsigned char>(s[i]))) {
      cps.push_back(detail::next_code_point(s, i));
    }
    std::size_t g = 0;
    while (g < cps.size()) {
      const bool wide = cps[g] > 0xFFFFU;
      std::size_t h = g;
      while (h < cps.size() && static_cast<bool>(cps[h] > 0xFFFFU) == wide) ++h;
      out.append(wide ? "\\X4\\" : "\\X2\\");
      for (std::size_t k = g; k < h; ++k) detail::push_hex(out, cps[k], wide ? 8 : 4);
      out.append("\\X0\\");
      g = h;
    }
  }
  out.push_back('\'');
  return out;
}

}  // namespace cad::io
