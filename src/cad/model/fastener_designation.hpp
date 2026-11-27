// fastener_designation.hpp — parse_designation(): the text of a fastener's standard designation, the
// third argument of a `fastener` statement (SPEC §6.5, D-044):
//
//     fastener "ISO 4762 M5x12" "screw_1" into base.mount[1].bore
//
// It reads the organisation, the standard's number and the size — a metric thread or a nominal
// diameter and, when the text gives one, a length — so a later task can check the diameter against the
// hole the fastener goes into. Nothing else in the text is stored, and nothing is bought: a designation
// only identifies what is bought (D-035).
//
//     "ISO 4762 M5x12"    -> ISO 4762, thread, diameter 5,   length 12
//     "ISO 4032 M6"       -> ISO 4032, thread, diameter 6,   no length
//     "ISO 7089 5"        -> ISO 7089, no thread, size 5,    no length
//     "ISO 2338 4x20"     -> ISO 2338, no thread, size 4,    length 20
//     "  DIN  912 M2.5x6 " -> DIN 912, thread, diameter 2.5, length 6
//     "ISO 4762 M5x12 A2" -> bad_form; "ANSI 1 M5" -> unknown_org; "ISO 0912 M5" -> bad_number;
//     "ISO 4762 M5X12"    -> bad_size
//
// The rules, in this order — the first failure is the error, and nothing is guessed from a text that
// is not understood.
// 1. Words: split at the space character ' ' only; any run of spaces separates, leading and trailing
//    spaces are ignored. A tab or any other character is part of a word. Not exactly three words is
//    bad_form.
// 2. Word 1 must be exactly "ISO" or "DIN" (upper case), else unknown_org. It becomes org.
// 3. Word 2 must be 1 to 6 characters, all '0'..'9', the first not '0', else bad_number. Its value
//    becomes number.
// 4. Word 3 is the size: a leading 'M' (upper case only) makes it a thread and is removed; in what is
//    left, an 'x' (lower case only) splits it at the FIRST 'x' — before it the diameter, after it the
//    length, and has_length is set — otherwise all of it is the diameter; each part that is present is
//    a size number by rule 5, else bad_size.
// 5. A size number is 1 to 6 digits, then optionally '.' and 1 to 6 digits, and nothing else, with a
//    value greater than 0. Its value is accumulated exactly as written in size_number below, so every
//    build gives the same double (D-004).
// 6. On any error the value is left at its defaults: the Designation is built in a local and assigned
//    to the result only once every check has passed.
//
// Why three words and two organisations only: that covers the metric fasteners the SPEC's example
// uses. Anything else is an error the caller turns into a warning (D-035: a designation only has to
// identify what is bought), so nothing is guessed from a text that is not understood.
//
// Why strict case and no units: `m5`, `M5X12` and `12mm` are not standard spellings, and accepting them
// would make two spellings of one screw two rows of the bill of materials without anyone noticing — the
// bill groups by the exact text (D-035).
//
// Why no leading zero in the number and at most six digits everywhere: a standard's number is a name,
// and the limits keep every value exact in a double and in 32 bits, so no overflow check is needed.
//
// Why a size of 0 is refused: no fastener has it, and a later check divides by the diameter.
//
// Why no strength class, material or coating ("-8.8", "A2") yet: a fourth word is bad_form until a
// decision says what it means.
//
// Cost: O(length of the text) — one pass to split the words, one over the number and one over the
// size. It reads its argument and nothing else, so it is safe to call concurrently; the memory it takes
// is the word list it builds and destroys and the string inside the value it returns.
//
// Includes: <cstddef>, <cstdint>, <string>, <string_view>, <vector>.
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace cad::model {

// What parse_designation refused, in the order the checks run: the first failure is the only error
// reported. none means the text was read.
enum class DesignationError : std::uint8_t {
  none,        // 0 — the text is a designation this function understands
  bad_form,    // 1 — the text is not exactly three words
  unknown_org, // 2 — the first word is not ISO or DIN
  bad_number,  // 3 — the second word is not a standard's number
  bad_size,    // 4 — the third word is not a size
};

// What a designation says: which organisation published the standard, which standard it is, and the
// size of the fastener. Two designations that differ in any way are different texts, and the bill of
// materials keeps them apart (D-035).
struct Designation {
  std::string org;           // "ISO" or "DIN"
  std::uint32_t number = 0;  // the standard's number, as in ISO 4762: 4762
  bool thread = false;       // the size starts with 'M': a metric thread rather than a nominal size
  double diameter = 0.0;     // mm: the thread's nominal diameter, or the nominal size
  bool has_length = false;   // the size gives a length
  double length = 0.0;       // mm; 0 when has_length is false
};

// The outcome of one parse: an error, and on success (error == none) the designation it read. `value`
// holds all defaults whenever an error is set.
struct DesignationResult {
  DesignationError error = DesignationError::none;
  Designation value;
};

namespace detail {

// The value of one digit, 0..9, as a double. The caller has checked the character is '0'..'9'.
inline double digit_value(char c) noexcept {
  return static_cast<double>(static_cast<unsigned char>(c) -
                             static_cast<unsigned char>('0'));
}

// Is `text` one size number — 1 to 6 digits, then optionally '.' and 1 to 6 digits, and nothing else —
// and if so more than 0? Its value in mm goes to `out`; `out` is untouched when this returns false.
//
// The formula is fixed, because the double it gives must be the same in every build (D-004): `whole`
// accumulates the digits before the point with whole = whole * 10.0 + digit, `frac` accumulates the
// digits after the point the same way (0 without a point), and the value is whole + frac / 10^k for the
// k digits after the point, with 10^k built by multiplying 1.0 by 10.0 k times. Nothing here converts
// text to a double with a library function, and only correctly-rounded operations are used.
inline bool size_number(std::string_view text, double& out) noexcept {
  std::size_t i = 0;
  double whole = 0.0;
  std::size_t whole_digits = 0;
  for (; i < text.size() && text[i] >= '0' && text[i] <= '9'; ++i) {
    whole = whole * 10.0 + digit_value(text[i]);
    ++whole_digits;
  }
  if (whole_digits < 1 || whole_digits > 6)
    return false;
  double frac = 0.0;
  std::size_t frac_digits = 0;
  if (i < text.size() && text[i] == '.') {
    ++i;
    for (; i < text.size() && text[i] >= '0' && text[i] <= '9'; ++i) {
      frac = frac * 10.0 + digit_value(text[i]);
      ++frac_digits;
    }
    if (frac_digits < 1 || frac_digits > 6)
      return false;
  }
  if (i != text.size())
    return false;
  double scale = 1.0;
  for (std::size_t k = 0; k < frac_digits; ++k)
    scale *= 10.0;
  const double value = whole + frac / scale;
  if (!(value > 0.0))
    return false;
  out = value;
  return true;
}

}  // namespace detail

// Reads a fastener's standard designation: "ISO 4762 M5x12", "ISO 7089 5", "  DIN  912 M2.5x6 ".
// `text` is the inside of the quoted string, in any number of spaces, and only a space separates
// words. The organisation, the standard's number and the size come back in a Designation, the diameter
// and length in mm.
//
// The rules and the order of the checks are the six written at the top of this file; the first failure
// is the error and leaves `value` at its defaults, so a caller never sees a half-read designation. No
// text is accepted that the rules above do not spell out: a strength class, a material, a coating, a
// unit or a lower-case spelling is an error, not something to interpret.
inline DesignationResult parse_designation(std::string_view text) {
  DesignationResult result;

  // Rule 1: the words, split at ' ' only.
  std::vector<std::string_view> words;
  for (std::size_t i = 0; i < text.size();) {
    while (i < text.size() && text[i] == ' ')
      ++i;
    const std::size_t begin = i;
    while (i < text.size() && text[i] != ' ')
      ++i;
    if (i != begin)
      words.push_back(text.substr(begin, i - begin));
  }
  if (words.size() != 3) {
    result.error = DesignationError::bad_form;
    return result;
  }

  // Rule 2: the organisation, spelled in upper case.
  const std::string_view org = words[0];
  if (org != "ISO" && org != "DIN") {
    result.error = DesignationError::unknown_org;
    return result;
  }

  // Rule 3: the standard's number, 1 to 6 digits with no leading zero.
  const std::string_view number_text = words[1];
  if (number_text.empty() || number_text.size() > 6 || number_text[0] == '0') {
    result.error = DesignationError::bad_number;
    return result;
  }
  std::uint32_t number = 0;
  for (const char c : number_text) {
    if (c < '0' || c > '9') {
      result.error = DesignationError::bad_number;
      return result;
    }
    number = number * 10u + static_cast<std::uint32_t>(detail::digit_value(c));
  }

  // Rules 4 and 5: the size, built in a local so an error leaves the result's value untouched.
  Designation value;
  value.org = std::string(org);
  value.number = number;
  std::string_view size = words[2];
  if (!size.empty() && size[0] == 'M') {
    value.thread = true;
    size = size.substr(1);
  }
  const std::size_t x = size.find('x');
  const std::string_view diameter_text = (x == std::string_view::npos) ? size : size.substr(0, x);
  if (!detail::size_number(diameter_text, value.diameter)) {
    result.error = DesignationError::bad_size;
    return result;
  }
  if (x != std::string_view::npos) {
    if (!detail::size_number(size.substr(x + 1), value.length)) {
      result.error = DesignationError::bad_size;
      return result;
    }
    value.has_length = true;
  }

  result.value = value;
  return result;
}

}  // namespace cad::model
