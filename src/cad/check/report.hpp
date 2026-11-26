// report.hpp — the text `cad check` prints from a list of CheckResults (SPEC.md §5.5,
// docs/algorithms/checks.md "Output").
//
// One line per result, with the entities first so a person sees which faces a failure involves
// (SPEC §5.5 puts the names on every result):
//
//     FAIL cable_slot.corner[+X+Y]: corner_radius 3 < 3.175 (tool "1/4in endmill")
//     ok   cable_slot.floor: floor_thickness 11 >= 1 (min_floor)
//     ok   m.bore: drill_size 5 = 5 (metric)
//     ok   m.bore: tap_size M5x0.8 in project table
//     ok   top: machine_envelope 20 <= 80 (Z travel)
//     27 checks, 4 failed
//
// `ok` and `FAIL` go in a fixed five-character column so the lines line up and grep well. The
// comparison between the two numbers shows the direction of the rule — ">=" or "<" for a lower limit,
// "<=" or ">" for an upper one — so the line says what was required, not only that it failed. The
// rules with an upper limit are the ones named in is_upper_limit. A rule that asks for one of a list
// of sizes rather than a limit (is_listed_size, e.g. "drill_size") prints "=" when the diameter is
// that size and "!=" when it is not: a size of the table is not a bound the measurement sits under.
// A rule whose result is a name and a verdict in the note rather than a measurement (is_named_value,
// e.g. "tap_size") prints that note where the numbers would go. A thread is a name: the numbers of
// such a result say nothing, and "10 < 10" would read as a wrong inequality.
//
// A number goes through "%.3f" and then loses its trailing zeros and its point. Three decimals of a
// millimetre is a micron, finer than a report needs, and trimming makes 3 read as 3 and not 3.000.
// A listed size goes through "%.6f" instead (size_text): the inch sizes are multiples of
// 25.4/64 = 0.396875 mm, which three decimals cannot print, and standard_drill tells sizes apart
// down to 1e-6 mm, so a diameter that fails by a few microns must not print as the size it missed.
// Both formats are fixed C ones, so every build prints the same characters (D-004).
//
// The last line counts the results passed in rather than the lines printed, so a report filtered to
// the failures still says how many checks ran.
//
// Results stay data for `cad diff` (SPEC §5.6), which compares CheckResults field by field; this is
// their human form, and nothing here reads back what it printed.
//
// Cost: one string per line, one snprintf per number, a copy of every entity name. Thread safety:
// every function is inline and touches only its arguments and locals, so calls on different results
// run concurrently.
//
// Only <cstddef>, <cstdio>, <span>, <string>, <string_view> and "cad/check/result.hpp".
#pragma once

#include <cstddef>
#include <cstdio>
#include <span>
#include <string>
#include <string_view>

#include "cad/check/result.hpp"

namespace cad::check {

// v as report text: std::snprintf "%.3f" into a buffer of 64, then trailing '0's removed, then a
// trailing '.' removed, then "-0" read as "0". So 3 → "3", 3.175 → "3.175", 8/3 → "2.667",
// -0.0001 → "0". A value whose fixed form is longer than the buffer is printed truncated. Gives the
// same characters in every build (D-004).
inline std::string number_text(double v) {
  char buf[64];
  const int written = std::snprintf(buf, sizeof(buf), "%.3f", v);
  int n = written;
  if (n < 0)
    n = 0;
  else if (static_cast<std::size_t>(written) >= sizeof(buf))
    n = static_cast<int>(sizeof(buf)) - 1;  // snprintf returns the length it would have written
  std::string s(buf, static_cast<std::size_t>(n));
  while (!s.empty() && s.back() == '0')
    s.pop_back();
  if (!s.empty() && s.back() == '.')
    s.pop_back();
  if (s == "-0")
    s = "0";
  return s;
}

// v as report text with six decimals: exactly number_text's steps, with "%.6f" in place of "%.3f".
// 5 → "5", 3.175 → "3.175", 25.4/64 → "0.396875", 5.0004 → "5.0004", 8/3 → "2.666667",
// -0.0000001 → "0". A value whose fixed form is longer than the buffer is printed truncated. Gives
// the same characters in every build (D-004).
inline std::string size_text(double v) {
  char buf[64];
  const int written = std::snprintf(buf, sizeof(buf), "%.6f", v);
  int n = written;
  if (n < 0)
    n = 0;
  else if (static_cast<std::size_t>(written) >= sizeof(buf))
    n = static_cast<int>(sizeof(buf)) - 1;  // snprintf returns the length it would have written
  std::string s(buf, static_cast<std::size_t>(n));
  while (!s.empty() && s.back() == '0')
    s.pop_back();
  if (!s.empty() && s.back() == '.')
    s.pop_back();
  if (s == "-0")
    s = "0";
  return s;
}

// True for the rules that ask for one of a list of sizes, not a limit: "drill_size" (compared
// exactly, case-sensitively). False for every other rule.
inline bool is_listed_size(std::string_view rule) noexcept {
  return rule == "drill_size";
}

// True for the rules whose result is a name and a verdict in the note, not two numbers: "tap_size"
// (compared exactly, case-sensitively). False for every other rule.
inline bool is_named_value(std::string_view rule) noexcept {
  return rule == "tap_size";
}

// True for the rules whose requirement is an upper limit (measured <= required passes):
// "corner_depth_ratio", "drill_depth_ratio", "tap_depth_ratio", "tool_reach", "machine_envelope".
// False for every other rule, which is a lower limit (measured >= required passes).
inline bool is_upper_limit(std::string_view rule) noexcept {
  return rule == "corner_depth_ratio" || rule == "drill_depth_ratio" || rule == "tap_depth_ratio" ||
         rule == "tool_reach" || rule == "machine_envelope";
}

// One result as one line, with no newline: "ok   " or "FAIL ", the entities joined by " & ", ": " and
// the rule, then one of three forms. A named value (is_named_value) puts nothing else after the rule
// when the note is empty and " " + note when it is not; measured and required are not printed and not
// looked at. A listed size (is_listed_size) puts " ", size_text(measured), " = " when the result
// passed and " != " when it failed, then size_text(required); r.ok alone picks the sign, and the
// numbers are never compared here. Every other rule puts " ", number_text(measured), " ", the
// comparison (">=" when a lower limit passed, "<" when it failed, "<=" and ">" the same way for an
// upper limit), " ", number_text(required), then " (" + note + ")" when the note is not empty. An
// empty entities list puts nothing between the column and the ':'.
inline std::string result_line(const CheckResult& r) {
  std::string out = r.ok ? "ok   " : "FAIL ";
  for (std::size_t i = 0; i < r.entities.size(); ++i) {
    if (i != 0)
      out += " & ";
    out += r.entities[i];
  }
  out += ": ";
  out += r.rule;
  if (is_named_value(r.rule)) {
    if (!r.note.empty()) {
      out += ' ';
      out += r.note;
    }
    return out;
  }
  out += ' ';
  if (is_listed_size(r.rule)) {
    out += size_text(r.measured);
    out += r.ok ? " = " : " != ";
    out += size_text(r.required);
  } else {
    out += number_text(r.measured);
    out += ' ';
    const bool upper = is_upper_limit(r.rule);
    if (upper) {
      out += r.ok ? "<=" : ">";
    } else {
      out += r.ok ? ">=" : "<";
    }
    out += ' ';
    out += number_text(r.required);
  }
  if (!r.note.empty()) {
    out += " (";
    out += r.note;
    out += ')';
  }
  return out;
}

// The whole report: result_line of every result followed by '\n' — with failures_only, of the failed
// results only — then std::to_string(results.size()) + " checks, " + the number that failed +
// " failed\n". That count line counts every result, including the ones failures_only left out, so an
// empty list gives "0 checks, 0 failed\n" and nothing before it.
inline std::string report_text(std::span<const CheckResult> results, bool failures_only) {
  std::string out;
  std::size_t failed = 0;
  for (const CheckResult& r : results) {
    if (!r.ok)
      ++failed;
    if (failures_only && r.ok)
      continue;
    out += result_line(r);
    out += '\n';
  }
  out += std::to_string(results.size());
  out += " checks, ";
  out += std::to_string(failed);
  out += " failed\n";
  return out;
}

}  // namespace cad::check
