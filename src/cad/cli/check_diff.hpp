// check_diff.hpp — which rule results changed between two builds (SPEC.md §7.1, the checks level of
// the diff: "min wall 11.0 -> 9.0").
//
// Given the CheckResult lists of two runs of the checks (cad::check::run_checks), it says which
// results disappeared, which appeared, and which stayed the same check but gave a different answer.
// This lives in cli rather than in check or diff because the two have the same rank and a module
// includes only lower-ranked ones (docs/architecture.md); cli is above both, so it may use the
// CheckResult of check and print the diff of diff.
//
// A result is matched to its earlier self by rule and entities: the identity of a check is which
// faces it looked at and what it measured, not what it measured last time. Two results share a key
// when their rule strings are equal and their entities vectors hold the same names in the same
// order. Each new result is used by at most one old result, so a key that appears several times pairs
// its occurrences in order and leaves the surplus to the added and removed lists.
//
// A pair counts as changed when ok differs, the note differs, or |measured| or |required| differ by
// more than tol: two numbers within tol of each other are the same measurement, ok and note are
// compared exactly. tol is a parameter, never a hidden constant.
//
// The text puts the prefix of each change in front of a line: '-' and '+' as the source diff uses
// them, '~' for a pair whose numbers moved. Removed and added lines are the report's own
// result_line, so they read like the output of `cad check`. A changed line names the new result
// (entities, rule), then the old and new measured values around the arrow the source diff uses, then
// the new status and, when ok flipped, whether the check was fixed or broken:
//
//     ~ cable_slot.floor: floor_thickness 11 -> 9 ok
//     ~ cable_slot.corner[+X+Y]: corner_radius 3 -> 3 FAIL (broken)
//
// Output order is fixed by the input order (every old result in turn, then the unused new results),
// never by a hash or a pointer, so the same two runs give the same text in every build (D-004).
//
// Cost: O(N_old * N_new) key comparisons and a copy of each result that changed, for the tens of
// results a part has. Thread safety: both functions are inline and touch only their arguments and
// locals, so calls on different result lists run concurrently.
//
// Only <cmath>, <cstddef>, <cstdint>, <span>, <string>, <vector> and the two check headers.
#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

#include "cad/check/report.hpp"
#include "cad/check/result.hpp"

namespace cad::cli {

// What happened to one check result between two runs.
enum class CheckChangeKind : std::uint8_t { removed, added, changed };

// One change: removed carries old_result, added carries new_result, changed carries both (the other
// field is a default CheckResult).
struct CheckChange {
  CheckChangeKind kind = CheckChangeKind::changed;
  cad::check::CheckResult old_result;
  cad::check::CheckResult new_result;
};

// Two results have the same key when their rule strings are equal and their entities vectors are
// equal (same names in the same order).
// 1. used = a flag per new result, all false. For each old result a, in order: j = the first new
//    result with the same key and used[j] false. None gives {removed, a}. Else used[j] = true and
//    b = that result; when a.ok != b.ok, or std::fabs(a.measured - b.measured) > tol, or
//    std::fabs(a.required - b.required) > tol, or a.note != b.note, it gives {changed, a, b}; else
//    nothing.
// 2. Then each new result with used false, in order, gives {added, that result}.
// Returns the changes in that order, and nothing when nothing did. tol is the largest difference of
// measured or required that still counts as the same value; ok and note are compared exactly.
inline std::vector<CheckChange> check_diff(std::span<const cad::check::CheckResult> old_results,
                                           std::span<const cad::check::CheckResult> new_results,
                                           double tol) {
  std::vector<CheckChange> out;
  std::vector<bool> used(new_results.size(), false);
  for (const cad::check::CheckResult& a : old_results) {
    std::size_t j = new_results.size();
    for (std::size_t k = 0; k < new_results.size(); ++k) {
      if (!used[k] && a.rule == new_results[k].rule && a.entities == new_results[k].entities) {
        j = k;
        break;
      }
    }
    if (j == new_results.size()) {
      CheckChange c;
      c.kind = CheckChangeKind::removed;
      c.old_result = a;
      out.push_back(c);
      continue;
    }
    used[j] = true;
    const cad::check::CheckResult& b = new_results[j];
    const double dm = std::fabs(a.measured - b.measured);
    const double dr = std::fabs(a.required - b.required);
    if (a.ok != b.ok || dm > tol || dr > tol || a.note != b.note) {
      CheckChange c;
      c.kind = CheckChangeKind::changed;
      c.old_result = a;
      c.new_result = b;
      out.push_back(c);
    }
  }
  for (std::size_t k = 0; k < new_results.size(); ++k) {
    if (used[k])
      continue;
    CheckChange c;
    c.kind = CheckChangeKind::added;
    c.new_result = new_results[k];
    out.push_back(c);
  }
  return out;
}

// One line per change, each ending in "\n":
//   removed: "- " + result_line(old_result)
//   added:   "+ " + result_line(new_result)
//   changed: "~ " + new_result's entities joined by " & " + ": " + new_result.rule + " " +
//            number_text(old_result.measured) + " \xE2\x86\x92 " (a space, the UTF-8 arrow U+2192, a
//            space) + number_text(new_result.measured) + " ok" or " FAIL" (from new_result.ok), then,
//            only when old_result.ok != new_result.ok: " (fixed)" when new_result.ok, else
//            " (broken)".
// Empty for no changes.
inline std::string check_diff_text(std::span<const CheckChange> changes) {
  std::string out;
  for (const CheckChange& c : changes) {
    switch (c.kind) {
    case CheckChangeKind::removed:
      out += "- ";
      out += cad::check::result_line(c.old_result);
      out += '\n';
      break;
    case CheckChangeKind::added:
      out += "+ ";
      out += cad::check::result_line(c.new_result);
      out += '\n';
      break;
    case CheckChangeKind::changed: {
      out += "~ ";
      const std::vector<std::string>& ents = c.new_result.entities;
      for (std::size_t i = 0; i < ents.size(); ++i) {
        if (i != 0)
          out += " & ";
        out += ents[i];
      }
      out += ": ";
      out += c.new_result.rule;
      out += ' ';
      out += cad::check::number_text(c.old_result.measured);
      out += " \xE2\x86\x92 ";
      out += cad::check::number_text(c.new_result.measured);
      out += c.new_result.ok ? " ok" : " FAIL";
      if (c.old_result.ok != c.new_result.ok)
        out += c.new_result.ok ? " (fixed)" : " (broken)";
      out += '\n';
      break;
    }
    }
  }
  return out;
}

}  // namespace cad::cli
