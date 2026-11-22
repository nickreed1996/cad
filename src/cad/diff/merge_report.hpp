// merge_report.hpp — the text form of the conflicts a merge could not decide (SPEC §7.2.2, design
// note docs/algorithms/merge.md, "Conflicts"): one line per conflict, in the order the conflicts
// came in. `cad merge` prints these lines when a merge cannot be written.
//
// A line starts with the kind SPEC §7.2.2 names and then the entity, so a person can find the
// statement in the file and a script can grep the kind. A statement one side deleted is shown as the
// other side still has it, since that is the text the reader can find in a file.
//
// The kind is "parameter", "structural" or "order"; W is "" when the conflict's where is empty, else
// where + ": "; L(x) is merge_label(keyword, x) and V(x) is merge_value(x). The five shapes:
//   order, both sides the same text:
//     conflict (order): W + L(ours) + " moved to two different places"
//       conflict (order): op face_mill "top" moved to two different places
//   order, two different texts:
//     conflict (order): W + L(ours) + " (ours) and " + L(theirs) + " (theirs) at the same point"
//       conflict (order): op pocket "rib" (ours) and op pocket "pad" (theirs) at the same point
//   in the base, ours and theirs:
//     conflict (parameter): W + L(base) + " -> ours: " + V(ours) + ", theirs: " + V(theirs)
//       conflict (parameter): op pocket "slot": depth 8 \xE2\x86\x92 ours: 10, theirs: 12
//   in the base and ours only:
//     conflict (structural): W + L(ours) + ": changed by ours, deleted by theirs"
//       conflict (structural): op pocket "wire": changed by ours, deleted by theirs
//   in the base and theirs only:
//     conflict (structural): W + L(theirs) + ": deleted by ours, changed by theirs"
//   otherwise, added by both sides:
//     conflict (structural): W + L(ours) + ": added by both sides, theirs: " + V(theirs)
//       conflict (structural): param w = 1: added by both sides, theirs: w = 2
//
// The arrow is the one SPEC §7.2.2 uses, U+2192. It is written in the source as the escaped UTF-8
// sequence "\xE2\x86\x92" with one space on each side, so no raw arrow byte is stored in this file.
//
// Determinism (D-004): a line depends on the conflict alone — the text is built by concatenation
// from the conflict's own fields, so the same conflicts always give the same bytes.
// Cost: one pass over the conflicts, one line each, appended into a single string.
// Thread safety: conflict_line and conflicts_text only read what they are given and write state
// local to the call, so they may run concurrently on any number of threads; the conflicts may be
// shared, the string a call returns may not.
#pragma once

#include <span>
#include <string>

#include "cad/diff/merge3.hpp"

namespace cad::diff {

namespace detail {

// keyword, or keyword + " " + head when head is not empty.
inline std::string merge_label(const std::string& keyword, const std::string& head) {
  if (head.empty()) return keyword;
  return keyword + " " + head;
}

// head, or "(none)" when head is empty.
inline std::string merge_value(const std::string& head) {
  if (head.empty()) return std::string("(none)");
  return head;
}

}  // namespace detail

// One line for one conflict, without a newline. The line is "conflict (" + kind + "): " + W with one
// of the five shapes in this file's header after it, chosen by the conflict's kind and its in_ flags;
// the order shape ignores the in_ flags.
inline std::string conflict_line(const Conflict& c) {
  const auto L = [&c](const std::string& x) { return detail::merge_label(c.keyword, x); };
  const auto V = [](const std::string& x) { return detail::merge_value(x); };
  std::string kind = "parameter";
  switch (c.kind) {
  case ConflictKind::parameter:
    kind = "parameter";
    break;
  case ConflictKind::structural:
    kind = "structural";
    break;
  case ConflictKind::order:
    kind = "order";
    break;
  }
  std::string line = "conflict (" + kind + "): ";
  if (!c.where.empty()) line += c.where + ": ";
  if (c.kind == ConflictKind::order) {
    if (c.ours == c.theirs) return line + L(c.ours) + " moved to two different places";
    return line + L(c.ours) + " (ours) and " + L(c.theirs) + " (theirs) at the same point";
  }
  if (c.in_base && c.in_ours && c.in_theirs)
    return line + L(c.base) + " \xE2\x86\x92 ours: " + V(c.ours) + ", theirs: " + V(c.theirs);
  if (c.in_base && c.in_ours)
    return line + L(c.ours) + ": changed by ours, deleted by theirs";
  if (c.in_base && c.in_theirs)
    return line + L(c.theirs) + ": deleted by ours, changed by theirs";
  return line + L(c.ours) + ": added by both sides, theirs: " + V(c.theirs);
}

// conflict_line of each conflict, in order, each followed by '\n'. Empty for no conflicts.
inline std::string conflicts_text(std::span<const Conflict> conflicts) {
  std::string text;
  for (const Conflict& c : conflicts) {
    text += conflict_line(c);
    text += '\n';
  }
  return text;
}

}  // namespace cad::diff
