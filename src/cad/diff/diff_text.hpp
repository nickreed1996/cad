// diff_text.hpp — the text form of the changes diff_trees finds (SPEC §7.1, design note
// docs/algorithms/diff.md, "Text form"): one line per change, in the order the changes came in.
//
// The prefixes are the ones a reader already knows from a text diff, so the lines read like one and
// grep like one: "-" removed, "+" added, ">" moved, "~" changed and renamed. A line is the
// statement's keyword with its head text after it, put after the labels of the enclosing statements
// and ": " when there are any; a changed line shows the old head, the arrow and the new head, a
// moved line ends in " (moved)", a renamed line ends in " (renamed)" and shows the old head, the
// arrow and the new head — an op renamed with a `was` record is one line, not a removal and an
// addition (D-013). The path is not printed: the text is for people to read, the Change list is for
// tools.
//
// The arrow is the one SPEC §7.1 uses, U+2192. It is written in the source as the escaped UTF-8
// sequence "\xE2\x86\x92" with one space on each side, so no raw arrow byte is stored in this file.
//
// A statement that only exists in one version is one line: diff_trees gives it a single change and
// says nothing about the statements inside it.
//
// Cost: one pass over the changes, one line each, appended into a single string.
// Thread safety: change_line and diff_text only read what they are given and write state local to the
// call, so they may run concurrently on any number of threads; the changes may be shared, the string
// a call returns may not.
#pragma once

#include <span>
#include <string>

#include "cad/diff/tree_diff.hpp"

namespace cad::diff {

namespace detail {

// keyword, or keyword + " " + head when head is not empty.
inline std::string with_head(const std::string& keyword, const std::string& head) {
  if (head.empty()) return keyword;
  return keyword + " " + head;
}

}  // namespace detail

// One line for one change, without a newline. W is "" when c.where is empty, else c.where + ": ".
//   removed: "- " + W + with_head(keyword, old_head)
//   added:   "+ " + W + with_head(keyword, new_head)
//   moved:   "> " + W + with_head(keyword, new_head) + " (moved)"
//   changed: "~ " + W + with_head(keyword, old_head), then the arrow, then new_head, or "(none)"
//            when new_head is empty
//   renamed: "~ " + W + with_head(keyword, old_head), then the arrow, then new_head, then
//            " (renamed)"
// The arrow is U+2192: the bytes "\xE2\x86\x92" with one space on each side. path is not printed.
// May throw std::bad_alloc.
inline std::string change_line(const Change& c) {
  const std::string w = c.where.empty() ? std::string() : c.where + ": ";
  switch (c.kind) {
  case ChangeKind::removed:
    return "- " + w + detail::with_head(c.keyword, c.old_head);
  case ChangeKind::added:
    return "+ " + w + detail::with_head(c.keyword, c.new_head);
  case ChangeKind::moved:
    return "> " + w + detail::with_head(c.keyword, c.new_head) + " (moved)";
  case ChangeKind::changed:
    return "~ " + w + detail::with_head(c.keyword, c.old_head) + " \xE2\x86\x92 " +
           (c.new_head.empty() ? std::string("(none)") : c.new_head);
  case ChangeKind::renamed:
    return "~ " + w + detail::with_head(c.keyword, c.old_head) + " \xE2\x86\x92 " + c.new_head +
           " (renamed)";
  }
  return std::string();
}

// The whole diff as text: change_line of each change in order, each followed by "\n". Empty when
// there are no changes. May throw std::bad_alloc.
inline std::string diff_text(std::span<const Change> changes) {
  std::string out;
  for (const Change& c : changes) {
    out += change_line(c);
    out += '\n';
  }
  return out;
}

}  // namespace cad::diff
