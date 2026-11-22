// The merged file's text: merge_text() puts it together from whole lines of ours' and theirs'
// canonical texts as the merge plan says (SPEC §7.2, docs/algorithms/merge.md "The merged text").
//
// Why lines and not a fresh printout: printing the merged tree afresh would need the comments of two
// files attached to one new tree. Taking each statement's lines from the side that owns it keeps every
// comment with the statement it was written for, and costs nothing when only one side changed a file:
// the merged text is then that side's canonical text, byte for byte.
//
// The facts about canonical text (format_file's output) that make whole lines enough: every statement
// starts its own line; a statement with a block has its '{' on its header line (line == open_line); a
// block with nothing in it is '{}' on that line (end_line == line), otherwise the closing '}' is alone
// on line end_line, possibly followed by a comment; a comment after code is on the same line after two
// spaces. Lines and columns are 1-based.
//
// A statement's slice is the lines of its own text: lead_lines()[s] through end_line. The first line of
// a block's first statement is the line after the owner's '{', and after that it is the line after the
// previous statement's end_line, so the blank lines and own-line comments above a statement belong to
// its slice and travel with it.
//
// emit() has three header cases: whole (the statement as its side has it, also the case of a statement
// with no block and of one whose line is past the end of the side's lines); an open block ('{' at the
// end of the header line, '}' alone on end_line); and '{}' opened here, where the side's '{}' is
// replaced by '{' and a closing line built at the statement's own column.
//
// Which comments are kept from which side: above a statement, from the side that statement comes from;
// at the end of a merged block and after the root, from ours.
//
// Left to the formatter (a later task), deliberately not done here: the result is not formatted again,
// so a block every statement of which was deleted comes out as '{' and '}' on two lines, and blank
// lines can double. With conflicts the plan keeps ours' statements and the text is still put together;
// the caller decides not to write it.
//
// Reproducibility (D-004): the result depends on the plan, the two trees and the two texts alone, and
// is built by copying lines, so it is bit-identical in every build. Cost: linear in the two texts plus
// the plan. Recursion depth: emit() recurses once per nesting level, and the parser allows at most 64
// nested blocks (kMaxOpenBlocks in cad/lang/parser.cpp). Thread safety: every function here is pure,
// reading only its arguments and returning a fresh value, so any of them is safe to call concurrently
// from any number of threads.
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "cad/diff/merge3.hpp"
#include "cad/lang/parser.hpp"

namespace cad::diff {

namespace detail {

// text cut at each '\n', the '\n' left out. A last piece with no '\n' after it is a line too when it
// is not empty: "a\n\n  b\n" -> {"a", "", "  b"}; "a\nb" -> {"a", "b"}; "" -> {}; "\n" -> {""}.
// text: the whole file, bytes only; no encoding or line-end rule beyond '\n'. Returns one view per
// line, each pointing into text, which must outlive them. Linear in text. Thread safety: pure.
inline std::vector<std::string_view> text_lines(std::string_view text) {
  std::vector<std::string_view> out;
  std::size_t start = 0;
  for (std::size_t i = 0; i < text.size(); ++i) {
    if (text[i] == '\n') {
      out.push_back(text.substr(start, i - start));
      start = i + 1;
    }
  }
  if (start < text.size()) out.push_back(text.substr(start));
  return out;
}

// For every statement of t, the first line of its slice: 1 for a statement that is in no body (the
// root); for the statements of a body, in order: the line after the previous statement's end_line, and
// for the first one the line after the owner's open_line. (For each statement p of t.statements:
// prev = p.open_line; for each c of p.body: lead[c] = prev + 1, prev = c's end_line.) Indexed by
// StmtId, so lead.size() == t.statements.size(); a statement of t that is in no body gives 1. Needs t
// to be the tree parsed from canonical text, where a statement's slice never overlaps the previous
// one's. Linear in t. Thread safety: pure.
inline std::vector<std::uint32_t> lead_lines(const cad::lang::SyntaxTree& t) {
  std::vector<std::uint32_t> lead(t.statements.size(), 1);
  for (std::size_t p = 0; p < t.statements.size(); ++p) {
    std::uint32_t prev = t.statements[p].open_line;
    for (const cad::lang::StmtId c : t.statements[p].body) {
      lead[c] = prev + 1;
      prev = t.statements[c].end_line;
    }
  }
  return lead;
}

// One side: its tree, the lines of its text, and lead_lines of its tree. The two agree: lines is
// text_lines() of the text tree was parsed from, lead is lead_lines() of tree. The views in lines
// point into the caller's text, which must outlive the MergeSide. All three are read-only once built.
struct MergeSide {
  const cad::lang::SyntaxTree* tree = nullptr;
  std::vector<std::string_view> lines;
  std::vector<std::uint32_t> lead;
};

// Appends lines first..last (1-based, both included) to out, each followed by '\n'. Line numbers below
// 1 or above lines.size() are skipped; first > last appends nothing. out grows by the lines' total
// length. Thread safety: touches only out.
inline void append_lines(std::string& out, const std::vector<std::string_view>& lines,
                         std::uint32_t first, std::uint32_t last) {
  if (first < 1) first = 1;
  const std::uint32_t n = static_cast<std::uint32_t>(lines.size());
  for (std::uint32_t i = first; i <= last && i <= n; ++i) {
    out += lines[i - 1];
    out += '\n';
  }
}

// Appends the text of node n and everything in it. A is ours, B is theirs. n: a node of a plan from
// merge_trees(base, a, b); A/B hold exactly those trees, and the statement n.side names in n must be a
// statement of that side's tree (merge_trees guarantees this for the nodes it returns). Returns
// nothing; out gains the text of the statement, its block and the lines above it. The steps, in order:
// 1. If n.whole, or st has no block, or st.line is 0 or above X.lines.size(): append X's lines
//    X.lead[s] .. st.end_line and return (X = A when n.side is ours else B, s = n.ours or n.theirs
//    accordingly, st = X.tree->statements[s]). A statement taken whole brings the blank lines and
//    own-line comments above it, and every comment on its lines. The "no block" case only happens with
//    a conflict.
// 2. Append X's lines X.lead[s] .. st.line - 1, the lines above the header, and read the header line L.
// 3. The header and the closing line: when st.end_line > st.line the block is open in X, so append L
//    and the closing line is X's line st.end_line (empty when that line does not exist); otherwise X
//    has '{}' on the header line, so append L up to the '{' then '{', and the closing line is
//    st.column - 1 spaces, '}', and what followed the '}' on L (the comment that trailed '{}' now
//    trails the closing line).
// 4. Append every child of n.children, in order.
// 5. Ours' own-line comments at the end of the block, when n.ours is a statement of ours whose block
//    is open: the lines of ours' after its last body statement (after its '{' when the body is empty)
//    up to the line before its '}'.
// 6. Append the closing line.
// Cost: linear in the text emitted. Recurses once per nesting level, at most 64 deep. Thread safety:
// pure apart from appending to out, so it is safe to call concurrently on distinct out strings.
inline void emit(const MergeNode& n, const MergeSide& A, const MergeSide& B, std::string& out) {
  const bool ours = (n.side == Side::ours);
  const MergeSide& X = ours ? A : B;
  const cad::lang::StmtId s = ours ? n.ours : n.theirs;
  const cad::lang::Statement& st = X.tree->statements[s];

  // 1: whole statement, or nothing to open.
  if (n.whole || !st.has_block || st.line == 0 || st.line > X.lines.size()) {
    append_lines(out, X.lines, X.lead[s], st.end_line);
    return;
  }

  // 2: what is above the header, and the header line itself.
  append_lines(out, X.lines, X.lead[s], st.line - 1);
  const std::string_view L = X.lines[static_cast<std::size_t>(st.line) - 1];

  // 3: the header and the closing line.
  std::string closing;
  if (st.end_line > st.line) {
    out += L;
    out += '\n';
    if (st.end_line <= X.lines.size()) closing = std::string(X.lines[static_cast<std::size_t>(st.end_line) - 1]);
  } else {
    out.append(L.data(), static_cast<std::size_t>(st.open_column) - 1);
    out += "{\n";
    const std::size_t spaces = static_cast<std::size_t>(st.column) - 1;
    closing = std::string(spaces, ' ');
    closing += '}';
    const std::size_t tail = static_cast<std::size_t>(st.open_column) + 1;
    if (tail <= L.size()) closing.append(L.data() + tail, L.size() - tail);
  }

  // 4: the merged block.
  for (const MergeNode& c : n.children) emit(c, A, B, out);

  // 5: ours' own-line comments at the end of the block.
  if (n.ours != kNoStmt) {
    const cad::lang::Statement& so = A.tree->statements[n.ours];
    if (so.has_block && so.end_line > so.line) {
      const std::uint32_t after =
          so.body.empty() ? so.open_line : A.tree->statements[so.body.back()].end_line;
      append_lines(out, A.lines, after + 1, so.end_line - 1);
    }
  }

  // 6: close the block.
  out += closing;
  out += '\n';
}

}  // namespace detail

// The text of the merged file. root: the plan from merge_trees(base, a, b). text_a / text_b: the
// canonical text of ours / theirs; a / b: the trees parsed from exactly those texts, so their
// positions are positions in them. Returns the lines the plan selects, each ended with '\n': the
// statement slices in plan order, then the lines after the root's end_line from theirs when root.whole
// and root.side is theirs, from ours otherwise. The result is not formatted again: a block every
// statement of which was deleted comes out as '{' and '}' on two lines, and blank lines can double, so
// the caller runs the formatter over it. With conflicts the plan keeps ours' statements and the text is
// still put together; the caller decides not to write it. When only one side changed the file the
// result is that side's canonical text, byte for byte. Cost: linear in the two texts plus the plan.
// Depends on the plan, the two trees and the two texts alone (D-004). Thread safety: pure.
inline std::string merge_text(const MergeNode& root, const cad::lang::SyntaxTree& a,
                              std::string_view text_a, const cad::lang::SyntaxTree& b,
                              std::string_view text_b) {
  const detail::MergeSide A{&a, detail::text_lines(text_a), detail::lead_lines(a)};
  const detail::MergeSide B{&b, detail::text_lines(text_b), detail::lead_lines(b)};
  std::string out;
  detail::emit(root, A, B, out);
  const bool from_theirs = (root.whole && root.side == Side::theirs);
  const detail::MergeSide& T = from_theirs ? B : A;
  const cad::lang::SyntaxTree& tree = from_theirs ? b : a;
  const cad::lang::Statement& r = tree.statements[tree.root];
  detail::append_lines(out, T.lines, r.end_line + 1, static_cast<std::uint32_t>(T.lines.size()));
  return out;
}

}  // namespace cad::diff
