// rename_hints.hpp — the "possible rename" lines a source diff may offer for an op of the old
// version that disappeared and reappeared under another name with nothing else changed
// (SPEC §3.5.2, D-013, design note docs/algorithms/rename.md).
//
// What counts as a possible rename: both sides are named ops — keyword "op", at least two arguments,
// and args[1] a string literal, which is the op's name — and everything but that name is equal. The
// test is the same type and the same parameters, exactly: the same number of arguments; the same
// text for every argument except index 1, compared as format_expr text; has_value equal and
// has_block equal; the same value text when a value is present; bodies of the same size whose
// statements are same_statement in pairs in order. Because the comparison is format_expr text and
// same_statement is canonical, comments, layout and the spelling of numbers never break a hint. An
// op that changed anything besides its name gets no hint: a different kind (args[0]), a different
// parameter, a new value or a block gained or dropped all fail the test. There is no similarity
// score to tune — either nothing but the name differs or there is no hint.
//
// Why a hint and not a rename: two ops of the same kind with the same parameters are very likely one
// op that was renamed, but they may equally be a deletion and a new op that happens to look alike.
// Only the `was` record that `cad mv` writes says which (D-013), and this file has no record to
// read — it runs on two trees. So the diff stays what it already is, a removal and an addition, and a
// hint only tells a reader what to check and how to make the rename explicit. A rename found with
// its record is reported by the diff itself, as a renamed line (cad/diff/diff_text.hpp); a hint is
// never that line.
//
// Which ops are paired: only the two roots' own blocks, where ops live. An old op counts only when
// match_blocks gives it no pair, so a new op that already is it — by its key or by its `was`
// record — is never a candidate. Candidates are taken in file order: the first unused new named op
// that passes the test is the one, so each new op serves at most one hint, and an old op with no
// such new op produces nothing.
//
// One hint is one line: "? op " + the old head text + the arrow + the new head text +
// " (possible rename)", where the arrow is U+2192, written in the source as the escaped bytes
// "\xE2\x86\x92" with one space on each side as in diff_text.hpp, so no raw arrow byte is stored in
// this file. For `op pocket "cable_slot"` in the old version and `op pocket "wire_slot"` in the new
// one the line is
//   ? op pocket "cable_slot" \xE2\x86\x92 pocket "wire_slot" (possible rename)
// with no newline; rename_hints_text adds the newline after each line.
//
// Determinism (D-004): the result depends only on the two trees. match_blocks, head_text and
// format_expr are fixed and identical in every build and on every thread count, and every loop here
// runs in tree order, so the same two trees give the same hints in the same order however the work is
// scheduled. Nothing is ordered by pointer address or hash-table iteration.
// Cost: match_blocks plus one scan of the unmatched old ops against the new ops — quadratic in the
// size of the root block; blocks are small. same_but_name stops at the first argument that differs.
// Recursion: same_but_name recurses through same_statement, once per nested block.
// Thread safety: every function here is pure — the trees are only read and each result is a fresh
// value — so they are safe to call concurrently from any number of threads.
#pragma once

#include <cstddef>
#include <span>
#include <string>
#include <vector>

#include "cad/diff/block_match.hpp"
#include "cad/diff/stmt_text.hpp"
#include "cad/lang/ast.hpp"
#include "cad/lang/expr_format.hpp"
#include "cad/lang/parser.hpp"

namespace cad::diff {

// One possible rename: the head text of the op in the old version and in the new one, as
// head_text writes them (for `op pocket "cable_slot"`, old_head is `pocket "cable_slot"`). The
// keyword is not part of either; rename_hint_line adds it back.
struct RenameHint {
  std::string old_head;
  std::string new_head;
};

namespace detail {

// True when statement s of t is an op with a name: keyword "op", at least two arguments, and
// args[1] a String node — the op's name.
// In: t a tree as produced by parse_file and s an index into t.statements (the caller guarantees it
// is in range, and args[1] is an index into t.exprs). Out: true or false.
// May throw std::bad_alloc; nothing else.
inline bool named_op(const cad::lang::SyntaxTree& t, cad::lang::StmtId s) {
  const cad::lang::Statement& st = t.statements[s];
  if (st.keyword != "op") return false;
  if (st.args.size() < 2) return false;
  return t.exprs[st.args[1]].kind == cad::lang::ExprKind::String;
}

// True when sa (tree a) and sb (tree b) are equal but for their name: the same number of arguments;
// has_value equal; has_block equal; format_expr equal for every argument except index 1 — the op's
// name, the only thing allowed to differ; format_expr of the two values equal when they have a value;
// bodies of the same size with same_statement for each pair in order.
// In: two trees as produced by parse_file and one index into the statements of each (the caller
// guarantees they are in range and that every argument and value id is in range of its own tree).
// Out: true or false. The keywords are not compared, and neither is anything else about the two
// statements beyond the list above. Comments, layout and the spelling of numbers do not count,
// because format_expr and same_statement are canonical. Recurses once per nested block, through
// same_statement. May throw std::bad_alloc; nothing else.
inline bool same_but_name(const cad::lang::SyntaxTree& a, cad::lang::StmtId sa,
                          const cad::lang::SyntaxTree& b, cad::lang::StmtId sb) {
  const cad::lang::Statement& st_a = a.statements[sa];
  const cad::lang::Statement& st_b = b.statements[sb];
  if (st_a.args.size() != st_b.args.size()) return false;
  if (st_a.has_value != st_b.has_value) return false;
  if (st_a.has_block != st_b.has_block) return false;
  const std::span<const cad::lang::Expr> na(a.exprs);
  const std::span<const cad::lang::Expr> nb(b.exprs);
  for (std::size_t i = 0; i < st_a.args.size(); ++i) {
    if (i == 1) continue;
    if (cad::lang::format_expr(na, st_a.args[i]) != cad::lang::format_expr(nb, st_b.args[i])) {
      return false;
    }
  }
  if (st_a.has_value &&
      cad::lang::format_expr(na, st_a.value) != cad::lang::format_expr(nb, st_b.value)) {
    return false;
  }
  if (st_a.body.size() != st_b.body.size()) return false;
  for (std::size_t i = 0; i < st_a.body.size(); ++i) {
    if (!same_statement(a, st_a.body[i], b, st_b.body[i])) return false;
  }
  return true;
}

}  // namespace detail

// The possible renames from the old tree a to the new tree b, in the order their old ops appear.
// In: a the old tree and b the new one, each as produced by parse_file. Only the two roots' own
// blocks are looked at, where ops live: A = a.statements[a.root].body, B = b.statements[b.root].body.
// Out: the hints. m = match_blocks(a, A, b, B) and used is true for every statement of B that is some
// m.pair[i], so a new statement that already is an old one — by its key or by a `was` record — is
// never a candidate. Then, for i over A in order with m.pair[i] == kNoMatch and named_op(a, A[i]),
// the first j in order with !used[j], named_op(b, B[j]) and same_but_name(a, A[i], b, B[j]) gives the
// hint {head_text(a, A[i]), head_text(b, B[j])} and sets used[j]; with no such j there is no hint for
// i. Each new op therefore serves at most one hint, and every other change in the two trees — an op
// renamed with its record, one that changed a parameter, a param at the top level — gives nothing
// here. Cost: quadratic in the size of the root block; blocks are small.
// May throw std::bad_alloc; nothing else.
inline std::vector<RenameHint> rename_hints(const cad::lang::SyntaxTree& a,
                                            const cad::lang::SyntaxTree& b) {
  std::vector<RenameHint> out;
  const std::span<const cad::lang::StmtId> A(a.statements[a.root].body);
  const std::span<const cad::lang::StmtId> B(b.statements[b.root].body);
  const BlockMatch m = match_blocks(a, A, b, B);
  std::vector<bool> used(B.size(), false);
  for (const std::size_t j : m.pair) {
    if (j != kNoMatch) used[j] = true;
  }
  for (std::size_t i = 0; i < A.size(); ++i) {
    if (m.pair[i] != kNoMatch) continue;
    if (!detail::named_op(a, A[i])) continue;
    for (std::size_t j = 0; j < B.size(); ++j) {
      if (used[j]) continue;
      if (!detail::named_op(b, B[j])) continue;
      if (!detail::same_but_name(a, A[i], b, B[j])) continue;
      out.push_back(RenameHint{head_text(a, A[i]), head_text(b, B[j])});
      used[j] = true;
      break;
    }
  }
  return out;
}

// One hint as one line, without a newline:
//   "? op " + old_head + " \xE2\x86\x92 " + new_head + " (possible rename)"
// The arrow is U+2192: the bytes "\xE2\x86\x92" with one space on each side. Both head texts are
// written as given, so a hint built from text other than head_text's shows that text verbatim.
// May throw std::bad_alloc.
inline std::string rename_hint_line(const RenameHint& h) {
  return "? op " + h.old_head + " \xE2\x86\x92 " + h.new_head + " (possible rename)";
}

// The hints as text: rename_hint_line of each in order, each followed by '\n'. Empty when hints is
// empty. May throw std::bad_alloc.
inline std::string rename_hints_text(std::span<const RenameHint> hints) {
  std::string out;
  for (const RenameHint& h : hints) {
    out += rename_hint_line(h);
    out += '\n';
  }
  return out;
}

}  // namespace cad::diff
