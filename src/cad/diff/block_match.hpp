// block_match.hpp — the two questions a three-way merge asks about statements: when a statement of
// one version is equal to a statement of another, and which statement of an old block is which
// statement of its new counterpart (SPEC §7.2.1, docs/algorithms/merge.md, "Same statement, unchanged
// statement"). The source diff already answers the second inside diff_block; here both are data, so
// the merge can ask them at every level of the tree.
//
// The signature of a statement is its canonical head text plus the block mark when it has a block.
// The mark is part of the signature because a statement that gains a block changed, even when the
// block is empty. The keyword is not part of it: same_statement compares the keywords first, and
// head_text leaves the keyword out by design (cad/diff/stmt_text.hpp). head_text is canonical, so
// equal ignores comments, layout and the spelling of numbers — `depth 8` and `depth 8.000` are equal.
//
// The matching runs the same two passes as diff_block — by key, then an old "op" still unmatched by
// the `was` record of a new "op" that names its key — with one difference: the `was` records are not
// dropped. A merge has to carry the record of a rename into the merged file, so a `was` line must be
// a statement that can be added, kept and matched like any other; here its key is "was".
//
// Cost: same_statement visits each statement of the two subtrees once and formats the head of each,
// stopping at the first pair that differs; match_blocks is quadratic in the size of the block
// (block_keys and the two passes); blocks are small.
// Recursion: same_statement recurses once per nested block. The parser allows at most 64 blocks open
// at once (kMaxOpenBlocks in cad/lang/parser.cpp), which bounds the depth.
// Thread safety: every function here is pure — the trees are only read and each result is a fresh
// value — so they are safe to call concurrently from any number of threads.
#pragma once

#include <cstddef>
#include <span>
#include <string>
#include <vector>

#include "cad/diff/stmt_key.hpp"
#include "cad/diff/stmt_text.hpp"
#include "cad/diff/tree_diff.hpp"
#include "cad/lang/parser.hpp"

namespace cad::diff {

// What a statement of a block is compared by: head_text(t, s), plus " {" when
// t.statements[s].has_block — an empty block gets the mark too.
// In: t a tree as produced by parse_file and s an index into t.statements (the caller guarantees it
// is in range). Out: that text. May throw std::bad_alloc; nothing else.
inline std::string signature(const cad::lang::SyntaxTree& t, cad::lang::StmtId s) {
  std::string out = head_text(t, s);
  if (t.statements[s].has_block) out += " {";
  return out;
}

// True when statement sa of tree a and statement sb of tree b are equal: the same keyword, the same
// signature, bodies of the same size, and same_statement for each pair of body statements in order.
// In: two trees and one index into the statements of each. Out: true or false; two statements with
// neither block nor head text are equal when their keywords match, and a block gained or dropped
// makes two statements unequal (the mark is in the signature). Comments, layout and the spelling of
// numbers do not count, because head_text is canonical. Recurses once per nested block.
// May throw std::bad_alloc; nothing else.
inline bool same_statement(const cad::lang::SyntaxTree& a, cad::lang::StmtId sa,
                           const cad::lang::SyntaxTree& b, cad::lang::StmtId sb) {
  const cad::lang::Statement& st_a = a.statements[sa];
  const cad::lang::Statement& st_b = b.statements[sb];
  if (st_a.keyword != st_b.keyword) return false;
  if (signature(a, sa) != signature(b, sb)) return false;
  if (st_a.body.size() != st_b.body.size()) return false;
  for (std::size_t i = 0; i < st_a.body.size(); ++i) {
    if (!same_statement(a, st_a.body[i], b, st_b.body[i])) return false;
  }
  return true;
}

// "No statement" in BlockMatch::pair.
inline constexpr std::size_t kNoMatch = static_cast<std::size_t>(-1);

// The matching of an old block A to a new block B, one entry per statement of A.
struct BlockMatch {
  std::vector<std::size_t> pair;  // the index in B of the same statement, or kNoMatch
  std::vector<bool> renamed;      // true when the pair came from a `was` record, not from the key
  std::vector<bool> kept;         // true when matched and not moved (on the kept run)
};

// Matches the statements of one block of tree a (old) with those of its counterpart in tree b (new).
// In: A the statements of one block of a and B those of its counterpart in b, each in tree order.
// Out: one entry per statement of A, every vector the size of A.
// KA = block_keys(a, A) and KB = block_keys(b, B). Pass 1, for i in order: the first j with !used[j]
// and KB[j] == KA[i]. Pass 2, for i in order with no pair and a.statements[A[i]].keyword == "op": the
// first unused j with detail::was_names(b, B[j], KA[i]); that pair is the one flagged in renamed.
// What is left has no pair. kept comes from detail::kept_in_order applied to the pairs in order of i,
// and is false wherever there is no pair. No two statements of A share a statement of B, and a `was`
// statement is matched by its key like any other statement.
// Cost: quadratic in the size of the block; blocks are small. May throw std::bad_alloc; nothing else.
inline BlockMatch match_blocks(const cad::lang::SyntaxTree& a, std::span<const cad::lang::StmtId> A,
                               const cad::lang::SyntaxTree& b, std::span<const cad::lang::StmtId> B) {
  BlockMatch out;
  out.pair.assign(A.size(), kNoMatch);
  out.renamed.assign(A.size(), false);
  out.kept.assign(A.size(), false);
  std::vector<bool> used(B.size(), false);
  const std::vector<std::string> KA = block_keys(a, A);
  const std::vector<std::string> KB = block_keys(b, B);
  for (std::size_t i = 0; i < A.size(); ++i) {
    for (std::size_t j = 0; j < B.size(); ++j) {
      if (!used[j] && KB[j] == KA[i]) {
        out.pair[i] = j;
        used[j] = true;
        break;
      }
    }
  }
  for (std::size_t i = 0; i < A.size(); ++i) {
    if (out.pair[i] != kNoMatch) continue;
    if (a.statements[A[i]].keyword != "op") continue;
    for (std::size_t j = 0; j < B.size(); ++j) {
      if (!used[j] && detail::was_names(b, B[j], KA[i])) {
        out.pair[i] = j;
        used[j] = true;
        out.renamed[i] = true;
        break;
      }
    }
  }
  std::vector<std::size_t> js;
  js.reserve(A.size());
  for (const std::size_t j : out.pair) {
    if (j != kNoMatch) js.push_back(j);
  }
  const std::vector<bool> kept = detail::kept_in_order(js);
  std::size_t p = 0;
  for (std::size_t i = 0; i < A.size(); ++i) {
    if (out.pair[i] == kNoMatch) continue;
    out.kept[i] = kept[p];
    ++p;
  }
  return out;
}

}  // namespace cad::diff
