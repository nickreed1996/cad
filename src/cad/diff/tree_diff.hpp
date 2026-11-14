// tree_diff.hpp — diff_trees: the changes from one version of a part file to another, statement by
// statement. This is the source level of the version diff (SPEC §7.1, design note
// docs/algorithms/diff.md, "The diff of two blocks"); the entity level above it comes later.
//
// Statements are matched by key (stmt_key of cad/diff/stmt_key.hpp) and compared by head text
// (head_text of cad/diff/stmt_text.hpp). A statement is matched by what it is — its keyword and op
// or param name — never by where it sits, and the text compared is canonical, so layout, comments
// and spellings never show: the same file laid out differently gives no changes, and `depth 8.0` and
// `depth 8` are one statement unchanged.
//
// The order of the ops is the recipe (SPEC §2.7), so an op that moves is a change and is reported as
// moved. Which statements count as staying in place is the longest increasing run of matched
// positions (detail::kept_in_order): the fewest moves that explain the new order. The tie rules in
// that function — the largest k for prev, the largest index for the run's end — make it one answer
// rather than one of several equally long runs, so the same two trees give the same changes in every
// build (D-004).
//
// Output order: first the removals, in old order, then the new file read top to bottom — for each
// statement of the new version its own added or moved change and then, right after it, the changes
// found inside its block. That is the order a reader reads the new version in, with everything that
// only existed in the old version out of the way at the front.
//
// Not reported: the block of an added statement (a change per line of a statement that did not exist
// would say nothing new) and the block of a removed statement, each a single change; and renames — a
// keyword or an op name that changes is one removal and one addition until SPEC §3.5 adds them.
//
// Cost: O(n^2) per block, n the statements in it — block_keys compares each key with those before
// it, and matching and kept_in_order each scan the block again; blocks are small.
// Thread safety: diff_trees only reads the two trees and writes state local to the call, so it may
// run concurrently on any number of threads; the trees may be shared, the results may not.
#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include "cad/diff/stmt_key.hpp"
#include "cad/diff/stmt_text.hpp"
#include "cad/lang/parser.hpp"

namespace cad::diff {

// What happened to one statement between the two versions.
enum class ChangeKind : std::uint8_t { removed, added, moved, changed };

// One change, as reported by diff_trees.
struct Change {
  ChangeKind kind = ChangeKind::changed;
  // The labels (stmt_label, read from the new tree) of the statements enclosing this one, below the
  // root, joined by " / "; "" for a statement of the root's block. The root is never part of it.
  std::string where;
  // The statement's keyword.
  std::string keyword;
  // head_text of the statement in the old tree / in the new tree. removed: old_head only; added:
  // new_head only; moved and changed: both.
  std::string old_head;
  std::string new_head;
  // The keys of the statements from the root down to this one, the root's stmt_key first, so the
  // last entry is the statement's own key.
  std::vector<std::string> path;
};

namespace detail {

// Which of the matched pairs stay in place. j[p] is the new position of pair p (pairs in old order;
// the j are all different). n = j.size(); for i = 0 .. n-1: len[i] = 1 + the largest len[k] over
// k < i with j[k] < j[i] (1 if there is none); prev[i] = the largest k < i with j[k] < j[i] and
// len[k] == len[i] - 1 (none if len[i] == 1). end = the largest i whose len[i] is the greatest.
// kept[i] is true for end, prev[end], prev[prev[end]], ... and false for the rest.
inline std::vector<bool> kept_in_order(std::span<const std::size_t> j) {
  const std::size_t n = j.size();
  std::vector<std::size_t> len(n, 0);
  std::vector<std::size_t> prev(n, 0);
  std::vector<bool> kept(n, false);
  std::size_t greatest = 0;
  std::size_t end = 0;
  for (std::size_t i = 0; i < n; ++i) {
    std::size_t best_len = 0;
    std::size_t best_k = 0;
    for (std::size_t k = 0; k < i; ++k) {
      if (j[k] < j[i] && len[k] >= best_len) {
        best_len = len[k];
        best_k = k;
      }
    }
    len[i] = best_len + 1;
    prev[i] = best_k;
    if (len[i] >= greatest) {
      greatest = len[i];
      end = i;
    }
  }
  if (n != 0) {
    std::size_t i = end;
    for (;;) {
      kept[i] = true;
      if (len[i] == 1) break;
      i = prev[i];
    }
  }
  return kept;
}

// Compares two blocks: A the statements of one old statement's block, B those of its counterpart, in
// order. In: a and b the two trees, A and B spans into their statements, P the keys down to the
// pair that owns these blocks, W the where their statements get. Appends to out: first every old
// statement with no key in B as removed, then B in order — an unmatched B as added, a matched one as
// moved when kept_in_order did not keep its pair — each matched pair recursing into diff_pair right
// after its own change. May throw std::bad_alloc.
inline void diff_block(const cad::lang::SyntaxTree& a, std::span<const cad::lang::StmtId> A,
                       const cad::lang::SyntaxTree& b, std::span<const cad::lang::StmtId> B,
                       const std::vector<std::string>& P, const std::string& W,
                       std::vector<Change>& out);

// Compares one matched pair: sa of tree a with sb of tree b, both at path P and where W. Appends a
// changed change when the two head texts differ, then compares their blocks, whose statements get
// where W plus sb's label (the root's own block gets ""). is_root is true only for the root pair,
// whose block's statements keep where "". May throw std::bad_alloc.
inline void diff_pair(const cad::lang::SyntaxTree& a, cad::lang::StmtId sa,
                      const cad::lang::SyntaxTree& b, cad::lang::StmtId sb,
                      const std::vector<std::string>& P, const std::string& W, bool is_root,
                      std::vector<Change>& out) {
  const std::string old_head = head_text(a, sa);
  const std::string new_head = head_text(b, sb);
  if (!(old_head == new_head)) {
    Change c;
    c.kind = ChangeKind::changed;
    c.where = W;
    c.keyword = b.statements[sb].keyword;
    c.old_head = old_head;
    c.new_head = new_head;
    c.path = P;
    out.push_back(std::move(c));
  }
  std::string w2;
  if (!is_root) {
    w2 = W.empty() ? stmt_label(b, sb) : W + " / " + stmt_label(b, sb);
  }
  diff_block(a, a.statements[sa].body, b, b.statements[sb].body, P, w2, out);
}

inline void diff_block(const cad::lang::SyntaxTree& a, std::span<const cad::lang::StmtId> A,
                       const cad::lang::SyntaxTree& b, std::span<const cad::lang::StmtId> B,
                       const std::vector<std::string>& P, const std::string& W,
                       std::vector<Change>& out) {
  const std::vector<std::string> KA = block_keys(a, A);
  const std::vector<std::string> KB = block_keys(b, B);
  // Matched new index of each old statement, or -1.
  std::vector<std::size_t> pair_j(A.size(), static_cast<std::size_t>(-1));
  std::vector<bool> used(B.size(), false);
  for (std::size_t i = 0; i < A.size(); ++i) {
    for (std::size_t j = 0; j < B.size(); ++j) {
      if (!used[j] && KB[j] == KA[i]) {
        pair_j[i] = j;
        used[j] = true;
        break;
      }
    }
    if (pair_j[i] == static_cast<std::size_t>(-1)) {
      Change c;
      c.kind = ChangeKind::removed;
      c.where = W;
      c.keyword = a.statements[A[i]].keyword;
      c.old_head = head_text(a, A[i]);
      c.path = P;
      c.path.push_back(KA[i]);
      out.push_back(std::move(c));
    }
  }
  std::vector<std::size_t> js;
  js.reserve(A.size());
  for (std::size_t i = 0; i < A.size(); ++i) {
    if (pair_j[i] != static_cast<std::size_t>(-1)) js.push_back(pair_j[i]);
  }
  const std::vector<bool> kept = kept_in_order(js);
  std::vector<bool> moved(A.size(), false);
  for (std::size_t i = 0, p = 0; i < A.size(); ++i) {
    if (pair_j[i] == static_cast<std::size_t>(-1)) continue;
    moved[i] = !kept[p];
    ++p;
  }
  // Old index of each new statement, or -1.
  std::vector<std::size_t> old_of_new(B.size(), static_cast<std::size_t>(-1));
  for (std::size_t i = 0; i < A.size(); ++i) {
    if (pair_j[i] != static_cast<std::size_t>(-1)) old_of_new[pair_j[i]] = i;
  }
  for (std::size_t j = 0; j < B.size(); ++j) {
    std::vector<std::string> path = P;
    path.push_back(KB[j]);
    if (old_of_new[j] == static_cast<std::size_t>(-1)) {
      Change c;
      c.kind = ChangeKind::added;
      c.where = W;
      c.keyword = b.statements[B[j]].keyword;
      c.new_head = head_text(b, B[j]);
      c.path = std::move(path);
      out.push_back(std::move(c));
      continue;
    }
    const std::size_t i = old_of_new[j];
    if (moved[i]) {
      Change c;
      c.kind = ChangeKind::moved;
      c.where = W;
      c.keyword = b.statements[B[j]].keyword;
      c.old_head = head_text(a, A[i]);
      c.new_head = head_text(b, B[j]);
      c.path = path;
      out.push_back(std::move(c));
    }
    diff_pair(a, A[i], b, B[j], path, W, false, out);
  }
}

}  // namespace detail

// The changes from a to b: a the old tree, b the new one, both as produced by parse_file. When the
// two roots' stmt_key differ the file itself changed — nothing else is compared — and the result is
// the old root as removed and the new root as added, each with where "" and a one-entry path;
// otherwise the root pair is compared with path {that key} and where "". The changes come out in the
// order described at the top of this file. Two identical trees give an empty result. May throw
// std::bad_alloc; nothing else.
inline std::vector<Change> diff_trees(const cad::lang::SyntaxTree& a,
                                      const cad::lang::SyntaxTree& b) {
  std::vector<Change> out;
  const std::string ka = stmt_key(a, a.root);
  const std::string kb = stmt_key(b, b.root);
  if (!(ka == kb)) {
    Change r;
    r.kind = ChangeKind::removed;
    r.keyword = a.statements[a.root].keyword;
    r.old_head = head_text(a, a.root);
    r.path.push_back(ka);
    out.push_back(std::move(r));
    Change add;
    add.kind = ChangeKind::added;
    add.keyword = b.statements[b.root].keyword;
    add.new_head = head_text(b, b.root);
    add.path.push_back(kb);
    out.push_back(std::move(add));
    return out;
  }
  std::vector<std::string> path;
  path.push_back(ka);
  detail::diff_pair(a, a.root, b, b.root, path, std::string(), true, out);
  return out;
}

}  // namespace cad::diff
