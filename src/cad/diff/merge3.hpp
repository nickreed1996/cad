// merge3.hpp — the plan and the conflicts of a three-way merge of three syntax trees: which side
// every statement of the merged file comes from, in which order, and what a person has to settle
// (SPEC §7.2, docs/algorithms/merge.md). The text of the merged file is a later task; this one only
// decides.
//
// Why statements and not lines. A line merge compares text, so it reports the layout of the file
// rather than its meaning: moving an op reads as a block of deletions plus the same block of
// insertions, `depth 8` and `depth 8.000` differ, and a change inside an op arrives without the op it
// belongs to. Merging the trees statement by statement asks the questions the recipe cares about — is
// this the same statement, what happened to its head, where did each side put it — and compares
// canonical text, so it reads the same however the file is laid out and whatever its comments say.
//
// One statement (merge_pair). If theirs left it alone, ours' version wins; if ours left it alone,
// theirs' does; if both made the same change, that change is it. Otherwise the signature — the
// canonical head text with the block mark — says who changed the head: theirs alone when ours'
// signature is still the base one, and a conflict when both changed it to different things. A
// statement one side left alone is carried whole, exactly as the other side has it; one both sides
// changed has its head decided as above and its block merged statement by statement.
//
// One block (merge_block). match_blocks pairs each base statement with ours' and theirs' counterpart
// and says whether each side kept it where it was. A base statement only one side still has is kept
// when that side changed it and dropped when it left it alone; kept against an edit is a conflict. A
// base statement both sides still have goes through merge_pair. Ours' additions come next, matched
// with theirs' by key — the same statement on both sides becomes one statement, a different one is a
// conflict — and then theirs' own additions. Every surviving element goes to merge_order with who
// placed it (anchor, ours, theirs, both), and merge_order's order is the block's order.
//
// The three kinds of conflict:
//   parameter: both sides changed one statement's head differently — ours `param depth = 8.5`,
//     theirs `param depth = 12`.
//   structural: one side deleted a statement the other edited, or the two sides added a statement
//     with the same key and different heads — ours `op pocket "slot"`, theirs `op shell "slot"`. The
//     head of an op that changed both ways differently is structural too; every other head is a
//     parameter.
//   order: two ops in one gap that the merge cannot order — ours placed `op rib "a"` first, theirs
//     placed `op rib "b"` first.
//
// Why these rules: the three rules of merge_pair let a change on one side win over no change on the
// other at every level, so two edits that touch different statements — or different lines of one op —
// merge even when they are adjacent (§7.2.3). The signature rather than the head text decides who
// changed the head, so a statement that gained a block counts as changed. A deletion only wins
// against a statement the other side left untouched, because deleting what the other side edited
// would lose that edit silently (§7.2.2 structural). A `was` line is an ordinary statement here, so a
// recorded rename brings its record along and merges with an edit made on the other side. Two ops with
// the same name can still reach the merged block (ours adds "rib", theirs renames another op to "rib"):
// the build is what refuses duplicate names.
//
// The order of the conflicts: within one block, step 1 in base order — a statement's own conflict
// before those found inside it — then step 2 (the additions), then the order conflicts. A block's
// conflicts follow its enclosing statement's, and the root's come first.
//
// Determinism (D-004): the merge compares strings and moves integers, so the plan and the conflicts
// depend on the three trees alone and are bit-identical in every build and on any number of threads.
// Cost: same_statement may re-read a subtree at each level, so O(depth × size) for a file; files are
// small. Recursion: one level per nested block, and the parser allows at most 64 blocks open at once
// (kMaxOpenBlocks in cad/lang/parser.cpp). Thread safety: merge_trees is pure — the three trees are
// only read and the result is a fresh value — so it is safe to call concurrently from any number of
// threads.
#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include "cad/diff/block_match.hpp"
#include "cad/diff/merge_order.hpp"
#include "cad/diff/stmt_key.hpp"
#include "cad/diff/stmt_text.hpp"
#include "cad/lang/parser.hpp"

namespace cad::diff {

// The side a merged statement's head comes from.
enum class Side : std::uint8_t { ours, theirs };

// "No statement" in MergeNode::ours and MergeNode::theirs.
inline constexpr cad::lang::StmtId kNoStmt = 0xFFFFFFFFu;

// One statement of the merged file.
struct MergeNode {
  Side side = Side::ours;              // the side its head comes from
  bool whole = true;                   // true: the statement with its block, exactly as `side` has it
  cad::lang::StmtId ours = kNoStmt;    // the statement in ours' tree, kNoStmt when ours lacks it
  cad::lang::StmtId theirs = kNoStmt;  // the same for theirs
  std::vector<MergeNode> children;     // whole == false: the merged block, in order
};

// What the merge could not decide: a statement's head changed both ways, a statement was deleted
// against an edit or added twice differently, or two ops cannot be ordered.
enum class ConflictKind : std::uint8_t { parameter, structural, order };

// One conflict. where: the enclosing statements, as in the source diff's Change::where. base, ours,
// theirs: the statement's head text in each version, meaningful when the in_ flag is true.
struct Conflict {
  ConflictKind kind = ConflictKind::parameter;
  std::string where;
  std::string keyword;
  bool in_base = false;
  bool in_ours = false;
  bool in_theirs = false;
  std::string base;
  std::string ours;
  std::string theirs;
};

// The merged file's plan and everything a person has to settle.
struct Merge {
  MergeNode root;
  std::vector<Conflict> conflicts;
};

namespace detail {

// One block in its three versions. Appends its conflicts; returns the merged block's nodes in order.
inline std::vector<MergeNode> merge_block(
    const cad::lang::SyntaxTree& o, std::span<const cad::lang::StmtId> O,
    const cad::lang::SyntaxTree& a, std::span<const cad::lang::StmtId> A,
    const cad::lang::SyntaxTree& b, std::span<const cad::lang::StmtId> B, const std::string& W,
    std::vector<Conflict>& conflicts);

// One statement present in all three versions. Appends its conflicts; returns its node.
inline MergeNode merge_pair(const cad::lang::SyntaxTree& o, cad::lang::StmtId so,
                            const cad::lang::SyntaxTree& a, cad::lang::StmtId sa,
                            const cad::lang::SyntaxTree& b, cad::lang::StmtId sb,
                            const std::string& W, bool is_root, std::vector<Conflict>& conflicts) {
  // A change on one side wins over no change on the other.
  MergeNode n;
  n.side = Side::ours;
  n.whole = true;
  n.ours = sa;
  n.theirs = sb;
  if (same_statement(o, so, b, sb)) return n;
  if (same_statement(o, so, a, sa)) {
    n.side = Side::theirs;
    return n;
  }
  if (same_statement(a, sa, b, sb)) return n;
  // Both changed it. The signature, not the head text, decides who changed the head.
  const std::string go = signature(o, so);
  const std::string ga = signature(a, sa);
  const std::string gb = signature(b, sb);
  if (ga == go && !(gb == go)) {
    n.side = Side::theirs;
  } else if (!(ga == go) && !(gb == go) && !(ga == gb)) {
    Conflict c;
    c.kind = (a.statements[sa].keyword == "op") ? ConflictKind::structural
                                                : ConflictKind::parameter;
    c.where = W;
    c.keyword = a.statements[sa].keyword;
    c.in_base = true;
    c.in_ours = true;
    c.in_theirs = true;
    c.base = head_text(o, so);
    c.ours = head_text(a, sa);
    c.theirs = head_text(b, sb);
    conflicts.push_back(std::move(c));
  }
  // The block is merged statement by statement.
  n.whole = false;
  std::string w2;
  if (!is_root) {
    if (W.empty()) {
      w2 = stmt_label(a, sa);
    } else {
      w2 = W + " / " + stmt_label(a, sa);
    }
  }
  n.children = merge_block(o, o.statements[so].body, a, a.statements[sa].body, b,
                           b.statements[sb].body, w2, conflicts);
  return n;
}

// One block in its three versions. Appends its conflicts; returns the merged block's nodes in order.
inline std::vector<MergeNode> merge_block(
    const cad::lang::SyntaxTree& o, std::span<const cad::lang::StmtId> O,
    const cad::lang::SyntaxTree& a, std::span<const cad::lang::StmtId> A,
    const cad::lang::SyntaxTree& b, std::span<const cad::lang::StmtId> B, const std::string& W,
    std::vector<Conflict>& conflicts) {
  // An element is one statement of the merged block before ordering. Element i of `elems` starts out
  // as base statement i; statements one side added are pushed after them.
  struct Elem {
    bool alive = false;
    MergeNode node;
    Placer placer = Placer::anchor;
    bool is_op = false;
  };
  const BlockMatch ma = match_blocks(o, O, a, A);
  const BlockMatch mb = match_blocks(o, O, b, B);
  std::vector<Elem> elems(O.size());
  std::vector<std::size_t> ea(A.size(), kNoMatch);  // the element of ours' statement ja
  std::vector<std::size_t> eb(B.size(), kNoMatch);  // the element of theirs' statement jb
  std::vector<bool> from_base_a(A.size(), false);
  std::vector<bool> from_base_b(B.size(), false);
  std::vector<bool> dropped_b(B.size(), false);

  // Step 1: the statements of the base block, in base order.
  for (std::size_t i = 0; i < O.size(); ++i) {
    const std::size_t pa = ma.pair[i];
    const std::size_t pb = mb.pair[i];
    if (pa != kNoMatch) from_base_a[pa] = true;
    if (pb != kNoMatch) from_base_b[pb] = true;
    if (pa == kNoMatch && pb == kNoMatch) continue;  // deleted on both sides
    if (pb == kNoMatch) {
      // Ours kept a statement theirs deleted.
      if (same_statement(o, O[i], a, A[pa])) continue;
      Conflict c;
      c.kind = ConflictKind::structural;
      c.where = W;
      c.keyword = a.statements[A[pa]].keyword;
      c.in_base = true;
      c.in_ours = true;
      c.base = head_text(o, O[i]);
      c.ours = head_text(a, A[pa]);
      conflicts.push_back(std::move(c));
      Elem e;
      e.alive = true;
      e.node.side = Side::ours;
      e.node.whole = true;
      e.node.ours = A[pa];
      e.placer = Placer::ours;
      e.is_op = (a.statements[A[pa]].keyword == "op");
      elems[i] = std::move(e);
      ea[pa] = i;
      continue;
    }
    if (pa == kNoMatch) {
      // Theirs kept a statement ours deleted.
      if (same_statement(o, O[i], b, B[pb])) continue;
      Conflict c;
      c.kind = ConflictKind::structural;
      c.where = W;
      c.keyword = b.statements[B[pb]].keyword;
      c.in_base = true;
      c.in_theirs = true;
      c.base = head_text(o, O[i]);
      c.theirs = head_text(b, B[pb]);
      conflicts.push_back(std::move(c));
      Elem e;
      e.alive = true;
      e.node.side = Side::theirs;
      e.node.whole = true;
      e.node.theirs = B[pb];
      e.placer = Placer::theirs;
      e.is_op = (b.statements[B[pb]].keyword == "op");
      elems[i] = std::move(e);
      eb[pb] = i;
      continue;
    }
    // In all three versions.
    Elem e;
    e.alive = true;
    e.node = merge_pair(o, O[i], a, A[pa], b, B[pb], W, false, conflicts);
    if (ma.kept[i]) {
      e.placer = mb.kept[i] ? Placer::anchor : Placer::theirs;
    } else {
      e.placer = mb.kept[i] ? Placer::ours : Placer::both;
    }
    e.is_op = (a.statements[A[pa]].keyword == "op");
    elems[i] = std::move(e);
    ea[pa] = i;
    eb[pb] = i;
  }

  // Step 2: what ours added, matched with what theirs added by key.
  const std::vector<std::string> KA = block_keys(a, A);
  const std::vector<std::string> KB = block_keys(b, B);
  for (std::size_t ja = 0; ja < A.size(); ++ja) {
    if (from_base_a[ja]) continue;
    Elem e;
    e.alive = true;
    e.node.side = Side::ours;
    e.node.whole = true;
    e.node.ours = A[ja];
    e.placer = Placer::ours;
    e.is_op = (a.statements[A[ja]].keyword == "op");
    const std::size_t index = elems.size();
    std::size_t same_key = kNoMatch;
    for (std::size_t jb = 0; jb < B.size(); ++jb) {
      if (!from_base_b[jb] && KB[jb] == KA[ja]) {
        same_key = jb;
        break;
      }
    }
    if (same_key != kNoMatch) {
      if (same_statement(a, A[ja], b, B[same_key])) {
        e.node.theirs = B[same_key];
        e.placer = Placer::both;
        eb[same_key] = index;
      } else {
        Conflict c;
        c.kind = ConflictKind::structural;
        c.where = W;
        c.keyword = a.statements[A[ja]].keyword;
        c.in_ours = true;
        c.in_theirs = true;
        c.ours = head_text(a, A[ja]);
        c.theirs = head_text(b, B[same_key]);
        conflicts.push_back(std::move(c));
        dropped_b[same_key] = true;
      }
    }
    ea[ja] = index;
    elems.push_back(std::move(e));
  }

  // Step 3: what only theirs added.
  for (std::size_t jb = 0; jb < B.size(); ++jb) {
    if (from_base_b[jb] || dropped_b[jb]) continue;
    if (eb[jb] != kNoMatch) continue;
    Elem e;
    e.alive = true;
    e.node.side = Side::theirs;
    e.node.whole = true;
    e.node.theirs = B[jb];
    e.placer = Placer::theirs;
    e.is_op = (b.statements[B[jb]].keyword == "op");
    eb[jb] = elems.size();
    elems.push_back(std::move(e));
  }

  // Step 4: the order, from where each side placed its surviving statements.
  std::vector<OrderItem> ia;
  ia.reserve(A.size());
  for (std::size_t ja = 0; ja < A.size(); ++ja) {
    if (ea[ja] == kNoMatch) continue;
    ia.push_back(OrderItem{static_cast<std::uint32_t>(ea[ja]), elems[ea[ja]].placer,
                           elems[ea[ja]].is_op});
  }
  std::vector<OrderItem> ib;
  ib.reserve(B.size());
  for (std::size_t jb = 0; jb < B.size(); ++jb) {
    if (eb[jb] == kNoMatch) continue;
    ib.push_back(OrderItem{static_cast<std::uint32_t>(eb[jb]), elems[eb[jb]].placer,
                           elems[eb[jb]].is_op});
  }
  const MergedOrder order = merge_order(ia, ib);

  // Step 5: the order conflicts, named by the statement of each side.
  for (const OrderConflict& oc : order.conflicts) {
    const MergeNode& x = elems[oc.ours].node;
    const MergeNode& y = elems[oc.theirs].node;
    Conflict c;
    c.kind = ConflictKind::order;
    c.where = W;
    c.keyword = a.statements[x.ours].keyword;
    c.in_ours = true;
    c.in_theirs = true;
    c.ours = head_text(a, x.ours);
    c.theirs = head_text(b, y.theirs);
    conflicts.push_back(std::move(c));
  }

  // Step 6: the merged block in the merged order.
  std::vector<MergeNode> out;
  out.reserve(order.ids.size());
  for (const std::uint32_t id : order.ids) out.push_back(elems[id].node);
  return out;
}

}  // namespace detail

// The plan of the file that merges ours' and theirs' changes to base.
// In: o the common ancestor, a ours, b theirs, each as produced by parse_file.
// Out: root, the merged file's statements as a tree of MergeNode, and conflicts, in the order the
// merge met them. See the file header. May throw std::bad_alloc; nothing else.
inline Merge merge_trees(const cad::lang::SyntaxTree& o, const cad::lang::SyntaxTree& a,
                         const cad::lang::SyntaxTree& b) {
  Merge m;
  const std::string& ka = a.statements[a.root].keyword;
  const std::string& kb = b.statements[b.root].keyword;
  const std::string& ko = o.statements[o.root].keyword;
  if (!(ka == ko) || !(kb == ko)) {
    // Not the same file: nothing below can be merged.
    m.root.side = Side::ours;
    m.root.whole = true;
    m.root.ours = a.root;
    m.root.theirs = b.root;
    Conflict c;
    c.kind = ConflictKind::structural;
    c.where = "";
    c.keyword = ka;
    c.in_base = true;
    c.in_ours = true;
    c.in_theirs = true;
    c.base = head_text(o, o.root);
    c.ours = head_text(a, a.root);
    c.theirs = head_text(b, b.root);
    m.conflicts.push_back(std::move(c));
    return m;
  }
  m.root = detail::merge_pair(o, o.root, a, a.root, b, b.root, "", true, m.conflicts);
  return m;
}

}  // namespace cad::diff
