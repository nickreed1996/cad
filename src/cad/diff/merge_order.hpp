// merge_order.hpp — the order of the statements of one block after a three-way merge, from where
// each side placed them (SPEC §7.2, docs/algorithms/merge.md, "The order of the merged block").
//
// It works on ids only, never on a syntax tree: the merge of three trees hands it one block at a
// time, so a block's order never depends on how the blocks were found or on what is inside them.
// The caller's ids identify the statements; the same statement has the same id on both sides.
//
// Anchors and gaps. A statement whose id and place are in all three versions is an anchor: neither
// side moved it, so it stays. The anchors split the block into gaps — gap g is everything before
// anchor g, the last gap everything after the last anchor — and each side's statements fall into the
// gap they were placed in. A gap can then be merged on its own, which is what makes the whole
// algorithm one pass over two lists.
//
// Who places a statement: Placer says it. anchor is in all three versions and moved by neither side;
// ours or theirs is that side's own addition or move (including a statement only that side still
// has); both is a statement both sides added (the same statement) or both moved.
//
// Why this order. An anchor sits in the same place on both sides, so two changes that fall in
// different gaps never conflict even when they are on adjacent lines (§7.2.3): each gap is decided
// without looking at the others. Inside one gap the merge does not invent an order between two ops,
// because the order of the ops *is* the recipe (SPEC §2.2) — so the two sides' first ops are
// reported as a conflict for a person to settle, and the result still has to be a sequence: ours'
// ops come first, which makes the output deterministic rather than chosen. Statements that are not
// ops (the lines inside an op, parameters) are ordered the same way but never conflict, since their
// order is not the recipe.
//
// Determinism (D-004): the algorithm compares and moves integers only and never rounds anything, so
// the result depends on the two input sequences alone — same inputs, bit-identical output in every
// build and on any number of threads.
//
// Cost: merging a gap searches that gap's two lists, so the order part is quadratic in the longest
// gap; a statement both sides placed in two different gaps scans theirs' lists once more to find
// where it is dropped. Blocks are the statements of one op or of the root body, so they are small.
// Thread safety: merge_order is pure — it reads its two spans and writes only the state it allocates
// for the result, so it may run concurrently on any number of threads.
#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace cad::diff {

// Who decides where a statement of the merged block goes. anchor: in all three versions and moved by
// neither side; ours / theirs: that side added it or moved it (or only that side still has it);
// both: both sides added it (the same statement) or both moved it.
enum class Placer : std::uint8_t { anchor, ours, theirs, both };

// One statement of one side's block: its id (the caller's; the same statement has the same id on
// both sides), who places it, and whether it is an `op` (the order of ops is the recipe, so only ops
// conflict over their order).
struct OrderItem {
  std::uint32_t id = 0;
  Placer placer = Placer::anchor;
  bool is_op = false;
};

// Two statements the two sides put where the merge cannot order them: ours and theirs are the first
// op each side placed in one gap; or ours == theirs, one statement both sides placed in two
// different gaps.
struct OrderConflict {
  std::uint32_t ours = 0;
  std::uint32_t theirs = 0;
};

// ids: the merged block, in order — every statement once, an anchor between the two gaps around it.
// conflicts: what the merge could not order; empty when the two sides' choices never met.
struct MergedOrder {
  std::vector<std::uint32_t> ids;
  std::vector<OrderConflict> conflicts;
};

namespace detail {

// True when some item of `gap` has id `id`. A linear scan; see the file header for the cost.
inline bool gap_holds_id(const std::vector<OrderItem>& gap, std::uint32_t id) {
  for (const OrderItem& x : gap) {
    if (x.id == id) return true;
  }
  return false;
}

}  // namespace detail

// The order of the statements of one block after a three-way merge. See the file header.
// `ours`: the surviving statements of ours' block, in ours' order; `theirs`: those of theirs' block,
// in theirs' order — each with the id the caller gave it and who places it.
// Preconditions (the caller's): ids are unique within a side; the anchors are the same ids in the
// same order on both sides; an item placed by both is on both sides; one placed by ours is in ours
// (it may also be in theirs, where it is skipped), and the other way round.
// Returns the merged ids and the conflicts, every step-2 conflict (a statement both sides placed in
// two different gaps) before the step-3 ones (the two sides' first ops of one gap). Two empty spans
// give an empty result. Thread safety: pure; see the file header.
inline MergedOrder merge_order(std::span<const OrderItem> ours, std::span<const OrderItem> theirs) {
  MergedOrder out;

  // Step 1: the gaps of each side, and the anchors in ours' order.
  std::vector<std::uint32_t> anchors;
  std::vector<std::vector<OrderItem>> la;
  la.emplace_back();
  for (const OrderItem& x : ours) {
    if (x.placer == Placer::anchor) {
      anchors.push_back(x.id);
      la.emplace_back();
      continue;
    }
    if (x.placer == Placer::theirs) continue;
    la.back().push_back(x);
  }
  std::vector<std::vector<OrderItem>> lb;
  lb.emplace_back();
  for (const OrderItem& x : theirs) {
    if (x.placer == Placer::anchor) {
      lb.emplace_back();
      continue;
    }
    if (x.placer == Placer::ours) continue;
    lb.back().push_back(x);
  }
  lb.resize(la.size());

  // Step 2: a statement placed by both that ours and theirs put in different gaps.
  for (std::size_t g = 0; g < la.size(); ++g) {
    const std::vector<OrderItem>& ga = la[g];
    for (const OrderItem& x : ga) {
      if (x.placer != Placer::both) continue;
      if (detail::gap_holds_id(lb[g], x.id)) continue;
      out.conflicts.push_back(OrderConflict{x.id, x.id});
      bool erased = false;
      for (std::vector<OrderItem>& l : lb) {
        for (std::size_t i = 0; i < l.size(); ++i) {
          if (l[i].id != x.id) continue;
          l.erase(l.begin() + static_cast<std::ptrdiff_t>(i));
          erased = true;
          break;
        }
        if (erased) break;
      }
    }
  }

  // Step 3: one gap at a time, ours' statements first.
  for (std::size_t g = 0; g < la.size(); ++g) {
    const std::vector<OrderItem>& ga = la[g];
    const std::vector<OrderItem>& gb = lb[g];
    bool own_a = false;
    bool own_b = false;
    std::uint32_t first_a = 0;
    std::uint32_t first_b = 0;
    bool has_a = false;
    bool has_b = false;
    for (const OrderItem& x : ga) {
      if (x.placer != Placer::ours) continue;
      own_a = true;
      if (x.is_op && !has_a) {
        first_a = x.id;
        has_a = true;
      }
    }
    for (const OrderItem& x : gb) {
      if (x.placer != Placer::theirs) continue;
      own_b = true;
      if (x.is_op && !has_b) {
        first_b = x.id;
        has_b = true;
      }
    }
    if (has_a && has_b) out.conflicts.push_back(OrderConflict{first_a, first_b});
    if (own_a || !own_b) {
      for (const OrderItem& x : ga) out.ids.push_back(x.id);
      for (const OrderItem& x : gb) {
        if (!detail::gap_holds_id(ga, x.id)) out.ids.push_back(x.id);
      }
    } else {
      for (const OrderItem& x : ga) {
        if (!detail::gap_holds_id(gb, x.id)) out.ids.push_back(x.id);
      }
      for (const OrderItem& x : gb) out.ids.push_back(x.id);
    }
    if (g < anchors.size()) out.ids.push_back(anchors[g]);
  }

  return out;
}

}  // namespace cad::diff
