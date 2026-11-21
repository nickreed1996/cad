// merge_order_test.cpp — acceptance tests for T-195: merge_order (cad/diff/merge_order.hpp;
// docs/algorithms/merge.md, "The order of the merged block").
//
// - one side changed: that side's order comes back, whatever it added or moved;
// - both sides add in different gaps, in the same gap (ours first), ops in the same gap (an order
//   conflict naming the first op of each side, non-ops between them ignored);
// - a statement placed by both: once in the same gap (ours' order with ours' own statements, theirs'
//   order when only theirs has its own), a conflict {id, id} in different gaps, kept at ours' place;
// - statements a side does not place are skipped on that side; no anchors; nothing at all;
// - conflicts come out both-placed first, then by gap.
#include "cad/diff/merge_order.hpp"
#include "cad_test.hpp"

#include <cstdint>
#include <vector>

namespace d = cad::diff;

namespace {

d::OrderItem an(std::uint32_t id, bool op = true) { return {id, d::Placer::anchor, op}; }
d::OrderItem ou(std::uint32_t id, bool op = true) { return {id, d::Placer::ours, op}; }
d::OrderItem th(std::uint32_t id, bool op = true) { return {id, d::Placer::theirs, op}; }
d::OrderItem bo(std::uint32_t id, bool op = true) { return {id, d::Placer::both, op}; }

using Items = std::vector<d::OrderItem>;
using Ids = std::vector<std::uint32_t>;

bool same(const std::vector<d::OrderConflict>& c, const std::vector<d::OrderConflict>& want) {
  if (c.size() != want.size()) return false;
  for (std::size_t i = 0; i < c.size(); ++i) {
    if (c[i].ours != want[i].ours || c[i].theirs != want[i].theirs) return false;
  }
  return true;
}

}  // namespace

CAD_TEST(nothing_and_anchors_only) {
  const d::MergedOrder e = d::merge_order(Items{}, Items{});
  CAD_CHECK(e.ids.empty() && e.conflicts.empty());
  const Items a = {an(1), an(2), an(3)};
  const d::MergedOrder m = d::merge_order(a, a);
  CAD_CHECK(m.ids == Ids({1, 2, 3}) && m.conflicts.empty());
}

CAD_TEST(one_side_changed) {
  // Ours adds 10 at the front, 11 in the middle, 12 and 13 at the end; theirs is the base.
  const Items ours = {ou(10), an(1), ou(11), an(2), ou(12), ou(13)};
  const Items base = {an(1), an(2)};
  d::MergedOrder m = d::merge_order(ours, base);
  CAD_CHECK(m.ids == Ids({10, 1, 11, 2, 12, 13}) && m.conflicts.empty());
  // The same change made by theirs.
  const Items theirs = {th(10), an(1), th(11), an(2), th(12), th(13)};
  m = d::merge_order(base, theirs);
  CAD_CHECK(m.ids == Ids({10, 1, 11, 2, 12, 13}) && m.conflicts.empty());
  // Ours moved 2 to the front: 2 is placed by ours, and theirs still has it at its old place.
  m = d::merge_order(Items{ou(2), an(1), an(3)}, Items{an(1), ou(2), an(3)});
  CAD_CHECK(m.ids == Ids({2, 1, 3}) && m.conflicts.empty());
  // Theirs moved 1 to the end.
  m = d::merge_order(Items{th(1), an(2), an(3)}, Items{an(2), an(3), th(1)});
  CAD_CHECK(m.ids == Ids({2, 3, 1}) && m.conflicts.empty());
}

CAD_TEST(both_add_in_different_gaps) {
  const Items ours = {an(1), ou(10), an(2), an(3)};
  const Items theirs = {th(20), an(1), an(2), th(21), an(3), th(22)};
  const d::MergedOrder m = d::merge_order(ours, theirs);
  CAD_CHECK(m.ids == Ids({20, 1, 10, 2, 21, 3, 22}));
  CAD_CHECK(m.conflicts.empty());  // ops on adjacent lines, but never at the same point
}

CAD_TEST(both_add_in_the_same_gap) {
  // Not ops on one side: ours first, then theirs, no conflict.
  d::MergedOrder m = d::merge_order(Items{an(1), ou(10, false), ou(11, false), an(2)},
                                    Items{an(1), th(20), th(21), an(2)});
  CAD_CHECK(m.ids == Ids({1, 10, 11, 20, 21, 2}) && m.conflicts.empty());
  m = d::merge_order(Items{an(1), ou(10), an(2)}, Items{an(1), th(20, false), an(2)});
  CAD_CHECK(m.ids == Ids({1, 10, 20, 2}) && m.conflicts.empty());
  // An op on each side: a conflict naming the first op of each, in the merged order all the same.
  m = d::merge_order(Items{an(1), ou(10, false), ou(11), ou(12), an(2)},
                     Items{an(1), th(20, false), th(21, false), th(22), th(23), an(2)});
  CAD_CHECK(m.ids == Ids({1, 10, 11, 12, 20, 21, 22, 23, 2}));
  CAD_CHECK(same(m.conflicts, {{11, 22}}));
  // In the last gap and in the first; two gaps give two conflicts in gap order.
  m = d::merge_order(Items{ou(10), an(1), ou(11)}, Items{th(20), an(1), th(21)});
  CAD_CHECK(m.ids == Ids({10, 20, 1, 11, 21}));
  CAD_CHECK(same(m.conflicts, {{10, 20}, {11, 21}}));
  // No anchors at all: one gap.
  m = d::merge_order(Items{ou(10)}, Items{th(20)});
  CAD_CHECK(m.ids == Ids({10, 20}) && same(m.conflicts, {{10, 20}}));
}

CAD_TEST(placed_by_both_in_the_same_gap) {
  // Both added the same statement 30 at the same point: once.
  d::MergedOrder m = d::merge_order(Items{an(1), bo(30), an(2)}, Items{an(1), bo(30), an(2)});
  CAD_CHECK(m.ids == Ids({1, 30, 2}) && m.conflicts.empty());
  // Theirs also added 20 and 21 around it: theirs' order is the gap, and 30 is no conflict with 20.
  m = d::merge_order(Items{an(1), bo(30), an(2)}, Items{an(1), th(20), bo(30), th(21), an(2)});
  CAD_CHECK(m.ids == Ids({1, 20, 30, 21, 2}) && m.conflicts.empty());
  // Ours also added 10 after it: ours' order is the gap.
  m = d::merge_order(Items{an(1), bo(30), ou(10), an(2)}, Items{an(1), bo(30), an(2)});
  CAD_CHECK(m.ids == Ids({1, 30, 10, 2}) && m.conflicts.empty());
  // Both added their own next to it: ours' list, then what theirs has besides; 10 and 20 conflict.
  m = d::merge_order(Items{an(1), bo(30), ou(10), an(2)}, Items{an(1), th(20), bo(30), an(2)});
  CAD_CHECK(m.ids == Ids({1, 30, 10, 20, 2}) && same(m.conflicts, {{10, 20}}));
  // Two placed by both in two orders, nothing else: ours' order.
  m = d::merge_order(Items{bo(30), bo(31), an(1)}, Items{bo(31), bo(30), an(1)});
  CAD_CHECK(m.ids == Ids({30, 31, 1}) && m.conflicts.empty());
}

CAD_TEST(placed_by_both_in_different_gaps) {
  // Both moved 5: ours to the front, theirs to the end. It stays where ours has it.
  d::MergedOrder m = d::merge_order(Items{bo(5), an(1), an(2)}, Items{an(1), an(2), bo(5)});
  CAD_CHECK(m.ids == Ids({5, 1, 2}) && same(m.conflicts, {{5, 5}}));
  // Not an op: a conflict all the same (the two sides disagree about one statement).
  m = d::merge_order(Items{an(1), bo(5, false), an(2)}, Items{bo(5, false), an(1), an(2)});
  CAD_CHECK(m.ids == Ids({1, 5, 2}) && same(m.conflicts, {{5, 5}}));
  // Theirs has its own statements in the gap ours put 5 in, and in the one it put 5 in itself.
  m = d::merge_order(Items{an(1), bo(5), an(2)}, Items{an(1), th(20, false), an(2), th(21), bo(5)});
  CAD_CHECK(m.ids == Ids({1, 5, 20, 2, 21}) && same(m.conflicts, {{5, 5}}));
  // The both-placed conflict comes before the gap conflicts, whatever the gaps.
  m = d::merge_order(Items{ou(10), an(1), bo(5), an(2)}, Items{th(20), bo(5), an(1), an(2)});
  CAD_CHECK(m.ids == Ids({10, 20, 1, 5, 2}) && same(m.conflicts, {{5, 5}, {10, 20}}));
  // Two of them, in ours' order.
  m = d::merge_order(Items{bo(6), an(1), bo(5)}, Items{bo(5), an(1), bo(6)});
  CAD_CHECK(m.ids == Ids({6, 1, 5}) && same(m.conflicts, {{6, 6}, {5, 5}}));
}

CAD_TEST(mixed) {
  // Base 1 2 3 4. Ours: moved 4 to the front, added 10 after 2. Theirs: added 20 after 2 (not an
  // op), moved 1 to the end, added 21 at the end.
  const Items ours = {ou(4), th(1), an(2), ou(10), an(3)};
  const Items theirs = {an(2), th(20, false), an(3), ou(4), th(1), th(21)};
  const d::MergedOrder m = d::merge_order(ours, theirs);
  CAD_CHECK(m.ids == Ids({4, 2, 10, 20, 3, 1, 21}));
  CAD_CHECK(m.conflicts.empty());
}
