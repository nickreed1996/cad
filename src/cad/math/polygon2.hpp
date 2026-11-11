// polygon2.hpp — exact test that a closed 2D polygon is simple.
//
// What this is for. `make_prism` must reject a base profile that crosses itself, and sketch
// validation must reject a self-crossing profile; both ask the same question of a closed polygon, and
// `first_self_intersection` answers it. The polygon is the vertex list of a closed polyline: edge k
// runs from p[k] to p[(k + 1) % n], so the closing edge is implied by the list and never stored.
//
// What "simple" means here. No edge crosses or touches another edge, except that two adjacent edges
// share their common vertex. A straight run — three collinear points in a row — is simple: the two
// edges meet end to end at the middle point, which is their shared vertex, and nothing else about
// them is wrong.
//
// Adjacent and non-adjacent edges. Every closed polygon's adjacent edges share a vertex, so that
// meeting is what a polygon is; only folding back over each other — `Overlap`, one edge running along
// the part it just ran along — is a defect there. Two edges that are not adjacent may not meet at
// all: a crossing (`Proper`), a vertex lying on another edge or a repeated vertex (`Touch`), and a
// shared piece (`Overlap`) are all defects.
//
// Why edge n-1 and edge 0 are adjacent. Edge n-1 is the closing edge: it runs from p[n-1] to p[0],
// so it shares vertex 0 with edge 0 like any other neighbouring pair, and it is tested by the same
// adjacent rule.
//
// Why the answer is exact (docs/decisions/D-003 item 3). The only geometric question asked is
// `classify_segments` (cad/math/segment2.hpp), which decides from the signs of exact `orient2d`
// predicates and exact coordinate comparisons. There is no tolerance and no computed point, so no
// rounding can move the answer: a vertex one ulp off another edge's line is not a touch.
//
// Why the pair order is fixed. Callers report the pair they get, so the same input must always
// report the same pair. Edges are therefore scanned with i = 0 .. n-1, then j = i+1 .. n-1, and the
// scan returns at the first bad pair. `EdgePair` holds the indices in that order, i < j.
//
// Why n < 3 gives std::nullopt. With fewer than three points there is no closed polygon — the two
// edges a 2-point list would have are the same segment twice, and every pair of them would look like
// a fold-back. That is not a polygon with a defect but a caller's bad input, and callers reject it
// themselves; reporting it here would turn a shape error into a self-intersection report.
//
// Complexity: O(n²) `classify_segments` calls, worst case. A sweep line would be O(n log n) but needs
// considerably more code than a base polygon or a sketch profile warrants now. No allocation.
//
// Thread safety: reads its argument only, so it is safe to call concurrently on distinct polygons and
// on shared read-only ones.
//
// Precondition: every coordinate is finite and inside `orient2d`'s valid range (cad/math/predicates.hpp,
// cad/math/segment2.hpp); NaN or infinite coordinates give a meaningless answer.
#pragma once

#include <cstddef>
#include <optional>
#include <vector>

#include "cad/math/point2.hpp"
#include "cad/math/segment2.hpp"

namespace cad::math {

// Two edges of a polygon that keep it from being simple, by index with i < j. Edge k runs from p[k] to
// p[(k + 1) % n]. See `first_self_intersection`.
struct EdgePair {
  std::size_t i = 0;
  std::size_t j = 0;
};

// The first pair of edges that keeps polygon p from being simple.
// In: p, the vertices of a closed polygon in order, edge k from p[k] to p[(k + 1) % n]; n = p.size().
// Out: the first bad pair in the order i = 0 .. n-1, then j = i+1 .. n-1, or std::nullopt when p is
// simple. n < 3 gives std::nullopt. Adjacent pairs — including edge n-1 with edge 0 — are bad only
// when they `Overlap`; every other pair is bad unless it meets `None`. Exact: the answer comes only
// from `classify_segments`, so it takes no tolerance. Reads p only.
inline std::optional<EdgePair> first_self_intersection(const std::vector<Point2>& p) noexcept {
  const std::size_t n = p.size();
  if (n < 3) return std::nullopt;
  for (std::size_t i = 0; i < n; ++i) {
    for (std::size_t j = i + 1; j < n; ++j) {
      const SegmentIntersection s = classify_segments(p[i], p[(i + 1) % n], p[j], p[(j + 1) % n]);
      const bool adjacent = (j == i + 1) || (i == 0 && j == n - 1);
      const bool bad = adjacent ? (s == SegmentIntersection::Overlap) : (s != SegmentIntersection::None);
      if (bad) return EdgePair{i, j};
    }
  }
  return std::nullopt;
}

// True when the closed polygon p is simple: !first_self_intersection(p).has_value(). n < 3 gives true;
// callers reject too few points themselves. See `first_self_intersection` for the rule and the
// precondition.
inline bool is_simple(const std::vector<Point2>& p) noexcept { return !first_self_intersection(p).has_value(); }

}  // namespace cad::math
