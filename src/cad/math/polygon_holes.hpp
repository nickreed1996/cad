// polygon_holes.hpp — exact check that a set of hole polygons is a valid layout inside an outer
// polygon.
//
// What this is for. A plate is an outer profile with through holes; `make_plate` may only build one
// when its holes are laid out properly, and `check_holes` answers that question. Later the sketch
// regions with holes ask the same question of a face's outer loop and its inner loops.
//
// What a valid layout is. Every hole strictly inside the outer polygon, the boundaries pairwise
// disjoint — hole against outer and hole against hole — and no hole inside another hole.
//
// Why touching is refused. A hole that touches the outer boundary, or another hole, makes a face whose
// boundary is not a set of disjoint loops: the loops meet at the shared point, and the B-rep would be
// non-manifold there. So `Touch` and `Overlap` from `classify_segments` are refused like a crossing.
//
// Why testing one vertex per polygon is enough. Once two boundaries have no common point, a simple
// polygon's boundary is a connected curve that does not cross the other's, so all of its vertices are
// on the same side of it and its first vertex decides. That is also why the boundary check comes
// before the containment check: without it, a hole with one vertex inside and another outside the outer
// polygon would pass a vertex test.
//
// Why the order of checks and of pairs is fixed (D-004). Callers report the error and indices they get,
// so the same input must always report the same answer: every hole against the outer polygon in index
// order first, then the pairs in the order g = 0.., h = g+1.., and within a pair meeting before nesting
// and `holes[h]` inside `holes[g]` before the other way round, stopping at the first failure.
//
// Orientation is not checked. A hole may be listed clockwise or anticlockwise, as may the outer polygon;
// callers orient the loops themselves. `point_in_polygon` and `classify_segments` both answer the same
// way whichever orientation the input has.
//
// Why the answer is exact (docs/decisions/D-003 item 3). The only geometric decisions are
// `classify_segments` (cad/math/segment2.hpp) and `point_in_polygon` (cad/math/point_in_polygon.hpp),
// both built from the signs of exact `orient2d` predicates and exact coordinate comparisons. There is
// no tolerance and no computed point, so no rounding can move the answer: a hole vertex one ulp inside
// the outer boundary is inside, one ulp outside is not.
//
// Preconditions (not checked; callers check them): `outer` and every hole are simple polygons
// (`is_simple`, cad/math/polygon2.hpp) with at least 3 points, and every coordinate is finite and
// inside `orient2d`'s valid range (cad/math/predicates.hpp). NaN or infinite coordinates give a
// meaningless answer.
//
// Complexity: O(H * n_outer * n_hole + H^2 * n_hole^2) `classify_segments` calls in the worst case,
// plus O(H * n_outer + H^2 * n_hole) `point_in_polygon` calls. Quadratic, which is enough for a plate's
// handful of holes; a sweep line is later work. No allocation.
//
// Thread safety: reads its arguments only, so it is safe to call concurrently on distinct inputs and on
// shared read-only ones.
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "cad/math/point2.hpp"
#include "cad/math/point_in_polygon.hpp"
#include "cad/math/segment2.hpp"

namespace cad::math {

// Why `check_holes` refused a layout. `none` when it is valid.
enum class HolesError : std::uint8_t {
  none,
  hole_meets_outer, // an edge of hole `hole` and an edge of the outer polygon have a common point
  hole_outside,     // hole `hole` is not inside the outer polygon
  holes_meet,       // an edge of hole `hole` and an edge of hole `other` have a common point
  hole_in_hole,     // hole `hole` is inside hole `other`
};

// The result of `check_holes`. On `none`, `hole` and `other` are 0. For `hole_meets_outer` and
// `hole_outside`, `other` is 0. For `holes_meet`, `hole` < `other`. For `hole_in_hole`, `hole` is the
// inner hole and `other` the outer one.
struct HolesCheck {
  HolesError error = HolesError::none;
  std::size_t hole = 0;
  std::size_t other = 0;
};

namespace detail {

// True when the closed polygons `a` and `b` have a point in common on their boundaries: some edge i of
// `a` and edge j of `b` with `classify_segments` != None. Edge k of a polygon q runs from q[k] to
// q[(k + 1) % q.size()], the closing edge included; all n_a * n_b pairs are checked, stopping at the
// first that meets. An empty `a` or `b` meets nothing. Exact: only `classify_segments` decides.
// Complexity: O(n_a * n_b) `classify_segments` calls, worst case. No allocation.
inline bool boundaries_meet(const std::vector<Point2>& a, const std::vector<Point2>& b) noexcept {
  const std::size_t n_a = a.size();
  const std::size_t n_b = b.size();
  for (std::size_t i = 0; i < n_a; ++i) {
    const Point2 a0 = a[i];
    const Point2 a1 = a[(i + 1) % n_a];
    for (std::size_t j = 0; j < n_b; ++j) {
      if (classify_segments(a0, a1, b[j], b[(j + 1) % n_b]) != SegmentIntersection::None) {
        return true;
      }
    }
  }
  return false;
}

}  // namespace detail

// Whether `holes` is a valid layout of holes in `outer`: the first failing check of exactly these, in
// this order, decides.
//   for h = 0 .. H-1 (H = holes.size()):
//     if detail::boundaries_meet(holes[h], outer):                    {hole_meets_outer, h, 0}
//     if point_in_polygon(outer, holes[h][0]) != Containment::inside: {hole_outside, h, 0}
//   for g = 0 .. H-1, for h = g+1 .. H-1:
//     if detail::boundaries_meet(holes[g], holes[h]):                 {holes_meet, g, h}
//     if point_in_polygon(holes[g], holes[h][0]) == inside:           {hole_in_hole, h, g}
//     if point_in_polygon(holes[h], holes[g][0]) == inside:           {hole_in_hole, g, h}
//   return {none, 0, 0}.
// In: `outer` and every hole simple polygons with at least 3 points, either orientation, with finite
// coordinates inside `orient2d`'s range. H = 0 gives none.
// Out: the first failure in the order above, or {none, 0, 0} when the layout is valid. One vertex per
// polygon is enough for the containment tests once the boundaries of that pair have no common point.
// Exact: only `classify_segments` and `point_in_polygon` decide, so there is no tolerance to set.
// Complexity and thread safety: see this file's header.
inline HolesCheck check_holes(const std::vector<Point2>& outer,
                              const std::vector<std::vector<Point2>>& holes) noexcept {
  const std::size_t count = holes.size();
  for (std::size_t h = 0; h < count; ++h) {
    if (detail::boundaries_meet(holes[h], outer)) {
      return {HolesError::hole_meets_outer, h, 0};
    }
    if (point_in_polygon(outer, holes[h][0]) != Containment::inside) {
      return {HolesError::hole_outside, h, 0};
    }
  }
  for (std::size_t g = 0; g < count; ++g) {
    for (std::size_t h = g + 1; h < count; ++h) {
      if (detail::boundaries_meet(holes[g], holes[h])) {
        return {HolesError::holes_meet, g, h};
      }
      if (point_in_polygon(holes[g], holes[h][0]) == Containment::inside) {
        return {HolesError::hole_in_hole, h, g};
      }
      if (point_in_polygon(holes[h], holes[g][0]) == Containment::inside) {
        return {HolesError::hole_in_hole, g, h};
      }
    }
  }
  return {};
}

}  // namespace cad::math
