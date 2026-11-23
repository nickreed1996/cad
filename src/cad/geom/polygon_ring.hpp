// polygon_ring.hpp — the closed 2D profile of an inline `polygon`: the points in the order given,
// joined by straight edges, the last edge back to the first point. SPEC §4.2.4 allows the simple
// profiles rect, circle, slot and polygon inline; this is the fourth of them, built next to the
// constructors of ring2.hpp and slot_ring.hpp. A prototype showed the recess code already cuts such
// a ring — concave ones too — into a valid body; what was missing is the constructor that refuses
// the point lists that are not a polygon and gives the ring its direction. Reading the statement
// and cutting the pocket are later tasks.
//
// The result is n line edges (arc false, only start set) in edge order, anticlockwise as Ring
// requires, with edge 0 starting at the list's first point. Checks, in order, each ending the call;
// on failure the returned ring has no edges. Indices are modulo n, so edge i runs from pts[i] to
// pts[(i + 1) % n]:
//   1 too_few: fewer than 3 points.
//   2 bad_point: an x or a y that is not finite.
//   3 degenerate: a corner whose turn detail::orient2(prev, point, next) is neither positive nor
//      negative. A repeated point, a straight corner and a fold back all give 0; NaN fails both
//      comparisons.
//   4 crossing: detail::segments_touch of edge i and edge j for j = i + 2 .. n - 1, leaving out the
//      pair i == 0 && j == n - 1, whose two edges are neighbours at the closing edge.
//   5 degenerate: twice the signed area a2, summed in order as
//      a2 = a2 + detail::orient2(pts[0], pts[i], pts[i + 1]) for i = 1 .. n - 2, is not finite or is
//      zero.
//   6 the edges: with a2 > 0.0 the points already run anticlockwise and edge i starts at pts[i];
//      with a2 < 0.0 they run clockwise, so edge 0 starts at pts[0] and edge i (i >= 1) at
//      pts[n - i].
//
// Why the direction is fixed here instead of asked of the user: a file may list the points either
// way round, and under a setup that looks from the other side the same points arrive mirrored. A
// ring has one direction, so the constructor is where both cases are put right. The first point
// stays first because the edge order names the walls later and "starts where the file starts" needs
// no geometry to explain. A straight corner is refused rather than merged: merging would silently
// change how many walls the pocket has and which index each gets, so the file should say what it
// means. There is no tolerance argument because every test is on the sign of a fixed expression
// (D-004, AGENTS.md rule 4); a polygon that is nearly degenerate is taken, and the recess checks
// that follow measure it with the body's tolerance.
//
// ring_area and ring_box of ring2.hpp work on the result unchanged.
// Cost: O(n) for the corners and the area, O(n^2) for the crossing test — a profile written by hand
// has few points; a later task may sort the edges if profiles get long. Pure, holds no state and is
// safe to call from several threads at once.
#pragma once

#include <cmath>
#include <cstddef>
#include <span>

#include "cad/geom/ring2.hpp"
#include "cad/math/point2.hpp"

namespace cad::geom {
namespace detail {

// (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x), exactly this expression (D-004): > 0 when
// a, b, c turn anticlockwise, < 0 clockwise, 0 on one line. Cost: O(1). Pure.
inline double orient2(cad::math::Point2 a, cad::math::Point2 b, cad::math::Point2 c) noexcept {
  return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}

// True when the segment p1-p2 and the segment p3-p4 cross or touch. With d1 = orient2(p3, p4, p1),
// d2 = orient2(p3, p4, p2), d3 = orient2(p1, p2, p3), d4 = orient2(p1, p2, p4): true when d1 and d2
// have opposite signs and d3 and d4 have opposite signs; true when one of d1, d2, d3, d4 is zero and
// the point the other pair of arguments names lies in the box of the segment it is measured against
// (p1 and p2 against p3-p4, p3 and p4 against p1-p2); false otherwise. "zero" is
// !(d > 0.0) && !(d < 0.0), which a NaN also is, and "q in the box of a-b" is
// min(a.x, b.x) <= q.x <= max(a.x, b.x) and the same in y — a NaN coordinate fails those
// comparisons, so a NaN only ever reaches the "false otherwise" branch. Cost: O(1). Pure.
inline bool segments_touch(cad::math::Point2 p1, cad::math::Point2 p2, cad::math::Point2 p3,
                           cad::math::Point2 p4) noexcept {
  const double d1 = orient2(p3, p4, p1);
  const double d2 = orient2(p3, p4, p2);
  const double d3 = orient2(p1, p2, p3);
  const double d4 = orient2(p1, p2, p4);
  const auto opposite = [](double u, double v) noexcept {
    return (u > 0.0 && v < 0.0) || (u < 0.0 && v > 0.0);
  };
  if (opposite(d1, d2) && opposite(d3, d4)) {
    return true;
  }
  const auto zero = [](double d) noexcept { return !(d > 0.0) && !(d < 0.0); };
  const auto in_box = [](cad::math::Point2 q, cad::math::Point2 a, cad::math::Point2 b) noexcept {
    const double xlo = a.x < b.x ? a.x : b.x;
    const double xhi = a.x < b.x ? b.x : a.x;
    const double ylo = a.y < b.y ? a.y : b.y;
    const double yhi = a.y < b.y ? b.y : a.y;
    return xlo <= q.x && q.x <= xhi && ylo <= q.y && q.y <= yhi;
  };
  if (zero(d1) && in_box(p1, p3, p4)) {
    return true;
  }
  if (zero(d2) && in_box(p2, p3, p4)) {
    return true;
  }
  if (zero(d3) && in_box(p3, p1, p2)) {
    return true;
  }
  if (zero(d4) && in_box(p4, p1, p2)) {
    return true;
  }
  return false;
}

}  // namespace detail

// The closed profile through pts, the points joined in the order given by straight edges with the
// last edge closing back onto pts[0]; pts are coordinates in the sketch plane's units. Returns the
// ring anticlockwise with edge 0 at pts[0], or an error with no ring: too_few for fewer than 3
// points, bad_point for a coordinate that is not finite, degenerate for a corner that does not turn
// or for a twice-signed area that is zero or not finite, crossing for two edges that are not
// neighbours and touch or cross. The file header lists the checks in the order they end the call.
// Cost: O(n) plus an O(n^2) crossing test. Pure.
inline RingResult polygon_ring(std::span<const cad::math::Point2> pts) {
  RingResult out;
  const std::size_t n = pts.size();
  if (n < 3) {
    out.error = RingError::too_few;
    return out;
  }
  for (std::size_t i = 0; i < n; ++i) {
    if (!std::isfinite(pts[i].x) || !std::isfinite(pts[i].y)) {
      out.error = RingError::bad_point;
      return out;
    }
  }
  for (std::size_t i = 0; i < n; ++i) {
    const double cr = detail::orient2(pts[(i + n - 1) % n], pts[i], pts[(i + 1) % n]);
    if (!(cr > 0.0 || cr < 0.0)) {
      out.error = RingError::degenerate;
      return out;
    }
  }
  for (std::size_t i = 0; i < n; ++i) {
    const std::size_t i1 = (i + 1) % n;
    for (std::size_t j = i + 2; j < n; ++j) {
      if (i == 0 && j == n - 1) {
        continue;
      }
      if (detail::segments_touch(pts[i], pts[i1], pts[j], pts[(j + 1) % n])) {
        out.error = RingError::crossing;
        return out;
      }
    }
  }
  double a2 = 0.0;
  for (std::size_t i = 1; i + 1 < n; ++i) {
    a2 = a2 + detail::orient2(pts[0], pts[i], pts[i + 1]);
  }
  if (!std::isfinite(a2) || !(a2 > 0.0 || a2 < 0.0)) {
    out.error = RingError::degenerate;
    return out;
  }
  Ring ring;
  ring.edges.reserve(n);
  if (a2 > 0.0) {
    for (std::size_t i = 0; i < n; ++i) {
      ring.edges.push_back(RingEdge{false, pts[i], {}, 0.0, 0.0, 0.0});
    }
  } else {
    ring.edges.push_back(RingEdge{false, pts[0], {}, 0.0, 0.0, 0.0});
    for (std::size_t i = 1; i < n; ++i) {
      ring.edges.push_back(RingEdge{false, pts[n - i], {}, 0.0, 0.0, 0.0});
    }
  }
  out.ring = ring;
  return out;
}

}  // namespace cad::geom
