// segment2.hpp — exact classification of how two closed 2D segments meet.
//
// What this is for. Sketch validation rejects self-intersecting profiles, and the 2D region code needs
// to know where edges meet; both need the same answer: do these two closed segments share a point, and
// is that shared point a real crossing, an endpoint touch, or a stretch of collinear overlap.
// `classify_segments` answers it in one call.
//
// Why the answer is exact (docs/decisions/D-003 item 3). The classification is built only from the
// signs of `orient2d` (cad/math/predicates.hpp), which is exact, and exact comparisons of the input
// coordinates with `<`. There is no tolerance and no intersection point is computed, so no rounding can
// move an outcome: two configurations get the same classification whenever the four orientation signs
// and the coordinate comparisons agree, however close to degenerate they are. A tolerance-based test
// would call the tested near-ulp crossing a touch or an overlap.
//
// The four outcomes (closed segments [p0, p1] and [q0, q1]):
//   None    — no common point.
//   Proper  — exactly one common point, interior to both segments: a true crossing.
//   Touch   — exactly one common point, and it is an endpoint of at least one segment.
//   Overlap — collinear, sharing a piece of positive length.
//
// Degenerate segments (both ends equal, a single point) are legal input and are classified by the same
// rules: a point counts as an endpoint of its own segment, so a point on another segment gives Touch and
// a point can never produce Proper. A point-segment pair whose shared set is that point is not a piece
// of positive length, so two identical points give Touch, not Overlap.
//
// Why lexicographic order is the order along a line. For points on one line, comparing x first and y
// second orders them the way the line runs: on any line the x coordinates are strictly monotone along
// it unless the line is vertical, where x is constant and the y coordinates are strictly monotone, and
// lexicographic order is exactly one of those two. So on a shared line "between the ends" is a pair of
// lexicographic comparisons, exact, with no projection, no division and no square root — which is what
// keeps the collinear and endpoint tests free of computed quantities.
//
// Key rules
// - Comparisons use `<` only, never `==` on doubles (-Wfloat-equal): point equality is
//   `!lex_less(a, b) && !lex_less(b, a)`.
// - Every function is inline, noexcept, allocates nothing and reads only its arguments, so all of them
//   are trivially thread-safe.
// - Coordinates must be finite and inside `orient2d`'s valid range (cad/math/predicates.hpp); NaN or
//   infinite coordinates give a meaningless classification.
#pragma once

#include <cstdint>

#include "cad/math/point2.hpp"
#include "cad/math/predicates.hpp"

namespace cad::math {

// How two closed segments [p0, p1] and [q0, q1] meet. See `classify_segments`.
enum class SegmentIntersection : std::uint8_t {
  None,    // no common point
  Proper,  // exactly one common point, interior to both segments (a true crossing)
  Touch,   // exactly one common point, and it is an endpoint of at least one segment
  Overlap, // collinear, sharing a piece of positive length
};

// Lexicographic order on points: a.x < b.x, or a.x and b.x equal and a.y < b.y. Exact — plain `<` on
// the coordinates, never `==`, which is why "equal" is written as neither point preceding the other.
// Not a strict order for NaN coordinates, which are outside this header's contract.
inline bool lex_less(Point2 a, Point2 b) noexcept {
  return a.x < b.x || (!(b.x < a.x) && a.y < b.y);
}

namespace detail {

// True when a and b have the same coordinates: neither is lexicographically less than the other. Exact.
inline bool lex_equal(Point2 a, Point2 b) noexcept { return !lex_less(a, b) && !lex_less(b, a); }

// The lexicographically smaller of two points.
inline Point2 lex_min(Point2 a, Point2 b) noexcept { return lex_less(b, a) ? b : a; }

// The lexicographically larger of two points.
inline Point2 lex_max(Point2 a, Point2 b) noexcept { return lex_less(a, b) ? b : a; }

// True when x, already known to lie on the line through a and b, lies on the closed segment from a to
// b — that is, is lexicographically between its ends, inclusive. Exact: two `lex_less` tests, no
// arithmetic. The endpoints count as inside, and for a degenerate segment (a == b) only that point is.
inline bool between(Point2 a, Point2 b, Point2 x) noexcept {
  const Point2 lo = lex_min(a, b);
  const Point2 hi = lex_max(a, b);
  return !lex_less(x, lo) && !lex_less(hi, x);
}

}  // namespace detail

// Classifies how the closed segment [p0, p1] meets the closed segment [q0, q1].
// In: four sketch points, finite and in `orient2d`'s valid range. Either segment may be degenerate
// (both ends equal, a single point). No tolerance: the answer is decided from the four exact
// orientation signs o1 = orient2d(p0, p1, q0), o2 = orient2d(p0, p1, q1), o3 = orient2d(q0, q1, p0),
// o4 = orient2d(q0, q1, p1), and exact coordinate comparisons.
// Out: the `SegmentIntersection` for the pair — None, Proper (one common point interior to both),
// Touch (one common point, an endpoint of at least one segment) or Overlap (collinear, sharing a piece
// of positive length). Symmetric in the two segments and in each segment's end order.
// How: if all four signs are 0 the segments are collinear (or degenerate), and the shared part is the
// intersection of the two lexicographic ranges [plo, phi] and [qlo, qhi]: empty gives None, a piece of
// positive length gives Overlap, a single point gives Touch. If all four are nonzero the segments cross
// properly exactly when the ends of each lie on opposite sides of the other's line, o1 != o2 and
// o3 != o4; otherwise they do not meet. Otherwise exactly one endpoint is on the other's line, and the
// segments meet only if that endpoint lies between the other's ends: Touch.
// Why the last case is complete: if o1 == 0 but o2 != 0, segment q is not on p's line and meets that
// line only at q0, so the segments meet only if q0 lies on segment p — and likewise for the other three
// endpoints. A degenerate segment (a point P) gives two zero orientations for its own line and, unless P
// is on the other segment's line, two equal nonzero ones, so it lands here too and is never "between"
// the other's ends, which is why a point never yields Proper.
// Complexity: four `orient2d` calls — the filter's cost for typical input, the exact expansion path
// only for nearly collinear triples — plus a constant number of coordinate comparisons.
inline SegmentIntersection classify_segments(Point2 p0, Point2 p1, Point2 q0, Point2 q1) noexcept {
  const int o1 = orient2d(p0, p1, q0);
  const int o2 = orient2d(p0, p1, q1);
  const int o3 = orient2d(q0, q1, p0);
  const int o4 = orient2d(q0, q1, p1);

  if (o1 == 0 && o2 == 0 && o3 == 0 && o4 == 0) {
    // Collinear (or degenerate): intersect the two segments as lexicographic ranges.
    const Point2 start = detail::lex_max(detail::lex_min(p0, p1), detail::lex_min(q0, q1));
    const Point2 end = detail::lex_min(detail::lex_max(p0, p1), detail::lex_max(q0, q1));
    if (lex_less(end, start)) {
      return SegmentIntersection::None;
    }
    if (lex_less(start, end)) {
      return SegmentIntersection::Overlap;
    }
    return SegmentIntersection::Touch;
  }

  if (o1 != 0 && o2 != 0 && o3 != 0 && o4 != 0) {
    return (o1 != o2 && o3 != o4) ? SegmentIntersection::Proper : SegmentIntersection::None;
  }

  const bool touch = (o1 == 0 && detail::between(p0, p1, q0)) || (o2 == 0 && detail::between(p0, p1, q1)) ||
                     (o3 == 0 && detail::between(q0, q1, p0)) || (o4 == 0 && detail::between(q0, q1, p1));
  return touch ? SegmentIntersection::Touch : SegmentIntersection::None;
}

}  // namespace cad::math
