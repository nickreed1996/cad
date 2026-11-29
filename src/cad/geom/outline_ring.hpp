// outline_ring.hpp — an outline of lines and arcs, as the sketch writes it, turned into the closed
// profile (Ring) of ring2.hpp. D-056 point 2: a sketch profile arrives as its edges in loop order,
// each arc given by the turn as it was walked (its center and which way round), and the Ring a recess
// is cut from must run anticlockwise. polygon_ring.hpp does the same job for a list of points joined
// by straight edges; this is the version that carries arcs. Reading the statement is a later task.
//
// The representation this fills (ring2.hpp): edges in order, anticlockwise, each storing its start
// point and ending at the next edge's start (the last at the first). An arc edge stores the circle
// (center, radius), t0 with 0 <= t0 < 2 pi, and t1 = t0 + the signed sweep, positive for an arc walked
// anticlockwise and negative for one walked clockwise (D-020).
//
// Checks, in order, each ending the call; on failure the returned ring has no edges and reversed is
// false. n = e.size(); the "end" of edge k is e[(k + 1) % n].start:
//   1 bad_tolerance: tol is not finite and > 0.
//   2 too_few: n < 2, or n == 2 with no arc among the two edges.
//   3 bad_point: a start coordinate that is not finite, or the center coordinate of an arc that is
//     not finite.
//   4 degenerate: an edge (line or arc) whose chord has no length — with dx = end.x - start.x and
//     dy = end.y - start.y, sqrt(dx * dx + dy * dy) <= tol — checked for every edge before step 5.
//   5 degenerate: a corner between two lines that does not turn: for edge k, when edge (k + n - 1) % n
//     and edge k are both lines and o = detail::orient2(prev start, this start, this end) is neither
//     positive nor negative. A corner with an arc on either side is not tested.
//   6 bad_arc: an arc whose start is not further than tol from its center, or whose ends are not at
//     one radius within tol (r0 = |start - center|, r1 = |end - center|; bad_arc unless
//     r0 > tol and |r0 - r1| <= tol).
//   7 (the crossing test goes here in a later task, once T-392's meeting points exist).
//   8 the edges, by detail::outline_edges below.
//   9 degenerate: ring_area of the ring is not finite, or is neither positive nor negative.
//  10 with area > 0 the ring is the result (reversed false); with area < 0 the outline runs clockwise
//     and the reversed edge list is built and turned into the ring (reversed true).
//
// Why (for the documentation): D-056 — the Ring must be anticlockwise and the faces are named by the
// file's edges, so the caller needs to know whether the outline was turned round. polygon_ring's rule
// (first point stays first) is kept so the two constructors agree.
//
// The radius is the start's distance from the center, and the start points are stored rather than
// computed from the center and an angle, so neighbouring edges share their vertex bit for bit
// (ring2.hpp's representation); an arc's end may be off the circle by up to tol and that is not
// corrected. atan2, like cos and sin (D-054), may differ by one unit in the last place across C
// libraries, so t0, t1 and any area built from them agree only within a tolerance (D-004); the folds
// put t0 in [0, 2 pi) as ring2.hpp requires. Lengths are compared with the caller's tol (AGENTS.md
// rule 4); the straight-corner test between two lines stays exact, as in polygon_ring.
//
// Cost: O(n) for the checks and the ring, plus the O(edges) of ring_area. Pure, holds no state and is
// safe to call from several threads at once.
#pragma once

#include <cmath>
#include <cstddef>
#include <numbers>
#include <span>
#include <vector>

#include "cad/geom/polygon_ring.hpp"
#include "cad/geom/ring2.hpp"
#include "cad/math/point2.hpp"

namespace cad::geom {

// One edge of an outline: it runs from `start` to the next edge's start (the last back to the
// first). An arc (arc == true) turns about `center`, anticlockwise when ccw, clockwise otherwise.
// center and ccw are not read for a line.
struct OutlineEdge {
  cad::math::Point2 start{};
  bool arc = false;
  cad::math::Point2 center{};
  bool ccw = true;
};

// The result: on success error none, ring anticlockwise, reversed true when the input ran
// clockwise and was turned round; on failure ring empty and reversed false.
struct OutlineRing {
  RingError error = RingError::none;
  Ring ring;
  bool reversed = false;
};

namespace detail {

// The ring edges of a checked (steps 1 to 6 of outline_ring) outline of at least one edge: edge k is
// a line if e[k].arc is false, else the arc of the circle (e[k].center, r0) starting at angle t0 and
// running the sweep that ends at the next edge's start, anticlockwise when e[k].ccw and clockwise
// otherwise. The radius and t0 are the start's distance and angle, so every start point is e[k].start
// unchanged. t0 is folded into [0, 2 pi) and t1 = t0 + sweep, with sweep in (0, 2 pi] for an
// anticlockwise arc and [-2 pi, 0) for a clockwise one. Cost: O(n). Pure.
inline Ring outline_edges(std::span<const OutlineEdge> e) {
  const std::size_t n = e.size();
  Ring ring;
  ring.edges.reserve(n);
  const double two_pi = 2.0 * std::numbers::pi;
  for (std::size_t k = 0; k < n; ++k) {
    RingEdge re{false, e[k].start, {}, 0.0, 0.0, 0.0};
    if (e[k].arc) {
      const double ax = e[k].start.x - e[k].center.x;
      const double ay = e[k].start.y - e[k].center.y;
      const cad::math::Point2 end = e[(k + 1) % n].start;
      const double bx = end.x - e[k].center.x;
      const double by = end.y - e[k].center.y;
      const double r0 = std::sqrt(ax * ax + ay * ay);
      double t0 = std::atan2(ay, ax);
      if (t0 < 0.0) {
        t0 += two_pi;
      }
      double tq = std::atan2(by, bx);
      if (tq < 0.0) {
        tq += two_pi;
      }
      double sweep = tq - t0;
      if (e[k].ccw) {
        if (sweep <= 0.0) {
          sweep += two_pi;  // (0, 2 pi]
        }
      } else {
        if (sweep >= 0.0) {
          sweep -= two_pi;  // [-2 pi, 0)
        }
      }
      re.arc = true;
      re.center = e[k].center;
      re.radius = r0;
      re.t0 = t0;
      re.t1 = t0 + sweep;
    }
    ring.edges.push_back(re);
  }
  return ring;
}

}  // namespace detail

// The closed profile of an outline: e are the edges in loop order, each running from its start to the
// next edge's start (the last back to the first), an arc turning about its own center the way it was
// walked; tol is the length tolerance, in the sketch plane's units, that every comparison uses.
// Returns the ring anticlockwise — edge 0 at e[0].start, reversed true when the outline ran clockwise
// and its edges were turned round — or an error with no ring: bad_tolerance unless tol is finite and
// > 0, too_few for fewer than 2 edges or for 2 edges with no arc, bad_point for a start or an arc's
// center coordinate that is not finite, degenerate for an edge whose chord is no longer than tol, a
// corner between two lines that does not turn, or an area that is zero or not finite, bad_arc for an
// arc whose ends are not at one radius from its center within tol, or a radius no greater than tol.
// The file header lists the checks in the order they end the call and does not yet test whether two
// edges cross. Cost: O(n). Pure.
inline OutlineRing outline_ring(std::span<const OutlineEdge> e, double tol) {
  OutlineRing out;
  if (!std::isfinite(tol) || !(tol > 0.0)) {
    out.error = RingError::bad_tolerance;
    return out;
  }
  const std::size_t n = e.size();
  if (n < 2) {
    out.error = RingError::too_few;
    return out;
  }
  {
    bool any_arc = false;
    for (std::size_t k = 0; k < n; ++k) {
      any_arc = any_arc || e[k].arc;
    }
    if (n == 2 && !any_arc) {
      out.error = RingError::too_few;
      return out;
    }
  }
  for (std::size_t k = 0; k < n; ++k) {
    if (!std::isfinite(e[k].start.x) || !std::isfinite(e[k].start.y) ||
        (e[k].arc && (!std::isfinite(e[k].center.x) || !std::isfinite(e[k].center.y)))) {
      out.error = RingError::bad_point;
      return out;
    }
  }
  for (std::size_t k = 0; k < n; ++k) {
    const cad::math::Point2 end = e[(k + 1) % n].start;
    const double dx = end.x - e[k].start.x;
    const double dy = end.y - e[k].start.y;
    if (std::sqrt(dx * dx + dy * dy) <= tol) {
      out.error = RingError::degenerate;
      return out;
    }
  }
  for (std::size_t k = 0; k < n; ++k) {
    const std::size_t prev = (k + n - 1) % n;
    if (e[prev].arc || e[k].arc) {
      continue;
    }
    const double o = detail::orient2(e[prev].start, e[k].start, e[(k + 1) % n].start);
    if (!(o > 0.0) && !(o < 0.0)) {
      out.error = RingError::degenerate;
      return out;
    }
  }
  for (std::size_t k = 0; k < n; ++k) {
    if (!e[k].arc) {
      continue;
    }
    const double ax = e[k].start.x - e[k].center.x;
    const double ay = e[k].start.y - e[k].center.y;
    const cad::math::Point2 end = e[(k + 1) % n].start;
    const double bx = end.x - e[k].center.x;
    const double by = end.y - e[k].center.y;
    const double r0 = std::sqrt(ax * ax + ay * ay);
    const double r1 = std::sqrt(bx * bx + by * by);
    if (!(r0 > tol) || !(std::fabs(r0 - r1) <= tol)) {
      out.error = RingError::bad_arc;
      return out;
    }
  }
  // The crossing test goes here in a later task: it needs the meeting points of T-392.
  out.ring = detail::outline_edges(e);
  const double area = ring_area(out.ring);
  if (!std::isfinite(area) || (!(area > 0.0) && !(area < 0.0))) {
    out.ring.edges.clear();
    out.error = RingError::degenerate;
    return out;
  }
  if (area > 0.0) {
    return out;
  }
  std::vector<OutlineEdge> r;
  r.reserve(n);
  for (std::size_t i = 0; i < n; ++i) {
    const OutlineEdge& from = e[n - 1 - i];
    OutlineEdge q;
    q.start = (i == 0) ? e[0].start : e[n - i].start;
    q.arc = from.arc;
    q.center = from.center;
    q.ccw = !from.ccw;
    r.push_back(q);
  }
  out.ring = detail::outline_edges(r);
  out.reversed = true;
  return out;
}

}  // namespace cad::geom
