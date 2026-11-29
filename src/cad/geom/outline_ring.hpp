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
//   7 the edges, by detail::outline_edges below.
//   8 crossing: detail::ring_crosses finds two edges meeting anywhere except at the vertex two
//     neighbours share. The ring is tested in input order, before any reversal; the geometry is the
//     same either way.
//   9 degenerate: ring_area of the ring is not finite, or is neither positive nor negative.
//  10 with area > 0 the ring is the result (reversed false); with area < 0 the outline runs clockwise
//     and the reversed edge list is built and turned into the ring (reversed true).
//
// Why (for the documentation): D-056 — the Ring must be anticlockwise and the faces are named by the
// file's edges, so the caller needs to know whether the outline was turned round. polygon_ring's rule
// (first point stays first) is kept so the two constructors agree.
//
// Why the crossing check (D-056 point 3): a ring that crosses itself is not a profile, and the recess
// and prism code would make a body that is not valid. polygon_ring refuses it for lines; this is the
// same rule for arcs, and — as there — any meeting that is not the shared vertex is a crossing, even a
// touch. A neighbour pair is excused because a line tangent to an arc (a slot's side) meets it at the
// shared vertex and nowhere else.
//
// The radius is the start's distance from the center, and the start points are stored rather than
// computed from the center and an angle, so neighbouring edges share their vertex bit for bit
// (ring2.hpp's representation); an arc's end may be off the circle by up to tol and that is not
// corrected. atan2, like cos and sin (D-054), may differ by one unit in the last place across C
// libraries, so t0, t1 and any area built from them agree only within a tolerance (D-004); the folds
// put t0 in [0, 2 pi) as ring2.hpp requires. Lengths are compared with the caller's tol (AGENTS.md
// rule 4); the straight-corner test between two lines stays exact, as in polygon_ring.
//
// Cost: O(n) for the checks and the ring, O(n^2) for the crossing test (sketches have tens of edges),
// plus the O(edges) of ring_area. Pure, holds no state and is safe to call from several threads at
// once.
#pragma once

#include <cmath>
#include <cstddef>
#include <numbers>
#include <span>
#include <vector>

#include "cad/geom/arc_extent.hpp"
#include "cad/geom/meet2.hpp"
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

// Are the two points no further than tol apart: with dx = p.x - q.x and dy = p.y - q.y, whether
// sqrt(dx * dx + dy * dy) <= tol. tol is the caller's length tolerance, in sketch units. A point whose
// coordinate is not finite gives false, since neither comparison holds.
inline bool near(cad::math::Point2 p, cad::math::Point2 q, double tol) {
  const double dx = p.x - q.x;
  const double dy = p.y - q.y;
  return std::sqrt(dx * dx + dy * dy) <= tol;
}

// Is the point p on the ring arc A, whichever way round A runs? The angle is atan2 of p about A's
// center; on_arc wants an anticlockwise range, so a clockwise arc (t1 < t0) has its ends swapped.
// on_arc errs wide by 1e-9 rad, so a point level with one of A's ends counts as on it. A point whose
// coordinates are not finite gives false.
inline bool on_ring_arc(const RingEdge& A, cad::math::Point2 p) {
  const double s = std::atan2(p.y - A.center.y, p.x - A.center.x);
  return A.t1 > A.t0 ? on_arc(s, A.t0, A.t1) : on_arc(s, A.t1, A.t0);
}

// Is p on the arc A away from both of A's ends: on_ring_arc, and not within tol of A.start nor of
// `end` (A's own end point, which the caller has already). tol is the caller's length tolerance. Used
// for two arcs of one circle, where an overlap is only excused at a shared vertex.
inline bool inside_arc(const RingEdge& A, cad::math::Point2 end, cad::math::Point2 p, double tol) {
  if (near(p, A.start, tol) || near(p, end, tol)) {
    return false;
  }
  return on_ring_arc(A, p);
}

// Does the ring's outline meet itself anywhere other than at the vertex two neighbours share
// (D-056 point 3)? For every pair of edges i < j, with A = edge i, B = edge j, an edge's end being the
// next edge's start, two kinds of meeting are excused: `next` when j == i + 1 (A's end is B's start)
// and `wrap` when i == 0 and j == n - 1 (A's start is B's end; with n == 2 both hold), so a point is
// excused when it is within tol of A's end in the first case or of A.start in the second. Two lines
// that are not neighbours are tested with detail::segments_touch, which counts a touch as a meeting;
// neighbours are skipped, since two lines that turn meet only at their shared vertex (step 5 of
// outline_ring refused a corner that does not turn). A line and an arc use segment_circle, two arcs
// circle_circle: any meeting point of the carriers that is on both edges and not excused gives true.
// Two arcs of one circle have no isolated meeting points; there, one of the two ends and the middle
// of each arc lying inside the other (inside_arc) is an overlap, and overlap happens exactly when one
// of those points lies inside the other arc. Returns false when no pair meets.
//
// A line tangent to an arc at the shared vertex (a slot's side) is found by segment_circle within tol
// and excused there. Cost: O(n^2) pairs, O(1) each. Pure.
inline bool ring_crosses(const Ring& ring, double tol) {
  const std::size_t n = ring.edges.size();
  for (std::size_t i = 0; i + 1 < n; ++i) {
    for (std::size_t j = i + 1; j < n; ++j) {
      const RingEdge& A = ring.edges[i];
      const RingEdge& B = ring.edges[j];
      const cad::math::Point2 aend = ring.edges[(i + 1) % n].start;
      const cad::math::Point2 bend = ring.edges[(j + 1) % n].start;
      const bool next = (j == i + 1);
      const bool wrap = (i == 0 && j == n - 1);
      const auto shared = [&](cad::math::Point2 p) {
        return (next && near(p, aend, tol)) || (wrap && near(p, A.start, tol));
      };
      if (!A.arc && !B.arc) {
        if (next || wrap) {
          continue;
        }
        if (segments_touch(A.start, aend, B.start, bend)) {
          return true;
        }
        continue;
      }
      if (A.arc != B.arc) {
        const RingEdge& L = A.arc ? B : A;
        const RingEdge& C = A.arc ? A : B;
        const cad::math::Point2 lend = A.arc ? bend : aend;
        const Meet2 m = segment_circle(L.start, lend, C.center, C.radius, tol);
        for (std::size_t k = 0; k < m.count; ++k) {
          if (on_ring_arc(C, m.p[k]) && !shared(m.p[k])) {
            return true;
          }
        }
        continue;
      }
      const Meet2 m = circle_circle(A.center, A.radius, B.center, B.radius, tol);
      if (m.same_circle) {
        const double am = (A.t0 + A.t1) / 2.0;
        const cad::math::Point2 amid{A.center.x + A.radius * std::cos(am),
                                     A.center.y + A.radius * std::sin(am)};
        const double bm = (B.t0 + B.t1) / 2.0;
        const cad::math::Point2 bmid{B.center.x + B.radius * std::cos(bm),
                                     B.center.y + B.radius * std::sin(bm)};
        if (inside_arc(A, aend, B.start, tol) || inside_arc(A, aend, bend, tol) ||
            inside_arc(A, aend, bmid, tol) || inside_arc(B, bend, A.start, tol) ||
            inside_arc(B, bend, aend, tol) || inside_arc(B, bend, amid, tol)) {
          return true;
        }
        continue;
      }
      for (std::size_t k = 0; k < m.count; ++k) {
        if (on_ring_arc(A, m.p[k]) && on_ring_arc(B, m.p[k]) && !shared(m.p[k])) {
          return true;
        }
      }
    }
  }
  return false;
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
// arc whose ends are not at one radius from its center within tol, or a radius no greater than tol,
// or crossing for two edges that meet anywhere other than at the vertex two neighbours share.
// The file header lists the checks in the order they end the call. Cost: O(n^2) for the crossing
// test, O(n) for the rest. Pure.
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
  out.ring = detail::outline_edges(e);
  if (detail::ring_crosses(out.ring, tol)) {
    out.ring.edges.clear();
    out.error = RingError::crossing;
    return out;
  }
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
