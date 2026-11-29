// ring2.hpp — the closed 2D profiles (rings) of lines and arcs that a recess is cut from.
//
// docs/algorithms/recess.md, "Phase 1b tasks" item 1. The bracket of SPEC §0 needs two: the
// cable_slot pocket is a 40 x 12 rectangle with corner_radius 3 (4 lines and 4 quarter arcs) and each
// mount[k] hole is a circle (one closed arc). Later tasks build the recess's faces from these edges,
// one wall per edge, in the order given below.
//
// Representation. A ring is a list of edges in order, anticlockwise. Each edge stores its start point;
// it ends at the next edge's start (the last edge at the first edge's start, a circle's one edge at
// its own start). An arc also stores its circle (center, radius) and its angles t0 < t1,
// anticlockwise, with 0 <= t0 < 2 pi and t1 <= t0 + 2 pi; a circle is one closed arc. Rings are only
// made by the two constructors here, from checked parameters, so they are valid by construction: no
// general self-intersection test is needed yet.
//
// Start points are stored rather than computed from the center and an angle because cos and sin of a
// quarter turn are not exact. Stored points keep the corners of neighbouring edges identical bit for
// bit (D-004).
//
// Fixed edge order of rounded_rect_ring, which later tasks name walls from (`wall[-Y]`,
// `corner[+X-Y]`; docs/algorithms/naming.md): 0 bottom side -Y, 1 corner +X-Y, 2 right side +X,
// 3 corner +X+Y, 4 top side +Y, 5 corner -X+Y, 6 left side -X, 7 corner -X-Y.
//
// too_round compares the computed inner coordinates (xi0 < xi1, yi0 < yi1) instead of 2r against the
// side. A full-round end (2r == side) has xi0 == xi1, and its straight parts would have no length;
// this representation holds no zero-length edge, so such a profile is refused for now. Whether to
// accept it later is an open problem.
//
// ring_area is the shoelace sum over the start points taken about the first point — the differences
// from that point keep the sum accurate far from the origin — plus one circular segment per arc edge.
// ring_box takes every start point plus the axis points of each arc (its center offset by the radius
// along a coordinate axis) whose angle lies between t0 and t1.
//
// Cost: the constructors are O(1), ring_area and ring_box O(edges). All four are pure, hold no state
// and are safe to call from several threads at once.
#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <vector>

#include "cad/math/point2.hpp"
#include "cad/math/vec2.hpp"

namespace cad::geom {

using cad::math::Point2;
using cad::math::Vec2;

// A quarter turn in radians. Arc angles are whole multiples of it where the constructors make them,
// computed as static_cast<double>(k) * kQuarterTurn, so the comparisons in ring_box are exact.
inline constexpr double kQuarterTurn = std::numbers::pi / 2.0;

// One edge of a ring: a line from start to the next edge's start, or (arc == true) an anticlockwise
// arc of the circle (center, radius) from angle t0 to t1, which starts at start. The arc fields are
// only meaningful when arc is true; a line leaves them at their defaults.
struct RingEdge {
  bool arc = false;
  Point2 start{};
  Point2 center{};     // arc only
  double radius = 0.0; // arc only
  double t0 = 0.0;     // arc only
  double t1 = 0.0;     // arc only
};

// A closed profile: edges in order, anticlockwise. No edges means no profile.
struct Ring {
  std::vector<RingEdge> edges;
};

// An axis-aligned 2D box: the corner with the least coordinates, the corner with the greatest.
struct Box2 {
  Point2 lo{};
  Point2 hi{};
};

// Why a constructor failed. none on success.
enum class RingError : std::uint8_t {
  none,
  bad_center,  // a center coordinate is not finite
  bad_size,    // a size component is not finite and > 0, or a corner coordinate overflows
  bad_radius,  // the radius is not finite and > 0 (circle_ring: or center.x + r overflows)
  too_round,   // rounded rectangle: the straight parts would have no length
  too_few,     // polygon: fewer than 3 points
  bad_point,   // polygon: a point coordinate is not finite
  degenerate,  // polygon: a corner that does not turn (a repeated point, a straight corner, a fold
               // back), or an area that is zero or not finite
  crossing,    // polygon: two edges that are not neighbours touch or cross
  bad_tolerance,  // outline: the tolerance is not finite and > 0
  bad_arc,        // outline: an arc whose ends are not at one radius from its center within the
                  // tolerance, or whose radius is not greater than the tolerance
};

// On success error == none and ring holds the edges; on failure ring has no edges.
struct RingResult {
  RingError error = RingError::none;
  Ring ring;
};

// A rectangle centered at c with side lengths size.x and size.y and every corner rounded with radius
// r, as the 8 edges and angles listed in the file header. Inputs are lengths in the sketch plane's
// units; r is the corner radius of all four corners. Checks, in order, each ending the call:
// bad_center unless both center coordinates are finite; bad_size unless both size components are
// finite and > 0 and all four outer coordinates are finite; bad_radius unless r is finite and > 0;
// too_round unless the inner coordinates leave both straight directions a positive length. On
// failure the returned ring has no edges. Cost: O(1). Pure.
inline RingResult rounded_rect_ring(Point2 c, Vec2 size, double r) {
  RingResult out;
  if (!std::isfinite(c.x) || !std::isfinite(c.y)) {
    out.error = RingError::bad_center;
    return out;
  }
  if (!(std::isfinite(size.x) && size.x > 0.0) || !(std::isfinite(size.y) && size.y > 0.0)) {
    out.error = RingError::bad_size;
    return out;
  }
  const double hx = size.x / 2.0;
  const double hy = size.y / 2.0;
  const double x0 = c.x - hx;
  const double x1 = c.x + hx;
  const double y0 = c.y - hy;
  const double y1 = c.y + hy;
  if (!std::isfinite(x0) || !std::isfinite(x1) || !std::isfinite(y0) || !std::isfinite(y1)) {
    out.error = RingError::bad_size;
    return out;
  }
  if (!std::isfinite(r) || !(r > 0.0)) {
    out.error = RingError::bad_radius;
    return out;
  }
  const double xi0 = x0 + r;
  const double xi1 = x1 - r;
  const double yi0 = y0 + r;
  const double yi1 = y1 - r;
  if (!(xi0 < xi1) || !(yi0 < yi1)) {
    out.error = RingError::too_round;
    return out;
  }
  const auto arc = [&](int k) {
    return RingEdge{true,
                    {},
                    {},
                    r,
                    static_cast<double>(k) * kQuarterTurn,
                    static_cast<double>(k + 1) * kQuarterTurn};
  };
  Ring ring;
  ring.edges.push_back(RingEdge{false, {xi0, y0}, {}, 0.0, 0.0, 0.0});
  {
    RingEdge e = arc(3);
    e.start = {xi1, y0};
    e.center = {xi1, yi0};
    ring.edges.push_back(e);
  }
  ring.edges.push_back(RingEdge{false, {x1, yi0}, {}, 0.0, 0.0, 0.0});
  {
    RingEdge e = arc(0);
    e.start = {x1, yi1};
    e.center = {xi1, yi1};
    ring.edges.push_back(e);
  }
  ring.edges.push_back(RingEdge{false, {xi1, y1}, {}, 0.0, 0.0, 0.0});
  {
    RingEdge e = arc(1);
    e.start = {xi0, y1};
    e.center = {xi0, yi1};
    ring.edges.push_back(e);
  }
  ring.edges.push_back(RingEdge{false, {x0, yi1}, {}, 0.0, 0.0, 0.0});
  {
    RingEdge e = arc(2);
    e.start = {x0, yi0};
    e.center = {xi0, yi0};
    ring.edges.push_back(e);
  }
  out.ring = ring;
  return out;
}

// A circle centered at c with radius r: one closed arc edge, start (c.x + r, c.y), center c, radius r,
// t0 = 0.0 and t1 = 4.0 * kQuarterTurn (2 pi). Inputs are a location and a length in the sketch
// plane's units. bad_center unless both center coordinates are finite; then bad_radius unless r is
// finite, r > 0.0 and c.x + r is finite. On failure the returned ring has no edges. Cost: O(1). Pure.
inline RingResult circle_ring(Point2 c, double r) {
  RingResult out;
  if (!std::isfinite(c.x) || !std::isfinite(c.y)) {
    out.error = RingError::bad_center;
    return out;
  }
  if (!std::isfinite(r) || !(r > 0.0) || !std::isfinite(c.x + r)) {
    out.error = RingError::bad_radius;
    return out;
  }
  out.ring.edges.push_back(
      RingEdge{true, {c.x + r, c.y}, c, r, 0.0, 4.0 * kQuarterTurn});
  return out;
}

// The signed area the ring encloses, in the square of the sketch plane's length units: positive for an
// anticlockwise ring, 0 for no edges. Fixed formula (D-004): the shoelace sum s of the start points
// relative to the first one, area = s / 2.0, then for each arc edge in order the circular segment
// between its chord and the arc, 0.5 * r * r * (th - sin(th)) with th = t1 - t0. Because it uses
// std::sin, the result agrees with a recomputation only within a tolerance. Cost: O(edges). Pure.
inline double ring_area(const Ring& ring) {
  const std::size_t n = ring.edges.size();
  if (n == 0) {
    return 0.0;
  }
  const Point2 o = ring.edges[0].start;
  double s = 0.0;
  for (std::size_t k = 0; k < n; ++k) {
    const Vec2 a = ring.edges[k].start - o;
    const Vec2 b = ring.edges[(k + 1) % n].start - o;
    s += a.x * b.y - b.x * a.y;
  }
  double area = s / 2.0;
  for (const RingEdge& e : ring.edges) {
    if (!e.arc) {
      continue;
    }
    const double th = e.t1 - e.t0;
    area += 0.5 * e.radius * e.radius * (th - std::sin(th));
  }
  return area;
}

// The axis-aligned bounding box of the ring: {} (all zero) for no edges. Otherwise lo and hi start at
// the first start point and take in every start point and, for each arc, the axis points of its circle
// (center offset by the radius along a coordinate axis) whose angle a = static_cast<double>(k) *
// kQuarterTurn, k = 0 .. 7, satisfies t0 <= a <= t1. k runs to 7 because t1 can reach 4 pi, and the
// comparisons are exact for the angles the constructors make. Cost: O(edges). Pure.
inline Box2 ring_box(const Ring& ring) {
  Box2 box;
  if (ring.edges.empty()) {
    return box;
  }
  Point2 lo = ring.edges[0].start;
  Point2 hi = lo;
  const auto take_in = [&](Point2 p) {
    if (p.x < lo.x) {
      lo.x = p.x;
    }
    if (p.y < lo.y) {
      lo.y = p.y;
    }
    if (p.x > hi.x) {
      hi.x = p.x;
    }
    if (p.y > hi.y) {
      hi.y = p.y;
    }
  };
  for (const RingEdge& e : ring.edges) {
    take_in(e.start);
    if (!e.arc) {
      continue;
    }
    for (int k = 0; k < 8; ++k) {
      const double a = static_cast<double>(k) * kQuarterTurn;
      if (!(e.t0 <= a && a <= e.t1)) {
        continue;
      }
      Vec2 offset{e.radius, 0.0};
      if (k % 4 == 1) {
        offset = Vec2{0.0, e.radius};
      } else if (k % 4 == 2) {
        offset = Vec2{-e.radius, 0.0};
      } else if (k % 4 == 3) {
        offset = Vec2{0.0, -e.radius};
      }
      take_in(e.center + offset);
    }
  }
  box.lo = lo;
  box.hi = hi;
  return box;
}

}  // namespace cad::geom
