// rounded_polygon_ring.hpp — the ring of a polygon whose convex corners are rounded with one radius.
//
// What it is for. A `polygon` pocket (T-217 to T-222) is cut with a round cutter, so a sharp inside
// corner of the profile cannot be made: `cad check` fails every one of them on corner_radius. This
// profile replaces each corner that turns left (anticlockwise winding) — an inside corner of the
// pocket, because material wraps round it — by an arc of radius r tangent to both of its sides. A
// corner that turns the other way is a reflex one: an outside corner of the material left standing,
// which a cutter passes round sharply, so it is left sharp.
//
// Edge order, which later tasks name faces from: for corner i = 0, 1, .., n-1 in order, the corner's
// arc (a reflex corner contributes nothing) and then the straight side that leaves corner i toward
// corner i+1. So edge starts alternate between an arc's tangent point and a line's tangent point, and
// the last side closes back onto the first arc's start.
//
// Corner geometry, for corner v between its neighbours p (arriving) and q (leaving), with u1 and u2
// the unit vectors from v toward p and q and c and s the cosine and sine of the corner's angle
// (s = u2 x u1, positive for a convex corner):
//   t = r * (1 + c) / s   the distance from the corner to each tangent point: the circle of radius r
//                         inscribed in the corner's angle touches at r / tan(theta / 2), and
//                         (1 + cos theta) / sin theta is that half-angle tangent written as a ratio.
//   a = v + t * u1        the arc's start, on the arriving side; b = v + t * u2, its end.
//   center = a + r * (u1.y, -u1.x)
//                         a offset by r perpendicular to the arriving side, on the side the arc bends.
//   t0 = atan2(a - center) folded into [0, 2 pi), t1 = t0 + atan2(s, -c).
//
// A side must keep some length: the tangent points of its two end corners must stay distinct, and this
// representation holds no zero-length edge, so a side where they meet or cross is too_round. Because
// the test is written !(t[i] + t[j] < len), a tangent length that is infinite or NaN is too_round too.
//
// polygon_ring's errors come before the radius check: the corner list this is computed from comes out
// of polygon_ring, which turns a clockwise list anticlockwise, so the sign that says convex only means
// anything afterwards.
//
// The angles come from std::atan2 in the platform's C library, so they agree with a recomputation only
// within a tolerance (D-004). The start points are stored for exactly that reason: two neighbouring
// edges share a point (the arc's a and the following line's b are built from the same arithmetic), not
// an angle.
//
// Cost: O(n) after polygon_ring's O(n^2) crossing test. Pure: no state, safe to call from several
// threads at once.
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

// The polygon through pts with every convex corner rounded with radius r, as a ring of arcs and lines.
// pts are the polygon's corners in the sketch plane's units, in either winding (polygon_ring turns a
// clockwise list); r is a radius in the same units. The checks, in order, each ending the call:
// polygon_ring's errors for pts (too_few, bad_point, degenerate, crossing) are returned unchanged;
// then bad_radius unless r is finite and > 0; then too_round unless every side keeps a positive length
// between the tangent points of its two end corners. On success the ring holds the arcs and sides in
// the order given in the file header; on failure it has no edges. Cost: O(n) after polygon_ring's
// O(n^2). Pure.
inline RingResult rounded_polygon_ring(std::span<const cad::math::Point2> pts, double r) {
  RingResult out;
  const RingResult base = polygon_ring(pts);
  if (base.error != RingError::none) {
    return base;
  }
  if (!std::isfinite(r) || !(r > 0.0)) {
    out.error = RingError::bad_radius;
    return out;
  }
  const std::size_t n = base.ring.edges.size();

  // One corner: its tangent length, its arc (used when round) and the start of the side it leaves.
  struct Corner {
    bool round = false;
    double t = 0.0;
    RingEdge arc{};
    Point2 b{};
  };
  std::vector<Corner> cs(n);

  // Step 4: classify and round each corner.
  for (std::size_t i = 0; i < n; ++i) {
    const Point2 p = base.ring.edges[(i + n - 1) % n].start;
    const Point2 v = base.ring.edges[i].start;
    const Point2 q = base.ring.edges[(i + 1) % n].start;
    const double cr = (v.x - p.x) * (q.y - v.y) - (v.y - p.y) * (q.x - v.x);
    if (!(cr > 0.0)) {
      continue;  // reflex corner: it stays sharp, t = 0
    }
    const double l1 = std::sqrt((p.x - v.x) * (p.x - v.x) + (p.y - v.y) * (p.y - v.y));
    const double l2 = std::sqrt((q.x - v.x) * (q.x - v.x) + (q.y - v.y) * (q.y - v.y));
    const Point2 u1{(p.x - v.x) / l1, (p.y - v.y) / l1};
    const Point2 u2{(q.x - v.x) / l2, (q.y - v.y) / l2};
    const double c = u1.x * u2.x + u1.y * u2.y;
    const double s = u2.x * u1.y - u2.y * u1.x;
    Corner& ci = cs[i];
    ci.round = true;
    ci.t = r * (1.0 + c) / s;
    const Point2 a{v.x + ci.t * u1.x, v.y + ci.t * u1.y};
    ci.b = {v.x + ci.t * u2.x, v.y + ci.t * u2.y};
    const Point2 center{a.x + r * u1.y, a.y - r * u1.x};
    double t0 = std::atan2(a.y - center.y, a.x - center.x);
    if (t0 < 0.0) {
      t0 = t0 + 2.0 * std::numbers::pi;
    }
    if (!(t0 < 2.0 * std::numbers::pi)) {
      t0 = 0.0;
    }
    ci.arc = RingEdge{true, a, center, r, t0, t0 + std::atan2(s, -c)};
  }

  // Step 5: every side must keep some length.
  for (std::size_t i = 0; i < n; ++i) {
    const Point2 from = base.ring.edges[i].start;
    const Point2 to = base.ring.edges[(i + 1) % n].start;
    const double len = std::sqrt((to.x - from.x) * (to.x - from.x) + (to.y - from.y) * (to.y - from.y));
    if (!(cs[i].t + cs[(i + 1) % n].t < len)) {
      out.error = RingError::too_round;
      return out;
    }
  }

  // Step 6: the corner's arc, then the side that leaves it.
  out.ring.edges.reserve(2 * n);
  for (std::size_t i = 0; i < n; ++i) {
    const Point2 v = base.ring.edges[i].start;
    if (cs[i].round) {
      out.ring.edges.push_back(cs[i].arc);
      out.ring.edges.push_back(RingEdge{false, cs[i].b, {}, 0.0, 0.0, 0.0});
    } else {
      out.ring.edges.push_back(RingEdge{false, v, {}, 0.0, 0.0, 0.0});
    }
  }
  return out;
}

}  // namespace cad::geom
