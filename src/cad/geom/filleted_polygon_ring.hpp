// filleted_polygon_ring.hpp — the ring of a polygon whose every corner, reflex ones included, is
// rounded with one radius.
//
// What it is for. `rounded_polygon_ring` rounds only the corners that turn anticlockwise, which is
// right for a pocket: a corner that turns the other way (a reflex one) is an outside corner of the
// material left standing, and a round cutter passes round it sharply. An OUTLINE — the profile of an
// extrude or a contour — is different: D-020 rounds every corner, because a reflex corner is an inside
// corner of the material the outline bounds and a cutter cannot leave it sharp. This is that ring.
//
//     filleted_polygon_ring({(0,0), (30,0), (30,10), (10,10), (10,30), (0,30)}, 2)
//     // 12 edges: arc, line, arc, line, .. The arc at the reflex corner (10,10) runs clockwise from
//     // (12,10) to (10,12) about (12,12), with t0 = 3 pi / 2 and t1 = pi.
//
// Edge order, which later tasks name faces from: for corner i = 0, 1, .., n-1 in order, the corner's
// arc and then the straight side that leaves corner i toward corner i+1. There are always 2 n edges,
// every corner contributes both, and the last side closes back onto the first arc's start.
//
// Corner geometry, for corner v between its neighbours p (arriving) and q (leaving), with u1 and u2 the
// unit vectors from v toward p and q, c = u1 . u2 and s = u2 x u1 (the cosine and sine of the corner's
// angle; s > 0 for a convex corner, s < 0 for a reflex one — polygon_ring has already turned the list
// anticlockwise and rejects a corner that does not turn, so s is never 0), and sa = |s|:
//   t = r * (1 + c) / sa   the distance from the corner to each tangent point: the circle of radius r
//                          tangent to both sides touches at r / tan(theta / 2), and
//                          (1 + cos theta) / sin theta is that half-angle tangent written as a ratio.
//                          The same formula gives both a convex and a reflex corner's t.
//   a = v + t * u1         the arc's start, on the arriving side; b = v + t * u2, its end.
//   center = convex: a + r * (u1.y, -u1.x)
//            reflex:  a - r * (u1.y, -u1.x)
//                          a offset by r perpendicular to the arriving side, on the side the arc bends.
//                          A reflex arc bends toward the notch, away from the material, so its center
//                          is on the other side of that side than a convex arc's.
//   t0 = atan2(a - center) folded into [0, 2 pi), sweep = atan2(sa, -c),
//   t1 = convex: t0 + sweep     reflex: t0 - sweep.
//
// A reflex arc is written clockwise: t1 < t0, and t1 is deliberately not folded into [0, 2 pi) either,
// so it may come out negative (t0 is small at a reflex corner whose start angle sits just past the +X
// axis of its center). That breaks any reader that takes an arc as the anticlockwise run from t0 to t1,
// which includes the recess code that consumes ring2's rings: only readers written for t1 < t0 may be
// given this ring. `ring_area` in ring2.hpp is one such reader already, unchanged: its per-arc term is
// 0.5 * r * r * (th - sin th) with th = t1 - t0, so a clockwise arc contributes a negative segment and
// takes the notch out of the area the shoelace sum over the start points left in.
//
// A side must keep some length: the tangent points of its two end corners must stay distinct, and this
// representation holds no zero-length edge, so a side where they meet or cross is too_round. Reflex
// corners count like convex ones. Because the test is written !(t[i] + t[j] < len), a tangent length
// that is infinite or NaN is too_round too.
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

// The polygon through pts with EVERY corner rounded with radius r, as a ring of arcs and lines.
// pts are the polygon's corners in the sketch plane's units, in either winding (polygon_ring turns a
// clockwise list); r is a radius in the same units. The checks, in order, each ending the call:
// polygon_ring's errors for pts (too_few, bad_point, degenerate, crossing) are returned unchanged;
// then bad_radius unless r is finite and > 0; then too_round unless every side keeps a positive length
// between the tangent points of its two end corners, a reflex corner counting like a convex one. On
// success the ring holds the arcs and sides in the order given in the file header — 2 n edges, an arc
// and then a line per corner, a reflex corner's arc written clockwise with t1 < t0 — and on failure it
// has no edges. Cost: O(n) after polygon_ring's O(n^2). Pure.
inline RingResult filleted_polygon_ring(std::span<const cad::math::Point2> pts, double r) {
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

  // One corner: whether it turns anticlockwise, its tangent length, its arc and the start of the side
  // it leaves.
  struct Corner {
    bool convex = false;
    double t = 0.0;
    RingEdge arc{};
    Point2 b{};
  };
  std::vector<Corner> cs(n);

  // Step 3: classify and round every corner, convex or reflex.
  for (std::size_t i = 0; i < n; ++i) {
    const Point2 p = base.ring.edges[(i + n - 1) % n].start;
    const Point2 v = base.ring.edges[i].start;
    const Point2 q = base.ring.edges[(i + 1) % n].start;
    const double l1 = std::sqrt((p.x - v.x) * (p.x - v.x) + (p.y - v.y) * (p.y - v.y));
    const double l2 = std::sqrt((q.x - v.x) * (q.x - v.x) + (q.y - v.y) * (q.y - v.y));
    const Point2 u1{(p.x - v.x) / l1, (p.y - v.y) / l1};
    const Point2 u2{(q.x - v.x) / l2, (q.y - v.y) / l2};
    const double c = u1.x * u2.x + u1.y * u2.y;
    const double s = u2.x * u1.y - u2.y * u1.x;
    const double sa = s > 0.0 ? s : -s;
    Corner& ci = cs[i];
    ci.convex = s > 0.0;
    ci.t = r * (1.0 + c) / sa;
    const Point2 a{v.x + ci.t * u1.x, v.y + ci.t * u1.y};
    ci.b = {v.x + ci.t * u2.x, v.y + ci.t * u2.y};
    const Point2 center{ci.convex ? a.x + r * u1.y : a.x - r * u1.y,
                        ci.convex ? a.y - r * u1.x : a.y + r * u1.x};
    double t0 = std::atan2(a.y - center.y, a.x - center.x);
    if (t0 < 0.0) {
      t0 = t0 + 2.0 * std::numbers::pi;
    }
    if (!(t0 < 2.0 * std::numbers::pi)) {
      t0 = 0.0;
    }
    const double sweep = std::atan2(sa, -c);
    ci.arc = RingEdge{true, a, center, r, t0, ci.convex ? t0 + sweep : t0 - sweep};
  }

  // Step 4: every side must keep some length.
  for (std::size_t i = 0; i < n; ++i) {
    const Point2 from = base.ring.edges[i].start;
    const Point2 to = base.ring.edges[(i + 1) % n].start;
    const double len = std::sqrt((to.x - from.x) * (to.x - from.x) + (to.y - from.y) * (to.y - from.y));
    if (!(cs[i].t + cs[(i + 1) % n].t < len)) {
      out.error = RingError::too_round;
      return out;
    }
  }

  // Step 5: the corner's arc, then the side that leaves it.
  out.ring.edges.reserve(2 * n);
  for (std::size_t i = 0; i < n; ++i) {
    out.ring.edges.push_back(cs[i].arc);
    out.ring.edges.push_back(RingEdge{false, cs[i].b, {}, 0.0, 0.0, 0.0});
  }
  return out;
}

}  // namespace cad::geom
