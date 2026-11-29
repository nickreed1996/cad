// meet2.hpp — where a segment meets a circle, and where two circles meet, in the sketch plane.
//
// D-056 point 3: the crossing test of a sketch ring made of lines and arcs asks where the ring's
// edges meet. An arc is a piece of a circle, so this file solves for the whole circle and the caller
// keeps the points that lie on the arc (geom/arc_extent.hpp's on_arc). Nothing uses it yet.
//
// Why a tolerance rather than exact signs: a line tangent to an arc (a slot's straight side) touches
// it at one point, and in floating point the computed distance from the center lands a little either
// side of the radius. Within tol is one touching point; that is what "tangent" means to the caller.
// A tangent's point is the foot of the perpendicular (segment_circle) or the point on the line of
// centers (circle_circle), so it is one point, not two nearly equal ones.
//
// The order of the points is fixed — along the segment for segment_circle, left of c0->c1 first for
// circle_circle — so a given input always gives the same answer in the same order (D-004). The
// formulas use only + - * / and std::sqrt, std::fabs, so results are bit-identical for the same input
// and build; the comparisons against tol are what make the count, not the arithmetic.
//
// Cost: constant time, a handful of flops and at most three square roots, no allocation. All inputs
// are in one sketch plane's length units. Thread safety: both functions are pure.
#pragma once

#include <array>
#include <cmath>
#include <cstddef>

#include "cad/math/point2.hpp"

namespace cad::geom {

// Up to two meeting points, and for two circles whether they are one circle.
struct Meet2 {
  std::size_t count = 0;                    // how many of p are set: 0, 1 or 2
  std::array<cad::math::Point2, 2> p{};     // the points, in the order said below
  bool same_circle = false;                 // circle_circle only
};

// The points of the segment a->b that lie on the circle (c, r), within tol.
//
// a, b: the segment's ends, in sketch coordinates; c: the circle's center; r > 0: its radius; tol > 0:
// the distance within which the segment counts as touching the circle, in the same length units.
// Returns the meeting points in order along the segment (increasing parameter from a to b).
//
// Steps: the parameter t of the foot of the perpendicular from c onto the line a->b, then the distance
// d from c to that foot. Farther than r + tol: no point. Within tol of the radius (d >= r - tol): the
// foot itself, one point, if it lies on the segment. Otherwise the two half-chord offsets
// sqrt(r*r - d*d) / L, kept only when on the segment — a parameter s is on it when
// s * L >= -tol && (s - 1.0) * L <= tol, so a meeting point up to tol beyond an end still counts.
//
// Edge cases: a default Meet2 (count 0) if any coordinate of a, b, c or r or tol is not finite, if
// r <= 0 or tol <= 0, or if a and b coincide (zero-length segment). count is never more than 2.
inline Meet2 segment_circle(cad::math::Point2 a, cad::math::Point2 b, cad::math::Point2 c, double r,
                            double tol) {
  Meet2 out;
  if (!std::isfinite(a.x) || !std::isfinite(a.y) || !std::isfinite(b.x) || !std::isfinite(b.y) ||
      !std::isfinite(c.x) || !std::isfinite(c.y) || !std::isfinite(r) || !std::isfinite(tol))
    return out;
  if (!(r > 0.0) || !(tol > 0.0)) return out;

  const double dx = b.x - a.x;
  const double dy = b.y - a.y;
  const double L2 = dx * dx + dy * dy;
  if (!(L2 > 0.0)) return out;

  const double t = ((c.x - a.x) * dx + (c.y - a.y) * dy) / L2;
  const double fx = a.x + t * dx;
  const double fy = a.y + t * dy;
  const double ex = c.x - fx;
  const double ey = c.y - fy;
  const double d = std::sqrt(ex * ex + ey * ey);

  if (d > r + tol) return out;

  const double L = std::sqrt(L2);
  const auto on_segment = [L, tol](double s) { return s * L >= -tol && (s - 1.0) * L <= tol; };

  if (d >= r - tol) {
    if (on_segment(t)) out.p[out.count++] = {fx, fy};
    return out;
  }

  const double h = std::sqrt(r * r - d * d) / L;
  for (const double s : {t - h, t + h}) {
    if (on_segment(s)) out.p[out.count++] = {a.x + s * dx, a.y + s * dy};
  }
  return out;
}

// The points that lie on both circles (c0, r0) and (c1, r1), within tol.
//
// c0, c1: the centers; r0, r1 > 0: the radii; tol > 0: how close counts as touching, in the circles'
// length units. Returns the meeting points with the point on the left of the direction c0->c1 first,
// so the same input always gives the same order (D-004).
//
// Steps: D, the distance between the centers. Same center within tol (D <= tol): count 0, and
// same_circle says whether the radii are equal within tol — two circles with one center meet
// everywhere (one circle, so the caller must check its arcs for overlap) or nowhere. Otherwise the
// standard reduction to the line of centers: a = (D*D + r0*r0 - r1*r1) / (2*D) along the unit vector
// (ux, uy) from c0 to c1 gives the foot (mx, my) of the chord, whose half-length is
// h = sqrt(r0*r0 - a*a); the two points are that foot offset by +-h along the perpendicular.
//
// Edge cases: a default Meet2 (count 0) if any coordinate or r0, r1, tol is not finite, or if any of
// r0, r1, tol is <= 0. count 0 when the circles are apart (D > r0 + r1 + tol) or one is inside the
// other (D < |r0 - r1| - tol). Outer or inner tangent within tol gives the one point (mx, my), not
// two nearly equal ones.
inline Meet2 circle_circle(cad::math::Point2 c0, double r0, cad::math::Point2 c1, double r1,
                           double tol) {
  Meet2 out;
  if (!std::isfinite(c0.x) || !std::isfinite(c0.y) || !std::isfinite(c1.x) || !std::isfinite(c1.y) ||
      !std::isfinite(r0) || !std::isfinite(r1) || !std::isfinite(tol))
    return out;
  if (!(r0 > 0.0) || !(r1 > 0.0) || !(tol > 0.0)) return out;

  const double dx = c1.x - c0.x;
  const double dy = c1.y - c0.y;
  const double D = std::sqrt(dx * dx + dy * dy);

  if (D <= tol) {
    out.same_circle = (std::fabs(r0 - r1) <= tol);
    return out;
  }
  if (D > r0 + r1 + tol || D < std::fabs(r0 - r1) - tol) return out;

  const double a = (D * D + r0 * r0 - r1 * r1) / (2.0 * D);
  const double ux = dx / D;
  const double uy = dy / D;
  const double mx = c0.x + a * ux;
  const double my = c0.y + a * uy;

  if (std::fabs(D - (r0 + r1)) <= tol || std::fabs(D - std::fabs(r0 - r1)) <= tol) {
    out.p[out.count++] = {mx, my};
    return out;
  }

  const double h2 = r0 * r0 - a * a;
  const double h = h2 > 0.0 ? std::sqrt(h2) : 0.0;
  out.p[0] = {mx - h * uy, my + h * ux};
  out.p[1] = {mx + h * uy, my - h * ux};
  out.count = 2;
  return out;
}

}  // namespace cad::geom
