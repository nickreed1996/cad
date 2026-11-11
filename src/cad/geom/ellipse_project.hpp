// ellipse_project.hpp — the point of an Ellipse (T-046, "cad/geom/ellipse.hpp") closest to a given
// point: project returns its eccentric angle t in [0, 2pi) and closest_point returns the point.
// Needed to measure how far a point is from an elliptical edge (the rim of a hole drilled at an angle
// into a flat face) and by the B-rep checker's geometric checks (M3). ellipse.hpp holds evaluation
// and derivatives only, because this projection needs an iterative root finder.
//
// Method: D. Eberly, "Distance from a Point to an Ellipse, an Ellipsoid, or a Hyperellipsoid",
// Geometric Tools, 2013. The query is reflected into the first quadrant of the ellipse's frame, the
// closest point there is found by bisection on a monotone function of one variable, and the result is
// reflected back.
//
// First-quadrant reduction. With uv = project(e.frame, q), u = uv[0] and v = uv[1], the query enters
// the computation through y0 = std::fabs(u) and y1 = std::fabs(v). The ellipse is symmetric in both
// frame axes, so mirroring a point of it into the query's quadrant keeps it on the ellipse and cannot
// increase its distance to the query; a closest point therefore lies in the same quadrant as the
// query, and only the first-quadrant magnitudes have to be searched.
//
// The meaning of s. Let a = e.major, b = e.minor, r0 = (a / b) * (a / b), and scale the query to the
// unit circle with z0 = y0 / a and z1 = y1 / b. A first-quadrant point (x0, x1) of the ellipse whose
// offset from the query is perpendicular to the ellipse there has (x0 / a, x1 / b) equal to
//   (r0 z0 / (s + r0), z1 / (s + 1))
// for a single parameter s > -1, so x0 = r0 y0 / (s + r0) and x1 = y1 / (s + 1). G(s) is the left
// side of the ellipse equation at that point minus one:
//   G(s) = (r0 z0 / (s + r0))^2 + (z1 / (s + 1))^2 - 1 = (x0 / a)^2 + (x1 / b)^2 - 1,
// so G(s) = 0 is the statement that the point lies on the ellipse, and detail::ellipse_root finds
// such an s. At that s the offset works out to (y0 - x0, y1 - x1) = s (x0 / r0, x1), which is a
// multiple of the normal direction (x0 / (a * a), x1 / (b * b)) because r0 = (a / b)^2 — the
// first-order condition for the closest point.
//
// Special cases, all taken before or instead of the root search:
//   - y0 and y1 both > 0 and z0^2 + z1^2 - 1 exactly 0: the query is on the ellipse and is its own
//     closest point, so x0 = y0 and x1 = y1.
//   - y0 == 0 (query on the minor axis, u == 0): the near minor vertex (0, b).
//   - y1 == 0 (query on the major axis): when a y0 < a^2 - b^2 the closest point has
//     x0 = a xde0 and x1 = b sqrt(1 - xde0 xde0) with xde0 = a y0 / (a^2 - b^2), i.e.
//     cos t = a y0 / (a^2 - b^2); otherwise it is the vertex (a, 0). This branch covers the centre,
//     where y0 == 0 gives xde0 = 0 and hence (0, b).
//   - a == b, a circle, which make_ellipse allows: every branch reduces to the polar angle of the
//     query, and a query at the centre gives t = 0.
//
// Which of two equally close points is returned. The signs of the query's coordinates are copied onto
// the first-quadrant answer, and a coordinate equal to zero is not less than zero, so a zero keeps the
// positive side. A query on the major axis inside the evolute, where a |u| < a^2 - b^2, has two
// equally close points and gets the one with v > 0 (t in (0, pi)); the centre of a non-circular
// ellipse gets the minor vertex t = pi/2; a query with u == 0 keeps x0 = 0.
//
// Reproducibility (docs/decisions/D-004). The reduction, the special cases and detail::ellipse_root
// use only std::fabs, std::sqrt, std::fmax and + - * /, so they are bit-identical in every build. The
// final angle comes from std::atan2, which is from the platform's C library, so project agrees across
// platforms within a tolerance, not bit for bit. The bisection ends when its midpoint is no longer
// strictly between the ends of the interval, or when G is exactly 0 at a midpoint: no tolerance is
// involved, and the iteration cap only bounds a loop that would otherwise have stopped by itself.
//
// Preconditions: e as make_ellipse builds it (a >= b > 0, both finite) with an orthonormal frame, and
// q finite. A NaN coordinate of q makes both u and v NaN (each is a dot product with all three
// coordinates of q - origin). Every comparison with 0.0 then fails: the major-axis branch is taken,
// numer0 < denom0 is false, no sign is flipped, and project returns 0 (the vertex (a, 0)), not NaN.
// No error bounds are proven here.
#pragma once

#include <array>
#include <cmath>

#include "cad/geom/circle.hpp"
#include "cad/geom/ellipse.hpp"
#include "cad/geom/plane.hpp"

namespace cad::geom {

namespace detail {

// The root s > -1 of (r0 z0 / (s + r0))^2 + (z1 / (s + 1))^2 - 1 = 0, found by bisection, for the
// first-quadrant projection of a query with y0 > 0 and y1 > 0: r0 = (a / b)^2 >= 1, z0 = y0 / a > 0
// and z1 = y1 / b > 0 are the scaled query, and g = z0^2 + z1^2 - 1 says whether the query is outside
// (g > 0), inside (g < 0) or on (g == 0) the ellipse. The interval starts at s0 = z1 - 1, where the
// second ratio is 1, and at s1 = 0 when g < 0 (where the function equals g) or, for a query outside,
// at s1 = m sqrt(p^2 + q^2) - 1 with m = std::fmax(n0, z1), p = n0 / m and q = z1 / m, where n0 = r0 z0.
// The function is >= 0 at s0 and <= 0 at s1, and each step keeps the sign at both ends. The loop stops
// on its own once the midpoint is no longer strictly between the ends, or on an exact zero; the cap is
// above the number of halvings any pair of doubles takes to close.
inline double ellipse_root(double r0, double z0, double z1, double g) noexcept {
  const double n0 = r0 * z0;
  double s0 = z1 - 1.0;
  double s1 = 0.0;
  if (!(g < 0.0)) {
    const double m = std::fmax(n0, z1);
    const double p = n0 / m;
    const double q = z1 / m;
    s1 = m * std::sqrt(p * p + q * q) - 1.0;
  }
  double s = 0.0;
  for (int i = 0; i < 2200; ++i) {
    s = 0.5 * (s0 + s1);
    if (!(s0 < s && s < s1)) break;  // the interval cannot shrink further
    const double ratio0 = n0 / (s + r0);
    const double ratio1 = z1 / (s + 1.0);
    const double gs = ratio0 * ratio0 + ratio1 * ratio1 - 1.0;
    if (gs > 0.0) s0 = s;
    else if (gs < 0.0) s1 = s;
    else break;
  }
  return s;
}

}  // namespace detail

// The eccentric angle t in [0, 2pi) of the point of e closest to q, in the length unit of e's frame.
// q's height above the plane is ignored: the closest point of the ellipse to q is the one closest to
// q's foot in the plane. The query is reflected into the first quadrant, the point there is found from
// the root of detail::ellipse_root (or from one of the special cases in this file's header comment),
// and the query's signs are put back before std::atan2 gives the angle. The operations run in the
// order given in the body. Precondition: e as make_ellipse builds it (a >= b > 0, finite) with an
// orthonormal frame, and q finite.
inline double project(const Ellipse& e, Point3 q) noexcept {
  const double a = e.major;
  const double b = e.minor;
  const std::array<double, 2> uv = project(e.frame, q);
  const double u = uv[0];
  const double v = uv[1];
  const double y0 = std::fabs(u);
  const double y1 = std::fabs(v);
  double x0 = 0.0;
  double x1 = 0.0;
  if (y1 > 0.0) {
    if (y0 > 0.0) {
      const double z0 = y0 / a;
      const double z1 = y1 / b;
      const double g = z0 * z0 + z1 * z1 - 1.0;
      if (g > 0.0 || g < 0.0) {  // not on the ellipse
        const double r0 = (a / b) * (a / b);
        const double s = detail::ellipse_root(r0, z0, z1, g);
        x0 = r0 * y0 / (s + r0);
        x1 = y1 / (s + 1.0);
      } else {  // q is on the ellipse
        x0 = y0;
        x1 = y1;
      }
    } else {  // on the minor axis
      x0 = 0.0;
      x1 = b;
    }
  } else {  // on the major axis
    const double numer0 = a * y0;
    const double denom0 = a * a - b * b;
    if (numer0 < denom0) {
      const double xde0 = numer0 / denom0;
      x0 = a * xde0;
      x1 = b * std::sqrt(1.0 - xde0 * xde0);
    } else {
      x0 = a;
      x1 = 0.0;
    }
  }
  if (u < 0.0) x0 = -x0;
  if (v < 0.0) x1 = -x1;
  double t = std::atan2(x1 / b, x0 / a);
  if (t < 0.0) t = t + kTwoPi;
  if (!(t < kTwoPi)) t = 0.0;
  return t;
}

// The point of the ellipse closest to q: point_at(e, project(e, q)). The height of q above the plane
// is ignored, and which of two equally close points is chosen is the rule in this file's header
// comment. Precondition: as for project.
inline Point3 closest_point(const Ellipse& e, Point3 q) noexcept {
  return point_at(e, project(e, q));
}

}  // namespace cad::geom
