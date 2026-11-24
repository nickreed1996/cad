// cad/geom/arc_extent.hpp — how far an arc of a circle reaches along a direction, and its
// axis-aligned box.
//
// The placement check of a recess bounds every circle edge of a face by the box of its WHOLE
// circle. That was harmless while circle edges were holes and pocket corners, but a plate with
// rounded outer corners (extrude with corner_radius) has a quarter arc at each corner, and the
// whole circle's box reaches a full diameter into the plate: a hole near a rounded corner is
// refused although it is nowhere near the arc. This file gives the extent of the arc itself.
//
// Example: circle center (6, 6, 0), radius 6, in the XY plane, the arc from angle pi to 3 pi / 2.
// arc_extent(c, pi, 3 pi / 2, +X) gives {0, 6}; the whole circle would give {0, 12}.
//
// Method: along a direction dir the arc is f(s) = base + a cos s + b sin s, with
// base = dot(origin, dir), a = radius * dot(x_dir, dir), b = radius * dot(y_dir, dir). The only
// extremes of f are at atan2(b, a) (the maximum, base + sqrt(a*a + b*b)) and half a turn from it
// (the minimum, base - that amplitude). The extent is therefore the two ends of the range plus
// whichever of the two extremes lies on the arc.
//
// kArcPad is how far an angle may lie just outside the range and still count as on the arc, so an
// extreme sitting at an end of the arc is included despite rounding in the comparison; it only
// ever widens the result. A range of a full turn or more is the whole circle, and a range that
// cannot be read (a backwards range, or a non-finite input) is read as "every angle" and also
// gives the whole circle.
//
// std::atan2, std::cos and std::sin come from the platform's C library, so results agree between
// builds only within a tolerance (D-004). Callers use this for a conservative box, never for an
// exact comparison.

#pragma once

#include <cmath>
#include <numbers>

#include "cad/geom/circle.hpp"
#include "cad/math/box3.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"

namespace cad::geom {

// How far, in radians, an angle may lie outside an arc's range and still count as on it. Makes
// the extent err on the wide side when an extreme sits at an end of the arc.
inline constexpr double kArcPad = 1e-9;

// The least and the greatest value of a quantity over an arc.
struct Extent {
  double lo = 0.0;
  double hi = 0.0;
};

// True when the angle s lies on the arc from t0 to t1 (radians, t1 >= t0), give or take kArcPad;
// angles a whole number of turns apart are the same angle. A non-finite s, t0 or t1, a backwards
// range and a range of a full turn or more all give true: the wide answer.
inline bool on_arc(double s, double t0, double t1) noexcept {
  if (!std::isfinite(s) || !std::isfinite(t0) || !std::isfinite(t1))
    return true;
  const double w = t1 - t0;
  if (!(w >= 0.0) || !(w < kTwoPi))
    return true;
  double d = std::fmod(s - t0, kTwoPi);
  if (d < 0.0)
    d = d + kTwoPi;
  return d <= w + kArcPad || d >= kTwoPi - kArcPad;
}

// The least and greatest value of dot(P, dir) over the points P of circle c from angle t0 to t1,
// P taken as the vector from the world origin. dir need not be a unit vector. An arc across whose
// plane dir points does not move along dir, and the answer is then just the two ends.
inline Extent arc_extent(const Circle& c, double t0, double t1, cad::math::Vec3 dir) noexcept {
  const double base = c.frame.origin.x * dir.x + c.frame.origin.y * dir.y +
                      c.frame.origin.z * dir.z;
  const double a = c.radius * dot(c.frame.x_dir, dir);
  const double b = c.radius * dot(c.frame.y_dir, dir);
  const double f0 = base + a * std::cos(t0) + b * std::sin(t0);
  const double f1 = base + a * std::cos(t1) + b * std::sin(t1);
  double lo = (f0 < f1) ? f0 : f1;
  double hi = (f0 < f1) ? f1 : f0;
  const double amp = std::sqrt(a * a + b * b);
  if (!(amp > 0.0))
    return {lo, hi};
  const double top = std::atan2(b, a);
  if (on_arc(top, t0, t1))
    hi = base + amp;
  if (on_arc(top + std::numbers::pi, t0, t1))
    lo = base - amp;
  return {lo, hi};
}

// The axis-aligned box of the arc of circle c from angle t0 to t1: arc_extent along +X, +Y and
// +Z. A degenerate or unreadable arc gives the box of the whole circle.
inline cad::math::Box3 arc_box(const Circle& c, double t0, double t1) noexcept {
  const Extent x = arc_extent(c, t0, t1, cad::math::Vec3{1.0, 0.0, 0.0});
  const Extent y = arc_extent(c, t0, t1, cad::math::Vec3{0.0, 1.0, 0.0});
  const Extent z = arc_extent(c, t0, t1, cad::math::Vec3{0.0, 0.0, 1.0});
  return cad::math::Box3{cad::math::Point3{x.lo, y.lo, z.lo},
                         cad::math::Point3{x.hi, y.hi, z.hi}};
}

}  // namespace cad::geom
