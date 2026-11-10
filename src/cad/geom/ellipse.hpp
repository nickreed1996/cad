// ellipse.hpp — Ellipse: an ellipse in 3D, the curve where a plane cuts a cylinder at an angle
// (SPEC.md §13: curves with evaluation and derivatives). The shapes it describes are the edge of a
// hole drilled at an angle into a flat face and the outline of an inclined cut through a shaft.
//
// Like Circle (T-034, see "cad/geom/circle.hpp") an ellipse is carried by a Plane: its centre is
// frame.origin, its semi-major axis a lies along frame.x_dir and its semi-minor axis b along
// frame.y_dir. The parameter t is the eccentric angle in radians, measured from frame.x_dir toward
// frame.y_dir; it is not the polar angle of the point around the centre, except at multiples of
// pi/2, where the two agree.
//
// This header is evaluation and derivatives only. The projection of a point onto an ellipse (the
// closest point) needs an iterative root finder and is a later task, so it is not here.
//
// Tolerances. min_radius in make_ellipse is the caller's tolerance and is strict: a semi-axis equal
// to it is rejected. This header keeps no epsilon of its own (AGENTS.md rule 4). make_ellipse
// returns std::nullopt — the ellipse cannot be built — unless both semi-axes are finite, minor is
// greater than min_radius and major is at least minor; minor greater than major is not an ellipse in
// this parameterization, and major == minor, a circle, is allowed.
//
// Reproducibility. std::sin and std::cos come from the platform's C library and may differ in the
// last bit between C libraries, so results that depend on them agree across platforms within a
// tolerance, not bit for bit (docs/decisions/D-004). Everything else follows the fixed order written
// in the comment above each function. No error bounds are proven here.
#pragma once

#include <array>
#include <cmath>
#include <optional>

#include "cad/geom/plane.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"

namespace cad::geom {

using cad::math::Point3;
using cad::math::Vec3;

// An ellipse in frame's plane, centred at frame.origin, with semi-major axis `major` along
// frame.x_dir and semi-minor axis `minor` along frame.y_dir. Parameter t is the eccentric angle in
// radians from frame.x_dir toward frame.y_dir (not the polar angle of the point, except at multiples
// of pi/2). The default has major 2 and minor 1 in the XY plane. The struct holds a Plane and two
// doubles, so it stays trivially copyable; nothing here re-normalizes a frame handed to it.
struct Ellipse {
  Plane frame;
  double major = 2.0;
  double minor = 1.0;
};

// An ellipse with semi-axes major and minor in the plane frame, centred at frame.origin, which is
// used as given. Both semi-axes are in the length unit of the frame; min_radius >= 0 is the caller's
// tolerance and is strict, so a minor equal to min_radius is rejected. Returns std::nullopt unless
// both are finite, minor > min_radius and major >= minor — infinity and NaN are not finite, and a
// negative minor never passes. major == minor is allowed and gives a circle.
inline std::optional<Ellipse> make_ellipse(const Plane& frame, double major, double minor,
                                           double min_radius) noexcept {
  if (!std::isfinite(major) || !std::isfinite(minor)) return std::nullopt;
  if (!(minor > min_radius)) return std::nullopt;
  if (!(major >= minor)) return std::nullopt;
  return Ellipse{frame, major, minor};
}

// The point of the ellipse at eccentric angle t, in radians:
// point_at(e.frame, a * std::cos(t), b * std::sin(t)), where a = e.major and b = e.minor, so the
// frame's (u, v) come from the semi-axes times cosine and sine in that order. t is unbounded; two
// angles 2 * pi apart give the same point up to rounding.
inline Point3 point_at(const Ellipse& e, double t) noexcept {
  return point_at(e.frame, e.major * std::cos(t), e.minor * std::sin(t));
}

// First derivative at t, the direction of travel along the ellipse:
// (x_dir * (-a * sin t)) + (y_dir * (b * cos t)), with a = e.major and b = e.minor; each product is
// a Vec3 times a double, summed in that order. It is tangent to the ellipse and lies in the plane.
inline Vec3 derivative(const Ellipse& e, double t) noexcept {
  return (e.frame.x_dir * (-e.major * std::sin(t))) + (e.frame.y_dir * (e.minor * std::cos(t)));
}

// Second derivative at t: (x_dir * (-a * cos t)) + (y_dir * (-b * sin t)), with a = e.major,
// b = e.minor and the same order of operations as derivative. It is the negation of the offset from
// the frame origin to point_at(e, t), so it points from the ellipse back at the centre.
inline Vec3 second_derivative(const Ellipse& e, double t) noexcept {
  return (e.frame.x_dir * (-e.major * std::cos(t))) + (e.frame.y_dir * (-e.minor * std::sin(t)));
}

// The two foci, along the major axis at distance c from the centre, with
// c = std::sqrt((a - b) * (a + b)) — the factored form of a^2 - b^2 keeps its digits when the
// ellipse is nearly a circle — and a = e.major, b = e.minor. Returns
// {e.frame.origin - e.frame.x_dir * c, e.frame.origin + e.frame.x_dir * c}. For a circle (a == b)
// c is zero and both are the centre.
inline std::array<Point3, 2> foci(const Ellipse& e) noexcept {
  const double c = std::sqrt((e.major - e.minor) * (e.major + e.minor));
  return {e.frame.origin - e.frame.x_dir * c, e.frame.origin + e.frame.x_dir * c};
}

}  // namespace cad::geom
