// circle.hpp — Circle: a circle in 3D, the curve of every hole edge, fillet edge and turned profile
// (SPEC.md §13: evaluation, derivatives, projection). A circle is carried by a Plane (see
// "cad/geom/plane.hpp"): its centre is the frame origin and its parameter t is the angle in radians
// measured from the frame's x_dir toward its y_dir, counter-clockwise seen from the side
// frame.normal points to. project is the only function here that returns an angle, and it returns
// one in [0, 2pi); the t argument of the other functions is unbounded.
//
// Tolerances. min_radius in make_circle and min_distance in project and closest_point are the
// caller's tolerance and both are strict: a value equal to the tolerance is rejected. This header
// keeps no epsilon of its own (AGENTS.md rule 4). make_circle returns std::nullopt when the radius
// is not finite or not greater than min_radius. project and closest_point return std::nullopt when
// the distance from q to the axis — the line through the frame origin along frame.normal — is not
// greater than min_distance, which is the case on the axis itself, where every point of the circle
// is equally close.
//
// Reproducibility. std::sin, std::cos and std::atan2 come from the platform's C library and may
// differ in the last bit between C libraries, so results that depend on them agree across platforms
// within a tolerance, not bit for bit (docs/decisions/D-004). Everything else follows the fixed
// order written in the comment above each function.
#pragma once

#include <array>
#include <cmath>
#include <numbers>
#include <optional>

#include "cad/geom/plane.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"

namespace cad::geom {

using cad::math::Point3;
using cad::math::Vec3;

// A circle of the given radius in frame's plane, centred at frame.origin. Parameter t is the angle
// in radians from frame.x_dir toward frame.y_dir (counter-clockwise seen from the side frame.normal
// points to). The default is the unit circle in the XY plane. The struct holds a Plane and a double,
// so it stays trivially copyable; nothing here re-normalizes a frame handed to it.
struct Circle {
  Plane frame;
  double radius = 1.0;
};

// 2 * pi as a double: 2.0 * std::numbers::pi.
inline constexpr double kTwoPi = 2.0 * std::numbers::pi;

// A circle of the given radius in the plane frame, centred at frame.origin, which is used as given.
// radius and min_radius are in the length unit of the frame; min_radius >= 0 is the caller's
// tolerance and is strict, so a radius equal to min_radius is rejected. Returns std::nullopt unless
// radius > min_radius and radius is finite — infinity and NaN are not finite, and a negative radius
// never passes.
inline std::optional<Circle> make_circle(const Plane& frame, double radius,
                                         double min_radius) noexcept {
  if (!std::isfinite(radius) || !(radius > min_radius)) return std::nullopt;
  return Circle{frame, radius};
}

// The point of the circle at angle t, in radians: point_at(c.frame, c.radius * std::cos(t),
// c.radius * std::sin(t)), so the frame's (u, v) come from the radius times cosine and sine in that
// order. t is unbounded; two angles 2 * pi apart give the same point up to rounding.
inline Point3 point_at(const Circle& c, double t) noexcept {
  return point_at(c.frame, c.radius * std::cos(t), c.radius * std::sin(t));
}

// First derivative at t, the direction of travel along the circle:
// (x_dir * (-r * sin t)) + (y_dir * (r * cos t)), with r = c.radius; each product is a Vec3 times a
// double, summed in that order. It is tangent to the circle and perpendicular to the radius.
inline Vec3 derivative(const Circle& c, double t) noexcept {
  const double r = c.radius;
  return (c.frame.x_dir * (-r * std::sin(t))) + (c.frame.y_dir * (r * std::cos(t)));
}

// Second derivative at t: (x_dir * (-r * cos t)) + (y_dir * (-r * sin t)), with r = c.radius and the
// same order of operations as derivative. It is the negation of the offset from the frame origin to
// point_at(c, t), so it points from the circle back at the centre.
inline Vec3 second_derivative(const Circle& c, double t) noexcept {
  const double r = c.radius;
  return (c.frame.x_dir * (-r * std::cos(t))) + (c.frame.y_dir * (-r * std::sin(t)));
}

// The angle in [0, 2pi) of the point of the circle closest to q, following exactly:
// uv = project(c.frame, q); rho = std::sqrt(u * u + v * v), the distance from q to the axis;
// t = std::atan2(v, u) in [-pi, pi], mapped to [0, 2pi) by adding 2 * pi to a negative angle, and a
// t that rounded up to kTwoPi becomes 0. The height of q above the plane is ignored. min_distance
// >= 0 is the caller's tolerance and is strict: returns std::nullopt when rho <= min_distance, which
// covers a point on the axis, where every point of the circle is equally close, and a coordinate of
// q that is not a number.
inline std::optional<double> project(const Circle& c, Point3 q, double min_distance) noexcept {
  const std::array<double, 2> uv = project(c.frame, q);
  const double u = uv[0];
  const double v = uv[1];
  const double rho = std::sqrt(u * u + v * v);
  if (!(rho > min_distance)) return std::nullopt;
  double t = std::atan2(v, u);
  if (t < 0.0) t = t + kTwoPi;
  if (!(t < kTwoPi)) t = 0.0;
  return t;
}

// The point of the circle closest to q: point_at(c, *project(c, q, min_distance)), or std::nullopt
// when project gives std::nullopt. min_distance is the caller's tolerance, passed on unchanged.
inline std::optional<Point3> closest_point(const Circle& c, Point3 q,
                                           double min_distance) noexcept {
  const std::optional<double> t = project(c, q, min_distance);
  if (!t) return std::nullopt;
  return point_at(c, *t);
}

}  // namespace cad::geom
