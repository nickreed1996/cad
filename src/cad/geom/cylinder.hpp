// cylinder.hpp — Cylinder: an infinite circular cylinder, the surface of every drilled hole, bore,
// boss and turned diameter (SPEC.md §13: evaluation, derivatives, projection). Like Circle (see
// "cad/geom/circle.hpp") a cylinder is carried by a Plane (see "cad/geom/plane.hpp"): its axis is
// the line through frame.origin along frame.normal, u is the angle in radians measured from
// frame.x_dir toward frame.y_dir, and v is the signed height along frame.normal. point_at(c, u, v)
// is the ring point at angle u raised by v, so (u, v) parameterizes the surface the same way every
// other surface does, with v in the length unit of the frame and u unbounded.
//
// The normal. normal_at points radially away from the axis: (x_dir * cos u) + (y_dir * sin u). It is
// perpendicular to both partial derivatives — d/du runs around the ring and d/dv is frame.normal —
// and it does not depend on the radius.
//
// Tolerances. min_radius in make_cylinder and min_distance in project and closest_point are the
// caller's tolerance and both are strict: a value equal to the tolerance is rejected. This header
// keeps no epsilon of its own (AGENTS.md rule 4). make_cylinder returns std::nullopt when the radius
// is not finite or not greater than min_radius. project and closest_point return std::nullopt when
// the distance rho from q to the axis is not greater than min_distance, which is the case on the
// axis itself, where the whole circle of the cylinder at that height is equally close.
// signed_distance takes no tolerance and never fails.
//
// Reproducibility. std::sin, std::cos and std::atan2 come from the platform's C library and may
// differ in the last bit between C libraries, so results that depend on them agree across platforms
// within a tolerance, not bit for bit (docs/decisions/D-004). Everything else follows the fixed
// order written in the comment above each function.
#pragma once

#include <array>
#include <cmath>
#include <optional>

#include "cad/geom/circle.hpp"
#include "cad/geom/plane.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"

namespace cad::geom {

using cad::math::Point3;
using cad::math::Vec3;

// An infinite cylinder of the given radius around the line through frame.origin along frame.normal
// — the axis. Parameter u is the angle in radians from frame.x_dir toward frame.y_dir, v the signed
// height along frame.normal. The default is the unit cylinder around the Z axis. The struct holds a
// Plane and a double, so it stays trivially copyable; nothing here re-normalizes a frame handed to
// it or rounds a radius.
struct Cylinder {
  Plane frame;
  double radius = 1.0;
};

// A cylinder of the given radius around the line through frame.origin along frame.normal, which is
// used as given. radius and min_radius are in the length unit of the frame; min_radius >= 0 is the
// caller's tolerance and is strict, so a radius equal to min_radius is rejected. Returns std::nullopt
// unless radius > min_radius and radius is finite — infinity and NaN are not finite, and a negative
// radius never passes.
inline std::optional<Cylinder> make_cylinder(const Plane& frame, double radius,
                                             double min_radius) noexcept {
  if (!std::isfinite(radius) || !(radius > min_radius)) return std::nullopt;
  return Cylinder{frame, radius};
}

// The surface point at (u, v): u the angle in radians, v the signed height along frame.normal, in
// the length unit of the frame. Evaluated as point_at(c.frame, c.radius * std::cos(u),
// c.radius * std::sin(u)) + c.frame.normal * v, so the frame's (u, v) come from the radius times
// cosine and sine in that order and the height is added last. Both parameters are unbounded.
inline Point3 point_at(const Cylinder& c, double u, double v) noexcept {
  return point_at(c.frame, c.radius * std::cos(u), c.radius * std::sin(u)) + c.frame.normal * v;
}

// d/du of point_at, the direction of travel around the ring at angle u:
// (x_dir * (-r * sin u)) + (y_dir * (r * cos u)), with r = c.radius; each product is a Vec3 times a
// double, summed in that order. It is tangent to the ring and its length is the radius, so the
// parameterization is not unit-speed unless the radius is 1. v is unused; it stays so that every
// surface here takes the same (u, v).
inline Vec3 du(const Cylinder& c, double u, [[maybe_unused]] double v) noexcept {
  const double r = c.radius;
  return (c.frame.x_dir * (-r * std::sin(u))) + (c.frame.y_dir * (r * std::cos(u)));
}

// d/dv of point_at: frame.normal. Constant over the cylinder, and unit length for a frame from
// make_plane. Both parameters are unused; they stay so that every surface here takes the same
// (u, v).
inline Vec3 dv(const Cylinder& c, [[maybe_unused]] double u, [[maybe_unused]] double v) noexcept {
  return c.frame.normal;
}

// The outward unit normal at (u, v): (x_dir * std::cos(u)) + (y_dir * std::sin(u)), the products of
// a Vec3 and a double summed in that order. It points radially away from the axis, perpendicular to
// both partial derivatives, and does not depend on the radius or on v; for a frame from make_plane
// it is unit length up to rounding.
inline Vec3 normal_at(const Cylinder& c, double u, [[maybe_unused]] double v) noexcept {
  return (c.frame.x_dir * std::cos(u)) + (c.frame.y_dir * std::sin(u));
}

// The parameters {u, v} of the point of the cylinder closest to q, following exactly:
// uv = project(c.frame, q), with a = uv[0] and b = uv[1]; rho = std::sqrt(a * a + b * b), the
// distance from q to the axis; u = std::atan2(b, a) in [-pi, pi], mapped to [0, 2pi) by adding
// 2 * pi to a negative angle, and a u that rounded up to kTwoPi becomes 0; v =
// signed_distance(c.frame, q), the signed height of q above the frame's plane. Returns
// std::nullopt when rho <= min_distance, which covers a point on (or within the caller's tolerance
// of) the axis, where every point of that circle is equally close, and a coordinate of q that is not
// a number. min_distance >= 0 is the caller's tolerance and is strict.
inline std::optional<std::array<double, 2>> project(const Cylinder& c, Point3 q,
                                                   double min_distance) noexcept {
  const std::array<double, 2> uv = project(c.frame, q);
  const double a = uv[0];
  const double b = uv[1];
  const double rho = std::sqrt(a * a + b * b);
  if (!(rho > min_distance)) return std::nullopt;
  double u = std::atan2(b, a);
  if (u < 0.0) u = u + kTwoPi;
  if (!(u < kTwoPi)) u = 0.0;
  const double v = signed_distance(c.frame, q);
  return std::array<double, 2>{u, v};
}

// The point of the cylinder closest to q: point_at(c, u, v) with {u, v} = *project(c, q,
// min_distance), or std::nullopt when project gives std::nullopt. min_distance >= 0 is the caller's
// tolerance for the distance to the axis, passed on unchanged.
inline std::optional<Point3> closest_point(const Cylinder& c, Point3 q,
                                           double min_distance) noexcept {
  const std::optional<std::array<double, 2>> uv = project(c, q, min_distance);
  if (!uv) return std::nullopt;
  return point_at(c, (*uv)[0], (*uv)[1]);
}

// The signed distance from the cylinder to q: rho - c.radius, where
// rho = std::sqrt(a * a + b * b) for the frame coordinates a and b of q, exactly as in project — the
// distance from q to the axis. Positive outside the surface, negative inside it, -c.radius on the
// axis, where the direction of the closest surface point is undefined but this distance is still
// defined. Takes no tolerance and never fails.
inline double signed_distance(const Cylinder& c, Point3 q) noexcept {
  const std::array<double, 2> uv = project(c.frame, q);
  const double a = uv[0];
  const double b = uv[1];
  return std::sqrt(a * a + b * b) - c.radius;
}

}  // namespace cad::geom
