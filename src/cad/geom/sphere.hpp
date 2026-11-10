// sphere.hpp — Sphere: a sphere, the surface of ball ends, spherical seats and the end of a
// ball-end mill's cut (SPEC.md §13: surfaces with "evaluation, derivatives, projection"). Like
// Cylinder (see "cad/geom/cylinder.hpp") a sphere is carried by a Plane (see "cad/geom/plane.hpp"):
// its centre is frame.origin, u is the longitude — the angle in radians measured from frame.x_dir
// toward frame.y_dir — and v is the latitude, the angle in radians from the frame's plane toward
// frame.normal, -pi/2 at the south pole and +pi/2 at the north pole. The poles lie on the polar
// axis, the line through the centre along frame.normal.
//
// The normal. normal_at points outward from the centre: (x_dir * (cos v * cos u)) +
// (y_dir * (cos v * sin u)) + (normal * sin v), the unit direction from the centre to the surface
// point. It is perpendicular to both partial derivatives. du has length r * cos v, so it vanishes
// at the poles, where the longitude is undefined.
//
// project maps a point to the parameters of the closest surface point, the radial projection onto
// the sphere. On the polar axis the longitude is undefined and u = 0 by convention.
//
// Tolerances. min_radius in make_sphere and min_distance in project and closest_point are the
// caller's tolerance and both are strict: a value equal to the tolerance is rejected. This header
// keeps no epsilon of its own (AGENTS.md rule 4). make_sphere returns std::nullopt when the radius
// is not finite or not greater than min_radius. project and closest_point return std::nullopt when
// the distance from q to the centre is not greater than min_distance, which is the case at the
// centre itself, where every point of the sphere is equally close. signed_distance takes no
// tolerance and never fails.
//
// Reproducibility. std::sin, std::cos and std::atan2 come from the platform's C library and may
// differ in the last bit between C libraries, so results that depend on them agree across platforms
// within a tolerance, not bit for bit (docs/decisions/D-004). std::sqrt is correctly rounded
// everywhere (IEEE 754), so signed_distance is bit-identical in every build. Everything else follows
// the fixed order written in the comment above each function.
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

// A sphere of the given radius centred at frame.origin. Parameter u is the longitude in radians
// from frame.x_dir toward frame.y_dir, v the latitude in radians from the frame's plane toward
// frame.normal. The default is the unit sphere at the origin. The struct holds a Plane and a
// double, so it stays trivially copyable; nothing here re-normalizes a frame handed to it or rounds
// a radius.
struct Sphere {
  Plane frame;
  double radius = 1.0;
};

// A sphere of the given radius centred at frame.origin, which is used as given. radius and
// min_radius are in the length unit of the frame; min_radius >= 0 is the caller's tolerance and is
// strict, so a radius equal to min_radius is rejected. Returns std::nullopt unless radius >
// min_radius and radius is finite — infinity and NaN are not finite, and a negative radius never
// passes.
inline std::optional<Sphere> make_sphere(const Plane& frame, double radius,
                                         double min_radius) noexcept {
  if (!std::isfinite(radius) || !(radius > min_radius)) return std::nullopt;
  return Sphere{frame, radius};
}

// The surface point at (u, v): u the longitude and v the latitude, both in radians. Evaluated as
// rc = r * cv; point_at(s.frame, rc * cu, rc * su) + s.frame.normal * (r * sv), with cu, su, cv, sv
// the cosine and sine of u and v — the in-plane radius r * cos v scales the frame coordinates and
// the height r * sin v along the normal is added last. Both parameters are unbounded.
inline Point3 point_at(const Sphere& s, double u, double v) noexcept {
  const double r = s.radius;
  const double cu = std::cos(u);
  const double su = std::sin(u);
  const double cv = std::cos(v);
  const double sv = std::sin(v);
  const double rc = r * cv;
  return point_at(s.frame, rc * cu, rc * su) + s.frame.normal * (r * sv);
}

// d/du of point_at, the direction of travel along the latitude circle at (u, v): with rc =
// r * cos v, (x_dir * (-rc * sin u)) + (y_dir * (rc * cos u)); each product is a Vec3 times a
// double, summed in that order. It is tangent to the latitude circle and its length is r * cos v,
// so it vanishes at the poles, where the longitude is undefined.
inline Vec3 du(const Sphere& s, double u, double v) noexcept {
  const double r = s.radius;
  const double cu = std::cos(u);
  const double su = std::sin(u);
  const double rc = r * std::cos(v);
  return (s.frame.x_dir * (-rc * su)) + (s.frame.y_dir * (rc * cu));
}

// d/dv of point_at, the direction of travel along the meridian at (u, v): with rs = r * sin v,
// ((x_dir * (-rs * cos u)) + (y_dir * (-rs * sin u))) + (normal * (r * cos v)), the frame products
// summed in that order before the normal is added. Its length is r. At the equator it is
// frame.normal * r; at a pole, where cos v = 0, it lies in the frame's plane. Both parameters are
// used.
inline Vec3 dv(const Sphere& s, double u, double v) noexcept {
  const double r = s.radius;
  const double cu = std::cos(u);
  const double su = std::sin(u);
  const double cv = std::cos(v);
  const double sv = std::sin(v);
  const double rs = r * sv;
  return ((s.frame.x_dir * (-rs * cu)) + (s.frame.y_dir * (-rs * su))) + (s.frame.normal * (r * cv));
}

// The outward unit normal at (u, v): ((x_dir * (cos v * cos u)) + (y_dir * (cos v * sin u))) +
// (normal * sin v), the direction from the centre to the surface point, the products summed in that
// order. It does not depend on the radius; for a frame from make_plane it is unit length up to
// rounding.
inline Vec3 normal_at(const Sphere& s, double u, double v) noexcept {
  const double cu = std::cos(u);
  const double su = std::sin(u);
  const double cv = std::cos(v);
  const double sv = std::sin(v);
  return ((s.frame.x_dir * (cv * cu)) + (s.frame.y_dir * (cv * su))) + (s.frame.normal * sv);
}

// The parameters {u, v} of the point of the sphere closest to q, following exactly:
// uv = project(s.frame, q), with a = uv[0] and b = uv[1]; h = signed_distance(s.frame, q), the
// height of q above the frame's plane; rho = std::sqrt(a * a + b * b), the distance from q to the
// polar axis; dist = std::sqrt(rho * rho + h * h), the distance from q to the centre. u =
// std::atan2(b, a) in [-pi, pi], mapped to [0, 2pi) by adding 2 * pi to a negative angle, and a u
// that rounded up to kTwoPi becomes 0; on the polar axis, where rho = 0 and the longitude is
// undefined, u = 0 by convention. v = std::atan2(h, rho), the latitude, in [-pi/2, pi/2]. Returns
// std::nullopt when dist <= min_distance, which covers a point at (or within the caller's
// tolerance of) the centre, where every point of the sphere is equally close, and a coordinate of q
// that is not a number. min_distance >= 0 is the caller's tolerance and is strict.
inline std::optional<std::array<double, 2>> project(const Sphere& s, Point3 q,
                                                    double min_distance) noexcept {
  const std::array<double, 2> uv = project(s.frame, q);
  const double a = uv[0];
  const double b = uv[1];
  const double h = signed_distance(s.frame, q);
  const double rho = std::sqrt(a * a + b * b);
  const double dist = std::sqrt(rho * rho + h * h);
  if (!(dist > min_distance)) return std::nullopt;
  double u = 0.0;
  if (rho > 0.0) {
    u = std::atan2(b, a);
    if (u < 0.0) u = u + kTwoPi;
    if (!(u < kTwoPi)) u = 0.0;
  }
  const double v = std::atan2(h, rho);
  return std::array<double, 2>{u, v};
}

// The point of the sphere closest to q: point_at(s, u, v) with {u, v} = *project(s, q,
// min_distance), or std::nullopt when project gives std::nullopt. min_distance >= 0 is the caller's
// tolerance for the distance to the centre, passed on unchanged.
inline std::optional<Point3> closest_point(const Sphere& s, Point3 q, double min_distance) noexcept {
  const std::optional<std::array<double, 2>> uv = project(s, q, min_distance);
  if (!uv) return std::nullopt;
  return point_at(s, (*uv)[0], (*uv)[1]);
}

// The signed distance from the sphere to q: dist - s.radius, where
// dist = std::sqrt(rho * rho + h * h), rho = std::sqrt(a * a + b * b) for the frame coordinates a
// and b of q and h the height of q above the frame's plane, exactly as in project — the distance
// from q to the centre. Positive outside the surface, negative inside it, -s.radius at the centre,
// where the direction of the closest surface point is undefined but this distance is still defined.
// Takes no tolerance and never fails.
inline double signed_distance(const Sphere& s, Point3 q) noexcept {
  const std::array<double, 2> uv = project(s.frame, q);
  const double a = uv[0];
  const double b = uv[1];
  const double h = signed_distance(s.frame, q);
  const double rho = std::sqrt(a * a + b * b);
  return std::sqrt(rho * rho + h * h) - s.radius;
}

}  // namespace cad::geom
