// cone.hpp — Cone: a circular cone, the surface of every countersink, chamfer on a round edge, drill
// point and taper (SPEC.md §13: surfaces with "evaluation, derivatives, projection"). Like Cylinder
// (see "cad/geom/cylinder.hpp") a cone is carried by a Plane (see "cad/geom/plane.hpp"): its axis is
// the line through frame.origin along frame.normal, and u is the angle in radians measured from
// frame.x_dir toward frame.y_dir, the same convention as Circle, Cylinder, Sphere and Torus. `radius`
// = R is the radius in the frame's plane (v = 0) and `half_angle` = a is the half-angle in radians
// between the axis and a generator, so the cone opens toward frame.normal for a > 0.
//
// The (u, v) convention. v is the distance along a generator line, not the height: at v the cone has
// radius rr = R + v * sin a and height v * cos a above the frame's plane, so point_at is
// point_at(k.frame, rr * cos u, rr * sin u) + normal * (v * cos a). dv is unit length and du has
// length rr, the radius of the parallel circle it travels along. The apex, where rr = 0, is at
// v = -R / sin a, the point frame.origin + frame.normal * (-R / sin a * cos a).
//
// The double cone. What this surface describes is the complete double cone — both nappes, straight
// through the apex — and a face trims it later. Past the apex rr is negative, which is the point on
// the opposite side of the axis, at angle u + pi and at the same distance from the apex. du is zero
// only at the apex itself; past it normal_at points toward the axis (see The normal).
//
// The normal. normal_at is du x dv / rr: ((x_dir * (cos a * cos u)) + (y_dir * (cos a * sin u))) +
// (normal * (-sin a)). It is unit length for a frame from make_plane and perpendicular to both
// partial derivatives, points away from the axis where rr > 0 and toward it past the apex, and does
// not depend on either radius or on v.
//
// project maps a point to the parameters of the closest surface point. In the plane through the axis
// and q the cone is two lines crossing at the apex: the generator at u and the one at u + pi, whose
// distances from q are |rho * cos a - K| and |rho * cos a + K|, with rho the distance from q to the
// axis and K = R * cos a + h * sin a, where h is the signed height of q above the frame's plane. For
// rho >= 0 the generator at u is the nearer one exactly when K >= 0, and ties go to it; that is the
// test project makes, and the v it returns is the foot of the perpendicular from q on the nearer
// line. It fails in one place: where rho is not greater than min_distance, on the axis, where every u
// is equally close. The returned u is in [0, 2pi).
//
// Tolerances. min_angle in make_cone and min_distance in project and closest_point are the caller's
// tolerance and both are strict: a value equal to the tolerance is rejected. This header keeps no
// epsilon of its own (AGENTS.md rule 4). make_cone returns std::nullopt unless radius is finite and
// >= 0 — radius 0 puts the apex at frame.origin — and min_angle < half_angle < pi/2 - min_angle, so a
// half-angle near 0 (a cylinder) or near pi/2 (a plane) is refused. signed_distance takes no
// tolerance and never fails; it returns rho * cos a - |K|, positive away from the axis (outside) and
// negative toward it (inside) on either nappe.
//
// Reproducibility. std::sin, std::cos and std::atan2 come from the platform's C library and may
// differ in the last bit between C libraries, so results that depend on them agree across platforms
// within a tolerance, not bit for bit (docs/decisions/D-004). That includes signed_distance and the
// v of project, which use the sine and cosine of the half-angle; only rho (std::sqrt and std::fabs
// are exact or correctly rounded) is bit-identical in every build. Everything else follows the fixed
// order written in the comment above each function.
#pragma once

#include <array>
#include <cmath>
#include <numbers>
#include <optional>

#include "cad/geom/circle.hpp"
#include "cad/geom/plane.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"

namespace cad::geom {

using cad::math::Point3;
using cad::math::Vec3;

// A circular cone around the line through frame.origin along frame.normal, of radius `radius` in the
// frame's plane (v = 0) and half-angle `half_angle` in radians between the axis and a generator,
// opening toward frame.normal. Parameter u is the angle in radians from frame.x_dir toward
// frame.y_dir, v the distance along a generator, so the point at (u, v) has radius
// R + v * sin(half_angle) and height v * cos(half_angle). The default has radius 1 and half-angle
// pi/4 on the default plane. The struct holds a Plane and two doubles, so it stays trivially
// copyable; nothing here re-normalizes a frame handed to it or rounds a radius or an angle.
struct Cone {
  Plane frame;
  double radius = 1.0;
  double half_angle = std::numbers::pi / 4;
};

// A cone of the given radius and half-angle on a frame that is used as given. radius is in the
// length unit of the frame; half_angle and min_angle are in radians. Returns std::nullopt unless
// radius is finite and >= 0 — radius 0 puts the apex at frame.origin — and
// min_angle < half_angle < pi/2 - min_angle, so a half-angle at or below the caller's tolerance
// (a cylinder) or at or above pi/2 minus it (a plane) is refused. min_angle >= 0 is strict and is
// the caller's tolerance; a non-finite radius or half_angle, including NaN and infinity, never
// passes.
inline std::optional<Cone> make_cone(const Plane& frame, double radius, double half_angle,
                                     double min_angle) noexcept {
  if (!std::isfinite(radius) || !(radius >= 0.0)) return std::nullopt;
  if (!(half_angle > min_angle)) return std::nullopt;
  if (!(half_angle < std::numbers::pi / 2 - min_angle)) return std::nullopt;
  return Cone{frame, radius, half_angle};
}

// The apex, where the cone's radius is zero: frame.origin + frame.normal * (-R / sa * ca), the point
// at v = -R / sa along the axis, with sa = std::sin(k.half_angle) and ca = std::cos(k.half_angle).
// A radius-0 cone has its apex at frame.origin. For a cone from make_cone the half-angle is strictly
// between 0 and pi/2, so sa is never 0; a Cone built by hand with half_angle 0 has no apex (the
// division gives an infinity or NaN).
inline Point3 apex(const Cone& k) noexcept {
  const double R = k.radius;
  const double sa = std::sin(k.half_angle);
  const double ca = std::cos(k.half_angle);
  return k.frame.origin + k.frame.normal * (-R / sa * ca);
}

// The surface point at (u, v): u the angle in radians, v the distance along the generator at angle u,
// in the length unit of the frame. Evaluated as rr = R + v * sa;
// point_at(k.frame, rr * cu, rr * su) + k.frame.normal * (v * ca), with cu = std::cos(u) and
// su = std::sin(u), the frame's (u, v) taken from the radius rr first and the height v * ca added
// last. Past the apex rr is negative, which is the point on the opposite side of the axis. Both
// parameters are unbounded.
inline Point3 point_at(const Cone& k, double u, double v) noexcept {
  const double R = k.radius;
  const double sa = std::sin(k.half_angle);
  const double ca = std::cos(k.half_angle);
  const double cu = std::cos(u);
  const double su = std::sin(u);
  const double rr = R + v * sa;
  return point_at(k.frame, rr * cu, rr * su) + k.frame.normal * (v * ca);
}

// d/du of point_at, the direction of travel around the parallel circle at (u, v): with rr =
// R + v * sa, (x_dir * (-rr * su)) + (y_dir * (rr * cu)); each product is a Vec3 times a double,
// summed in that order. It is tangent to that circle, lies in a plane parallel to the frame's plane,
// and has length |rr|, so it is zero at the apex and grows with the distance from the apex. The
// half-angle enters only through rr.
inline Vec3 du(const Cone& k, double u, double v) noexcept {
  const double R = k.radius;
  const double sa = std::sin(k.half_angle);
  const double cu = std::cos(u);
  const double su = std::sin(u);
  const double rr = R + v * sa;
  return (k.frame.x_dir * (-rr * su)) + (k.frame.y_dir * (rr * cu));
}

// d/dv of point_at, the direction of travel along the generator at angle u:
// ((x_dir * (sa * cu)) + (y_dir * (sa * su))) + (normal * ca), the frame products summed in that
// order before the normal is added. It is unit length for a frame from make_plane and constant along
// a generator; v is unused, u is used.
inline Vec3 dv(const Cone& k, double u, [[maybe_unused]] double v) noexcept {
  const double sa = std::sin(k.half_angle);
  const double ca = std::cos(k.half_angle);
  const double cu = std::cos(u);
  const double su = std::sin(u);
  return ((k.frame.x_dir * (sa * cu)) + (k.frame.y_dir * (sa * su))) + (k.frame.normal * ca);
}

// The unit normal at (u, v): ((x_dir * (ca * cu)) + (y_dir * (ca * su))) + (normal * (-sa)), the
// products summed in that order. It is du x dv / rr, so it points away from the axis where
// rr = R + v * sa is positive and toward the axis past the apex, is perpendicular to both partial
// derivatives, and does not depend on the radius or on v; for a frame from make_plane it is unit
// length up to rounding.
inline Vec3 normal_at(const Cone& k, double u, [[maybe_unused]] double v) noexcept {
  const double sa = std::sin(k.half_angle);
  const double ca = std::cos(k.half_angle);
  const double cu = std::cos(u);
  const double su = std::sin(u);
  return ((k.frame.x_dir * (ca * cu)) + (k.frame.y_dir * (ca * su))) + (k.frame.normal * (-sa));
}

// The parameters {u, v} of the point of the cone closest to q, following exactly:
// uv = project(k.frame, q), with a = uv[0] and b = uv[1]; h = signed_distance(k.frame, q), the signed
// height of q above the frame's plane; rho = std::sqrt(a * a + b * b), the distance from q to the
// axis. On the axis, where rho is not greater than min_distance, every u is equally close and the
// result is std::nullopt — a coordinate of q that is not a number makes rho NaN, which fails the same
// test. Otherwise u = std::atan2(b, a) in [-pi, pi], mapped to [0, 2pi) by adding 2 * pi to a
// negative angle, and a u that rounded up to kTwoPi becomes 0. Then K = R * ca + h * sa: in the plane
// through the axis and q the cone is the two lines through the apex at u and at u + pi, at distances
// |rho * ca - K| and |rho * ca + K| from q, so for rho >= 0 the line at u is the nearer one exactly
// when K >= 0, and ties go to it. For K >= 0 the returned v is (rho - R) * sa + h * ca, the foot of
// the perpendicular from q on the line at u; otherwise the angle is u2 = u + pi, wrapped into
// [0, 2pi) the same way, and v is (-rho - R) * sa + h * ca. min_distance >= 0 is the caller's
// tolerance and is strict.
inline std::optional<std::array<double, 2>> project(const Cone& k, Point3 q,
                                                   double min_distance) noexcept {
  const double R = k.radius;
  const double sa = std::sin(k.half_angle);
  const double ca = std::cos(k.half_angle);
  const std::array<double, 2> uv = project(k.frame, q);
  const double a = uv[0];
  const double b = uv[1];
  const double h = signed_distance(k.frame, q);
  const double rho = std::sqrt(a * a + b * b);
  if (!(rho > min_distance)) return std::nullopt;
  double u = std::atan2(b, a);
  if (u < 0.0) u = u + kTwoPi;
  if (!(u < kTwoPi)) u = 0.0;
  const double K = R * ca + h * sa;
  if (K >= 0.0) return std::array<double, 2>{u, (rho - R) * sa + h * ca};
  double u2 = u + std::numbers::pi;
  if (!(u2 < kTwoPi)) u2 = u2 - kTwoPi;
  return std::array<double, 2>{u2, (-rho - R) * sa + h * ca};
}

// The point of the cone closest to q: point_at(k, u, v) with {u, v} = *project(k, q, min_distance),
// or std::nullopt when project gives std::nullopt — on the axis the closest point is not unique.
// min_distance >= 0 is the caller's tolerance for the distance to the axis, passed on unchanged.
inline std::optional<Point3> closest_point(const Cone& k, Point3 q, double min_distance) noexcept {
  const std::optional<std::array<double, 2>> uv = project(k, q, min_distance);
  if (!uv) return std::nullopt;
  return point_at(k, (*uv)[0], (*uv)[1]);
}

// The signed distance from the cone to q: rho * ca - std::fabs(K), with
// rho = std::sqrt(a * a + b * b) for the frame coordinates a and b of q, h the signed height of q
// above the frame's plane and K = R * ca + h * sa, computed the same way as in project and with no
// tolerance here. It is the distance from q to the nearer of the two generators in the plane through
// the axis and q: positive away from the axis (outside), negative toward it (inside), on either
// nappe. Never fails.
inline double signed_distance(const Cone& k, Point3 q) noexcept {
  const double R = k.radius;
  const double sa = std::sin(k.half_angle);
  const double ca = std::cos(k.half_angle);
  const std::array<double, 2> uv = project(k.frame, q);
  const double a = uv[0];
  const double b = uv[1];
  const double h = signed_distance(k.frame, q);
  const double rho = std::sqrt(a * a + b * b);
  const double K = R * ca + h * sa;
  return rho * ca - std::fabs(K);
}

}  // namespace cad::geom
