// torus.hpp — Torus: a ring torus, the surface of every fillet that runs around a circular edge —
// the rounded edge of a boss, the fillet at the bottom of a counterbore, an O-ring groove
// (SPEC.md §13: surfaces with "evaluation, derivatives, projection"). Like Sphere (see
// "cad/geom/sphere.hpp") a torus is carried by a Plane (see "cad/geom/plane.hpp"): its centre is
// frame.origin and its axis is frame.normal. The tube's centre line is the circle of radius R =
// major in the frame's plane; the tube has radius r = minor.
//
// Parameters. u is the angle around the axis in radians, measured from frame.x_dir toward
// frame.y_dir, the same convention as Cylinder and Sphere; v is the angle around the tube in
// radians, 0 on the outer equator (farthest from the axis), pi/2 on top (toward frame.normal), pi
// on the inner equator (nearest the axis) and 3pi/2 underneath. The point at (u, v) is
// point_at(frame, rr * cos u, rr * sin u) + normal * (r * sin v) with rr = R + r * cos v, so the
// surface is the circle of radius rr in the frame's plane lifted by the height r * sin v.
//
// The normal. normal_at points outward from the tube's centre line, away from the circle of radius
// R: ((x_dir * (cos v * cos u)) + (y_dir * (cos v * sin u))) + (normal * sin v). It is unit length
// for a frame from make_plane and perpendicular to both partial derivatives. du has length rr, the
// radius of the parallel circle it travels along, so it is smallest on the inner equator; dv has
// length r.
//
// project maps a point to the parameters of the closest surface point. It fails in two places, both
// where the closest point is not unique: on the axis, where rho = sqrt(a*a + b*b) is not greater
// than min_distance and every u is equally close, and on the tube's centre line, where the distance
// sqrt(d*d + h*h) from that line is not greater than min_distance and every v is equally close.
// Both returned angles are in [0, 2pi).
//
// Tolerances. min_radius in make_torus and min_distance in project and closest_point are the
// caller's tolerance and both are strict: a value equal to the tolerance is rejected. This header
// keeps no epsilon of its own (AGENTS.md rule 4). make_torus returns std::nullopt unless both radii
// are finite, minor > min_radius and major - minor > min_radius, which keeps a hole wider than the
// tolerance: a horn, spindle or self-intersecting torus is refused. signed_distance takes no
// tolerance and never fails.
//
// Reproducibility. std::sin, std::cos and std::atan2 come from the platform's C library and may
// differ in the last bit between C libraries, so results that depend on them agree across platforms
// within a tolerance, not bit for bit (docs/decisions/D-004). std::sqrt is correctly rounded
// everywhere (IEEE 754), so the distances in project and signed_distance are bit-identical in every
// build. Everything else follows the fixed order written in the comment above each function.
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

// A ring torus centred at frame.origin around the axis frame.normal: the tube of radius minor around
// the circle of radius major in the frame's plane. Parameter u is the angle around the axis in
// radians from frame.x_dir toward frame.y_dir, v the angle around the tube in radians, 0 on the
// outer equator, pi/2 on top toward frame.normal, pi on the inner equator, 3pi/2 underneath. The
// default is major 2, minor 1 on the default plane. The struct holds a Plane and two doubles, so it
// stays trivially copyable; nothing here re-normalizes a frame handed to it or rounds a radius.
struct Torus {
  Plane frame;
  double major = 2.0;
  double minor = 1.0;
};

// A torus with the given radii on a frame that is used as given. major and minor are in the length
// unit of the frame; min_radius >= 0 is the caller's tolerance and is strict. Returns std::nullopt
// unless both radii are finite, minor > min_radius and major - minor > min_radius — so no tube
// (minor <= 0), a horn torus with no hole (major == minor), a spindle torus (major < minor), a hole
// no wider than the tolerance and a non-finite radius are all refused.
inline std::optional<Torus> make_torus(const Plane& frame, double major, double minor,
                                       double min_radius) noexcept {
  if (!std::isfinite(major) || !std::isfinite(minor)) return std::nullopt;
  if (!(minor > min_radius)) return std::nullopt;
  if (!(major - minor > min_radius)) return std::nullopt;
  return Torus{frame, major, minor};
}

// The surface point at (u, v): u the angle around the axis and v the angle around the tube, both in
// radians. Evaluated as rr = R + r * cv; point_at(t.frame, rr * cu, rr * su) + t.frame.normal *
// (r * sv), with cu, su, cv, sv the cosine and sine of u and v — the in-plane radius rr scales the
// frame coordinates and the height r * sin v along the normal is added last. Both parameters are
// unbounded.
inline Point3 point_at(const Torus& t, double u, double v) noexcept {
  const double R = t.major;
  const double r = t.minor;
  const double cu = std::cos(u);
  const double su = std::sin(u);
  const double cv = std::cos(v);
  const double sv = std::sin(v);
  const double rr = R + r * cv;
  return point_at(t.frame, rr * cu, rr * su) + t.frame.normal * (r * sv);
}

// d/du of point_at, the direction of travel along the parallel circle at (u, v): with rr =
// R + r * cos v, (x_dir * (-rr * sin u)) + (y_dir * (rr * cos u)); each product is a Vec3 times a
// double, summed in that order. It is tangent to that circle, lies in a plane parallel to the
// frame's plane, and its length is rr, so it is R - r long on the inner equator and R + r on the
// outer one.
inline Vec3 du(const Torus& t, double u, double v) noexcept {
  const double R = t.major;
  const double r = t.minor;
  const double cu = std::cos(u);
  const double su = std::sin(u);
  const double rr = R + r * std::cos(v);
  return (t.frame.x_dir * (-rr * su)) + (t.frame.y_dir * (rr * cu));
}

// d/dv of point_at, the direction of travel around the tube at (u, v): with rs = r * sin v,
// ((x_dir * (-rs * cos u)) + (y_dir * (-rs * sin u))) + (normal * (r * cos v)), the frame products
// summed in that order before the normal is added. Its length is r and it circles the tube's centre
// line in the half-plane at angle u. Both parameters are used.
inline Vec3 dv(const Torus& t, double u, double v) noexcept {
  const double r = t.minor;
  const double cu = std::cos(u);
  const double su = std::sin(u);
  const double cv = std::cos(v);
  const double sv = std::sin(v);
  const double rs = r * sv;
  return ((t.frame.x_dir * (-rs * cu)) + (t.frame.y_dir * (-rs * su))) + (t.frame.normal * (r * cv));
}

// The outward unit normal at (u, v): ((x_dir * (cos v * cos u)) + (y_dir * (cos v * sin u))) +
// (normal * sin v), the direction away from the tube's centre line, the products summed in that
// order. It does not depend on either radius; for a frame from make_plane it is unit length up to
// rounding.
inline Vec3 normal_at(const Torus& t, double u, double v) noexcept {
  const double cu = std::cos(u);
  const double su = std::sin(u);
  const double cv = std::cos(v);
  const double sv = std::sin(v);
  return ((t.frame.x_dir * (cv * cu)) + (t.frame.y_dir * (cv * su))) + (t.frame.normal * sv);
}

// The parameters {u, v} of the point of the torus closest to q, following exactly:
// uv = project(t.frame, q), with a = uv[0] and b = uv[1]; h = signed_distance(t.frame, q), the
// height of q above the frame's plane; rho = std::sqrt(a * a + b * b), the distance from q to the
// axis. On the axis, where rho is not greater than min_distance, every u is equally close and the
// result is std::nullopt. Otherwise u = std::atan2(b, a) in [-pi, pi], mapped to [0, 2pi) by adding
// 2 * pi to a negative angle, and a u that rounded up to kTwoPi becomes 0. Then d = rho - R, the
// offset from the tube's centre line measured in the half-plane at angle u, and
// dist = std::sqrt(d * d + h * h), the distance from q to that line; on the line, where dist is not
// greater than min_distance, every v is equally close and the result is std::nullopt. Otherwise
// v = std::atan2(h, d), likewise mapped into [0, 2pi). A coordinate of q that is not a number makes
// rho NaN, which fails the first test, so it also gives std::nullopt. min_distance >= 0 is the caller's
// tolerance and is strict.
inline std::optional<std::array<double, 2>> project(const Torus& t, Point3 q,
                                                    double min_distance) noexcept {
  const std::array<double, 2> uv = project(t.frame, q);
  const double a = uv[0];
  const double b = uv[1];
  const double h = signed_distance(t.frame, q);
  const double rho = std::sqrt(a * a + b * b);
  if (!(rho > min_distance)) return std::nullopt;
  double u = std::atan2(b, a);
  if (u < 0.0) u = u + kTwoPi;
  if (!(u < kTwoPi)) u = 0.0;
  const double d = rho - t.major;
  const double dist = std::sqrt(d * d + h * h);
  if (!(dist > min_distance)) return std::nullopt;
  double v = std::atan2(h, d);
  if (v < 0.0) v = v + kTwoPi;
  if (!(v < kTwoPi)) v = 0.0;
  return std::array<double, 2>{u, v};
}

// The point of the torus closest to q: point_at(t, u, v) with {u, v} = *project(t, q,
// min_distance), or std::nullopt when project gives std::nullopt — on the axis or on the tube's
// centre line the closest point is not unique. min_distance >= 0 is the caller's tolerance for both
// distances, passed on unchanged.
inline std::optional<Point3> closest_point(const Torus& t, Point3 q, double min_distance) noexcept {
  const std::optional<std::array<double, 2>> uv = project(t, q, min_distance);
  if (!uv) return std::nullopt;
  return point_at(t, (*uv)[0], (*uv)[1]);
}

// The signed distance from the torus to q: dist - t.minor, with rho = std::sqrt(a * a + b * b) for
// the frame coordinates a and b of q, d = rho - t.major, h the height of q above the frame's plane
// and dist = std::sqrt(d * d + h * h), the distance from q to the tube's centre line, computed the
// same way as in project and with no tolerance here. Positive outside the tube, negative inside it,
// -t.minor on the centre line, where the direction of the closest surface point is undefined but
// this distance is still defined. Never fails.
inline double signed_distance(const Torus& t, Point3 q) noexcept {
  const std::array<double, 2> uv = project(t.frame, q);
  const double a = uv[0];
  const double b = uv[1];
  const double h = signed_distance(t.frame, q);
  const double rho = std::sqrt(a * a + b * b);
  const double d = rho - t.major;
  return std::sqrt(d * d + h * h) - t.minor;
}

}  // namespace cad::geom
