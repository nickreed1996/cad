// plane.hpp — Plane: an infinite plane with a right-handed orthonormal frame, the first analytic
// surface of the geom module (SPEC.md §13; §8.1.1 "analytic surfaces first"; D-003).
//
// A plane carries a frame, not just a normal, because every one of them is used as a 2D coordinate
// system: a sketch lives on a plane and its (u, v) sketch coordinates map to 3D through the frame,
// a pocket floor is a plane, and a setup records its access direction as a plane normal.
//
// Frame convention. A Plane holds an origin, an x direction, a y direction and a normal. For a plane
// built by make_plane the three directions are unit length and mutually perpendicular up to rounding,
// and cross(x_dir, y_dir) == normal, so the frame is right-handed and (u, v) ->
// (origin + x_dir * u) + y_dir * v parameterizes the plane the same way every other surface does.
// du and dv are that parameterization's partial derivatives; they are constant over the plane.
//
// Tolerances. make_plane takes min_length as the caller's tolerance — this header keeps no default
// epsilon of its own (AGENTS.md rule 4). It returns std::nullopt when the normal is too short to
// give a direction (length(normal) <= min_length), when x_hint is parallel or antiparallel to the
// normal or otherwise too short once its component along the normal is removed
// (length(x_hint - n * dot(x_hint, n)) <= min_length), or when either length is not finite.
//
// Reproducibility. make_plane and point_at evaluate in the fixed order below, so results are
// bit-identical across compilers and optimization levels (docs/decisions/D-004):
//   n = normalized(normal, min_length)
//   xp = x_hint - n * dot(x_hint, n)
//   x = normalized(xp, min_length)
//   y = cross(n, x)
//   point_at = (origin + x_dir * u) + y_dir * v
// No error bounds for the frame are proven here.
#pragma once

#include <array>
#include <optional>

#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"

namespace cad::geom {

using cad::math::Point3;
using cad::math::Vec3;

// A plane through origin with the right-handed orthonormal frame (x_dir, y_dir, normal), stored as
// three plain direction vectors so the struct stays trivially copyable. The default is the XY plane
// through the origin: x_dir +X, y_dir +Y, normal +Z. A Plane built by hand rather than by make_plane
// keeps whatever the caller put in it; nothing here re-normalizes it.
struct Plane {
  Point3 origin{0.0, 0.0, 0.0};
  Vec3 x_dir{1.0, 0.0, 0.0};
  Vec3 y_dir{0.0, 1.0, 0.0};
  Vec3 normal{0.0, 0.0, 1.0};
};

// Builds the plane through origin with the direction normal, taking its x direction from x_hint. The
// normal need not be unit length; x_hint need not be perpendicular to it — the part of x_hint along
// the normal is removed first, so x is as close to x_hint as the plane allows. min_length is the
// caller's tolerance, in the units of the input vectors, and must be >= 0; it is inclusive, so a
// vector of exactly min_length is rejected. Returns std::nullopt if the normal or the perpendicular
// part of x_hint is too short or not finite — that is, if normal is zero or tiny, or x_hint is
// parallel or antiparallel to normal. The operations run in the order given in this file's header
// comment, which the y = cross(n, x) makes right-handed: cross(x, y) == normal.
inline std::optional<Plane> make_plane(Point3 origin, Vec3 normal, Vec3 x_hint,
                                       double min_length) noexcept {
  const std::optional<Vec3> n = cad::math::normalized(normal, min_length);
  if (!n) return std::nullopt;
  const Vec3 xp = x_hint - *n * cad::math::dot(x_hint, *n);
  const std::optional<Vec3> x = cad::math::normalized(xp, min_length);
  if (!x) return std::nullopt;
  return Plane{origin, *x, cad::math::cross(*n, *x), *n};
}

// The plane point at parameters (u, v), in whatever length unit the plane is measured in:
// (origin + x_dir * u) + y_dir * v, associated in that order. u and v are unbounded.
inline Point3 point_at(const Plane& p, double u, double v) noexcept {
  return (p.origin + p.x_dir * u) + p.y_dir * v;
}

// d/du of point_at: x_dir. Constant over the plane, and unit length for a plane from make_plane.
inline Vec3 du(const Plane& p) noexcept { return p.x_dir; }

// d/dv of point_at: y_dir. Constant over the plane, and unit length for a plane from make_plane.
inline Vec3 dv(const Plane& p) noexcept { return p.y_dir; }

// The signed distance from the plane to q, measured along the normal: dot(q - origin, normal).
// Unit-length input, no tolerance. Positive when q is on the side the normal points to, zero when q
// is on the plane, negative on the other side.
inline double signed_distance(const Plane& p, Point3 q) noexcept {
  return cad::math::dot(q - p.origin, p.normal);
}

// The (u, v) parameters of the orthogonal projection of q onto the plane:
// {dot(q - origin, x_dir), dot(q - origin, y_dir)}. No tolerance; the point need not lie on the
// plane, and for a plane from make_plane inverting point_at with these parameters gives back (u, v)
// to within rounding.
inline std::array<double, 2> project(const Plane& p, Point3 q) noexcept {
  const Vec3 d = q - p.origin;
  return {cad::math::dot(d, p.x_dir), cad::math::dot(d, p.y_dir)};
}

// The point of the plane closest to q: point_at(p, uv[0], uv[1]) where uv = project(p, q). For q on
// the plane that is q itself, up to rounding.
inline Point3 closest_point(const Plane& p, Point3 q) noexcept {
  const std::array<double, 2> uv = project(p, q);
  return point_at(p, uv[0], uv[1]);
}

}  // namespace cad::geom
