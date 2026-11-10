// line.hpp — Line: an infinite straight line in 3D, the first curve of the geom module
// (SPEC.md §13 "evaluation, derivatives, projection, closed-form intersections").
//
// A line is what a straight edge of a prismatic part lies on and what a drill axis or a bolt axis
// is, so the same type serves both as a curve to evaluate and as an axis to measure from. Its
// intersection with a Plane (T-030) is the first of the closed-form intersection routines: a drill
// axis meeting a face, an edge meeting a pocket floor.
//
// Parameterization. A Line holds a point and a direction, and is the set origin + dir * t for every
// real t. For a line from make_line or line_through dir is unit length up to rounding, so t is a
// signed distance along the line measured from origin, and derivative() is that unit direction.
// Nothing re-normalizes a Line built by hand.
//
// Tolerances. make_line and line_through take min_length, and intersect takes min_cos; both are the
// caller's, and this header keeps no default epsilon of its own (AGENTS.md rule 4). min_length is
// the smallest direction length that still gives a direction — it is inclusive, so a direction of
// exactly min_length fails, which is also what rejects two coincident points in line_through. A
// failure means the line is not defined: no direction to normalize. min_cos is the caller's bound on
// |cos| of the angle between the line's direction and the plane's normal; a line whose |cos| is at
// or below min_cos reports no crossing, so min_cos = 0 fails only exactly parallel lines, and a line
// lying in the plane is parallel and also reports none.
//
// Intersection formula. A point origin + dir * t lies on the plane when
// dot(origin + dir * t - p.origin, p.normal) = 0, and that is
// signed_distance(p, origin) + t * dot(dir, p.normal) = 0, so with denom = dot(dir, p.normal),
//   t = -signed_distance(p, origin) / denom.
//
// Reproducibility. Every function here evaluates in the fixed order written in its own body and in
// the order of the lines below, so results are bit-identical across compilers and optimization
// levels (docs/decisions/D-004):
//   dir = normalized(direction, min_length)
//   point_at = origin + dir * t
//   project = dot(q - origin, dir)
//   closest_point = point_at(l, project(l, q))
//   distance = length(q - closest_point(l, q))
//   denom = dot(l.dir, p.normal); t = -signed_distance(p, l.origin) / denom
// The parallel test is written !(fabs(denom) > min_cos) so a NaN denom fails.
// No error bounds are proven here.
#pragma once

#include <cmath>
#include <optional>

#include "cad/geom/plane.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"

namespace cad::geom {

using cad::math::Point3;
using cad::math::Vec3;

// An infinite line: origin + t * dir for every real t. dir is unit length (up to rounding) for a
// line from make_line. The default is the X axis.
struct Line {
  Point3 origin{0.0, 0.0, 0.0};
  Vec3 dir{1.0, 0.0, 0.0};
};

// The line through origin along direction: dir = normalized(direction, min_length). min_length is
// the caller's tolerance, in the units of direction, and must be >= 0; it is inclusive, so a
// direction of exactly min_length is rejected. Returns std::nullopt when that normalization fails —
// direction too short, or a component not finite — because then no direction is defined.
inline std::optional<Line> make_line(Point3 origin, Vec3 direction, double min_length) noexcept {
  const std::optional<Vec3> d = cad::math::normalized(direction, min_length);
  if (!d) return std::nullopt;
  return Line{origin, *d};
}

// The line through a and b, directed from a to b: make_line(a, b - a, min_length). min_length is the
// caller's tolerance on the distance between the two points, so coincident points (distance 0) fail
// at min_length = 0. Returns std::nullopt for the same reasons as make_line.
inline std::optional<Line> line_through(Point3 a, Point3 b, double min_length) noexcept {
  return make_line(a, b - a, min_length);
}

// The point of the line at parameter t: origin + dir * t. t is unbounded and may be negative — the
// line is infinite. For a line from make_line, t is the signed distance from origin along dir, so
// the units are those of the line's coordinates.
inline Point3 point_at(const Line& l, double t) noexcept { return l.origin + l.dir * t; }

// d/dt of point_at: dir. Constant along the line, and unit length for a line from make_line.
inline Vec3 derivative(const Line& l) noexcept { return l.dir; }

// The parameter of the orthogonal projection of q: dot(q - origin, dir). No tolerance. The point
// need not lie on the line; for a line from make_line this is the signed distance from origin to the
// foot of the perpendicular through q.
inline double project(const Line& l, Point3 q) noexcept { return cad::math::dot(q - l.origin, l.dir); }

// The point of the line closest to q: point_at(l, project(l, q)). For q on the line that is q
// itself, up to rounding.
inline Point3 closest_point(const Line& l, Point3 q) noexcept { return point_at(l, project(l, q)); }

// The distance from q to the line: length(q - closest_point(l, q)). No tolerance; it is the
// perpendicular distance, 0 when q is on the line, and never negative.
inline double distance(const Line& l, Point3 q) noexcept {
  return cad::math::length(q - closest_point(l, q));
}

// The parameter t on the line where it crosses the plane, evaluated in the fixed order below, or
// std::nullopt when it does not cross within the tolerance:
//   denom = dot(l.dir, p.normal)
//   if (!(std::fabs(denom) > min_cos)) return std::nullopt;
//   return -signed_distance(p, l.origin) / denom;
// min_cos >= 0 is the caller's tolerance on |cos| of the angle between the line and the plane's
// normal (0 means "only exactly parallel lines fail"); the test is strict, so |denom| == min_cos
// fails, and it is written with ! so a NaN denom fails. A line lying in the plane is parallel, so it
// also gives std::nullopt. A returned t may be negative: the crossing is behind origin.
inline std::optional<double> intersect(const Line& l, const Plane& p, double min_cos) noexcept {
  const double denom = cad::math::dot(l.dir, p.normal);
  if (!(std::fabs(denom) > min_cos)) return std::nullopt;
  return -signed_distance(p, l.origin) / denom;
}

}  // namespace cad::geom
