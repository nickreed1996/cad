// plane_sphere.hpp — the circle where a plane cuts a sphere, the intersection behind a flat face
// meeting a ball end or a spherical seat, and every planar section through a sphere
// (SPEC.md §13 "intersections").
//
// Method. h = signed_distance(p, s.frame.origin) is the height of the sphere's centre above the
// plane, measured along p.normal (see "cad/geom/plane.hpp"). The section circle's centre is the
// sphere's centre moved onto the plane along that normal, s.frame.origin - p.normal * h, which is
// the point of the plane closest to the centre. The sphere's radius r, that height h and the
// circle's radius rc form a right triangle, so rc^2 = r^2 - h^2, evaluated as
//   rc = std::sqrt((s.radius - h) * (s.radius + h))
// in that order. The factored form keeps its digits near tangency, where s.radius * s.radius -
// h * h cancels.
//
// The frame. The circle's frame is the plane's: origin the centre, x_dir p.x_dir, y_dir p.y_dir,
// normal p.normal. Its parameter t is therefore the angle in radians measured from p.x_dir toward
// p.y_dir (see "cad/geom/circle.hpp").
//
// Failure. std::nullopt when the plane misses the sphere (|h| greater than the radius), touches it
// in a single point (rc is 0), or gives a circle whose radius is not greater than the caller's
// min_radius. The test is strict and written with ! so a NaN that reaches it fails: one in p.origin,
// p.normal, s.frame.origin or s.radius, or a NaN min_radius. p.x_dir and p.y_dir are copied into
// the circle's frame as given, and the sphere's own axes are not read.
//
// Reproducibility. No trigonometry is used, std::sqrt is correctly rounded (IEEE 754), and every
// other expression is evaluated in the order written in the function body, so a given plane and
// sphere give a bit-identical circle in every build (docs/decisions/D-004). No error bounds are
// proven here.
#pragma once

#include <cmath>
#include <optional>

#include "cad/geom/circle.hpp"
#include "cad/geom/plane.hpp"
#include "cad/geom/sphere.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"

namespace cad::geom {

// The circle where the plane p cuts the sphere s, or std::nullopt when they do not meet in a circle
// of radius greater than min_radius. Evaluated in exactly this order:
//   h = signed_distance(p, s.frame.origin)            // height of the centre above the plane
//   rc = std::sqrt((s.radius - h) * (s.radius + h))   // NaN when |h| > radius
//   if (!(rc > min_radius)) return std::nullopt;      // apart, tangent (a point), or NaN
//   centre = s.frame.origin - p.normal * h
//   return Circle{Plane{centre, p.x_dir, p.y_dir, p.normal}, rc}
// In: p the cutting plane, its frame used as given; s the sphere, its centre at s.frame.origin; the
// length unit of p, s and min_radius is one unit for all three. min_radius >= 0 is the caller's
// tolerance on the circle's radius and is strict, so a circle of exactly min_radius is rejected.
// Out: the circle, with the plane's axes as its frame and rc as its radius. Edge cases: a plane that
// misses the sphere or touches it in one point gives std::nullopt, and so does a NaN in p.origin,
// p.normal, s.frame.origin, s.radius or min_radius (p.x_dir and p.y_dir are copied as given).
// Thread safety: reads only its arguments.
inline std::optional<Circle> intersect(const Plane& p, const Sphere& s, double min_radius) noexcept {
  const double h = signed_distance(p, s.frame.origin);
  const double rc = std::sqrt((s.radius - h) * (s.radius + h));
  if (!(rc > min_radius)) return std::nullopt;  // apart, tangent, or NaN
  const Point3 centre = s.frame.origin - p.normal * h;
  return Circle{Plane{centre, p.x_dir, p.y_dir, p.normal}, rc};
}

}  // namespace cad::geom
