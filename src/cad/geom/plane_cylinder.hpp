// plane_cylinder.hpp — the curve where a plane cuts a cylinder: the intersection behind every flat
// face meeting a hole, bore or shaft (SPEC.md §13 "intersections"). By the angle between the plane
// and the axis the section is a circle (a hole through a flat face square to it), an ellipse (a hole
// drilled at an angle, a shaft cut on the bias), or 0, 1 or 2 lines parallel to the axis (a flat
// milled along a shaft).
//
// The three kinds. n = c.frame.normal is the axis direction, m = p.normal the plane's normal and
// r = c.radius its radius; both directions are used as given. With
//   cs = dot(n, m)         // cos of the angle between the axis and m
//   sn = length(cross(n, m))  // |sin| of that angle
// sn is 0 when the plane is perpendicular to the axis and cs is 0 when it is parallel to it. A plane
// within min_sin of perpendicular gives a circle, one within min_cos of parallel gives the lines, and
// any other plane gives an ellipse. Both tests are strict, so a plane exactly at a tolerance takes
// the earlier branch. NaN inputs are caught before them (see NaN below); the tolerances themselves
// must not be NaN (a NaN min_sin makes the first test pass and gives a circle).
//
// The circle. The axis meets the plane at centre = c.frame.origin + n * t, where
// h = signed_distance(p, c.frame.origin) is the height of the axis point c.frame.origin above the
// plane and t = -h / cs. The circle's frame is the cylinder's frame moved along the axis to that
// centre — origin the centre, x_dir c.frame.x_dir, y_dir c.frame.y_dir, normal n — so the circle's
// parameter t is the cylinder's u, and its radius is the cylinder's radius r.
//
// The lines. w = cross(n, m) / sn is unit length, lies in the plane and is perpendicular to the
// axis. foot = c.frame.origin - m * h is the axis point c.frame.origin moved onto the plane. With
// e = (r - h) * (r + h), the factored form of r^2 - h^2, which keeps its digits near tangency:
// e < 0 means the plane misses the cylinder and there is no section, e == 0 gives the single line
// Line{foot, n} where it touches, and e > 0 gives the two lines
// Line{foot - w * s, n} and Line{foot + w * s, n} with s = std::sqrt(e), in that order along w. They
// run along the axis direction n through the two points of the plane at distance r from the axis. A
// plane within min_cos of parallel but not exactly parallel is treated as exactly parallel: the lines
// are where an exactly parallel plane through foot would cut.
//
// The ellipse. Its centre is the same c.frame.origin + n * t. x = cross(w, m) is the major-axis
// direction, in the plane and perpendicular to w; the frame is Plane{centre, x, w, m}, so the normal
// is m, x_dir lies along the major axis and y_dir = w along the minor axis. cross(x, w) = m, so the
// frame is right-handed. The semi-axes are major = r / fabs(cs) along x_dir and minor = r along w.
//
// Tolerances. min_sin and min_cos are the caller's, dimensionless and >= 0 for unit n and m: a plane
// within min_sin of perpendicular gives a circle, one within min_cos of parallel gives lines. This
// header keeps no epsilon of its own (AGENTS.md rule 4). The length unit of p, c, and the section is
// one unit for all three.
//
// NaN. A NaN in h, cs, sn or r gives the default section — kind none, line_count 0 — which covers a
// NaN in p.origin, p.normal, c.frame.origin, c.frame.normal or c.radius. p.x_dir and p.y_dir are
// never read; the frames of the results are built from n, m and w.
//
// Reproducibility. No trigonometry is used, std::sqrt and std::fabs are correctly rounded (IEEE 754),
// and every expression is evaluated in the order written in the function body, so a given plane and
// cylinder give a bit-identical section in every build (docs/decisions/D-004). No error bounds are
// proven here.
#pragma once

#include <array>
#include <cmath>

#include "cad/geom/circle.hpp"
#include "cad/geom/cylinder.hpp"
#include "cad/geom/ellipse.hpp"
#include "cad/geom/line.hpp"
#include "cad/geom/plane.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"

namespace cad::geom {

using cad::math::Point3;
using cad::math::Vec3;

// The section of a cylinder by a plane. `kind` says which member holds it; the others keep their
// defaults. When kind is lines, line_count is 1 (the plane touches the cylinder along one line) or 2,
// and the first line_count entries of lines hold them. The default — kind none, line_count 0 — is
// what a plane that misses the cylinder or carries a NaN gives.
struct PlaneCylinderSection {
  enum class Kind { none, lines, circle, ellipse };
  Kind kind = Kind::none;
  int line_count = 0;
  std::array<Line, 2> lines{};
  Circle circle{};
  Ellipse ellipse{};
};

// The section of the cylinder c by the plane p, evaluated in exactly this order (n = c.frame.normal,
// m = p.normal, r = c.radius):
//   h = signed_distance(p, c.frame.origin)   // height of the axis point c.frame.origin above p
//   cs = cad::math::dot(n, m)
//   w0 = cad::math::cross(n, m)
//   sn = cad::math::length(w0)
//   if (std::isnan(h) || std::isnan(cs) || std::isnan(sn) || std::isnan(r)) return {};   // kind none
//   if (!(sn > min_sin)) {   // perpendicular within the tolerance: the circle
//     t = -h / cs; centre = c.frame.origin + n * t
//     circle = Circle{Plane{centre, c.frame.x_dir, c.frame.y_dir, n}, r}
//   }
//   w = w0 / sn              // unit, in p, perpendicular to the axis
//   if (!(std::fabs(cs) > min_cos)) {   // parallel within the tolerance: the lines
//     foot = c.frame.origin - m * h; e = (r - h) * (r + h)
//     e < 0 gives kind none, e == 0 gives lines[0] = Line{foot, n},
//     e > 0 gives s = std::sqrt(e) and lines = {Line{foot - w * s, n}, Line{foot + w * s, n}}
//   }
//   t = -h / cs; centre = c.frame.origin + n * t; x = cad::math::cross(w, m)   // oblique: ellipse
//   ellipse = Ellipse{Plane{centre, x, w, m}, r / std::fabs(cs), r}
// In: p the cutting plane, whose x_dir and y_dir are not read; c the cylinder, whose axis is the line
// through c.frame.origin along c.frame.normal, used as given. min_sin >= 0 and min_cos >= 0 are the
// caller's tolerances, dimensionless for unit n and m, and both tests are strict: a plane within
// min_sin of perpendicular gives a circle, one within min_cos of parallel gives lines, and a plane
// exactly at a tolerance takes the earlier branch. Out: the section, with the frames described in this
// file's header comment. Edge cases: a plane parallel to the axis that misses the cylinder gives kind
// none, and so does a NaN in p.origin, p.normal, c.frame.origin, c.frame.normal or c.radius. Thread
// safety: reads only its arguments.
inline PlaneCylinderSection intersect(const Plane& p, const Cylinder& c, double min_sin,
                                      double min_cos) noexcept {
  const Vec3 n = c.frame.normal;
  const Vec3 m = p.normal;
  const double r = c.radius;
  const double h = signed_distance(p, c.frame.origin);
  const double cs = cad::math::dot(n, m);
  const Vec3 w0 = cad::math::cross(n, m);
  const double sn = cad::math::length(w0);
  if (std::isnan(h) || std::isnan(cs) || std::isnan(sn) || std::isnan(r)) return {};
  if (!(sn > min_sin)) {  // perpendicular within the tolerance: a circle
    const double t = -h / cs;
    const Point3 centre = c.frame.origin + n * t;
    PlaneCylinderSection out;
    out.kind = PlaneCylinderSection::Kind::circle;
    out.circle = Circle{Plane{centre, c.frame.x_dir, c.frame.y_dir, n}, r};
    return out;
  }
  const Vec3 w = w0 / sn;
  if (!(std::fabs(cs) > min_cos)) {  // parallel within the tolerance: lines along the axis
    const Point3 foot = c.frame.origin - m * h;
    const double e = (r - h) * (r + h);
    if (!(e >= 0.0)) return {};  // the plane misses the cylinder, or e is NaN
    PlaneCylinderSection out;
    out.kind = PlaneCylinderSection::Kind::lines;
    if (!(e > 0.0)) {  // touching: the plane cuts along one line
      out.line_count = 1;
      out.lines[0] = Line{foot, n};
      return out;
    }
    const double s = std::sqrt(e);
    out.line_count = 2;
    out.lines = {Line{foot - w * s, n}, Line{foot + w * s, n}};
    return out;
  }
  const double t = -h / cs;
  const Point3 centre = c.frame.origin + n * t;
  const Vec3 x = cad::math::cross(w, m);
  PlaneCylinderSection out;
  out.kind = PlaneCylinderSection::Kind::ellipse;
  out.ellipse = Ellipse{Plane{centre, x, w, m}, r / std::fabs(cs), r};
  return out;
}

}  // namespace cad::geom
