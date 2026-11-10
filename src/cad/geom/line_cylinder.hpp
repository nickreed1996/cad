// line_cylinder.hpp — where a line crosses a cylinder: the first intersection that uses the
// quadratic solver (cad/math/roots.hpp), and the one behind every hole (SPEC.md §13 "intersections")
// — a probe line through a bore, a ray test against a boss, an edge of a box cut by a drilled hole.
//
// Method. In the cylinder's frame the axis is the frame normal, so only the two in-plane coordinates
// of the line matter. With o = project(c.frame, l.origin), oa = o[0], ob = o[1] the frame
// coordinates of the origin, and da = dot(l.dir, c.frame.x_dir), db = dot(l.dir, c.frame.y_dir)
// those of the direction, a point of the line lies on the surface when the in-plane radius equals
// the cylinder's radius: (oa + da t)^2 + (ob + db t)^2 = c.radius^2. Expanded in ascending powers of
// t that is the quadratic
//   (da*da + db*db) t^2 + 2 (oa*da + ob*db) t + ((oa*oa + ob*ob) - c.radius*c.radius) = 0,
// whose roots are the crossings; the height of a point above the frame's plane never enters it.
// a = da*da + db*db is the squared length of the in-plane part of l.dir, so it is 0 exactly when the
// line is parallel to the axis.
//
// Tangency. The count is decided by the exact sign of the discriminant solve_quadratic computes:
// positive gives 2 hits, 0 gives 1 (a double root, reported once), negative gives 0. That sign is
// exact for the doubles the coefficients hold, not for the line the caller meant, so a line meant to
// be tangent can come out as 0 hits or as 2 hits very close together. A caller that needs
// tolerance-based tangency compares the two t values itself.
//
// Parallel lines. min_sin >= 0 is the caller's tolerance on std::sqrt(a), which for a unit l.dir and
// a frame from make_plane is |sin| of the angle between the line and the axis. A line whose |sin| is
// at or below min_sin gives std::nullopt, because then it either misses the surface or lies on it
// along its whole length; no hit count is reported for that case. The test is strict, and it is
// written with ! so a NaN fails it.
//
// The parameter. The hits are t values for point_at(l, t) (see "cad/geom/line.hpp"), so t is a
// signed distance along the line measured from l.origin when l.dir is unit length; a hit may be
// negative, which puts it behind the origin.
//
// Domain. The three coefficients have to stay in solve_quadratic's domain — finite, with b*b and
// 4*a*cc neither overflowing nor falling into the subnormal range — which bounds how large the
// coordinates of the line and cylinder and their ratios may be. Outside that domain the result is
// unspecified.
//
// Reproducibility. No trigonometry is used and solve_quadratic is fully specified down to the order
// of its operations, so a given line and cylinder give bit-identical hits in every build
// (docs/decisions/D-004). Everything else is evaluated in the order written in the function body.
// No error bounds are proven here.
#pragma once

#include <array>
#include <cmath>
#include <optional>

#include "cad/geom/cylinder.hpp"
#include "cad/geom/line.hpp"
#include "cad/geom/plane.hpp"
#include "cad/math/roots.hpp"
#include "cad/math/vec3.hpp"

namespace cad::geom {

// Where a line meets a surface: count is 0, 1 or 2, and the first count entries of t are the line
// parameters of the meeting points (point_at(line, t[i])), in ascending order; the rest stay 0.0.
// count 1 is a tangent line (a double root, reported once). Other line-surface intersections
// (sphere, cone) will return this too.
struct LineHits {
  int count = 0;
  std::array<double, 2> t{0.0, 0.0};
};

// The points where line l crosses cylinder c, evaluated in the fixed order below, or std::nullopt
// when l is parallel to the axis within the tolerance (then it either misses or lies on the surface
// along its whole length):
//   o = project(c.frame, l.origin); oa = o[0]; ob = o[1]          // origin, in frame coordinates
//   da = cad::math::dot(l.dir, c.frame.x_dir)
//   db = cad::math::dot(l.dir, c.frame.y_dir)                     // direction, in frame coordinates
//   a = da * da + db * db
//   if (!(std::sqrt(a) > min_sin)) return std::nullopt;
//   b = 2.0 * (oa * da + ob * db)
//   cc = (oa * oa + ob * ob) - c.radius * c.radius
//   q = cad::math::solve_quadratic(a, b, cc)
//   return LineHits{q.count, q.roots}
// In: l any line — unit dir is not required, and for a unit dir and a frame from make_plane the
// tolerance below is |sin| of the angle between the line and the axis; c the cylinder, its frame used
// as given; min_sin >= 0 the caller's tolerance on sqrt(a), which is never negative.
// Out: the LineHits of the crossing parameters, ascending for count 2; a returned t may be negative.
// Edge cases: a tangent line gives count 1 with t[1] still 0.0, a line that misses gives count 0
// with both still 0.0, and count is never -1 here because the parallel test above leaves a > 0. A NaN
// that reaches a (in l.dir, c.frame.x_dir or c.frame.y_dir) or a NaN min_sin gives std::nullopt; a
// NaN only in l.origin, c.frame.origin or c.radius passes that test and is outside solve_quadratic's
// domain, so the result is unspecified.
// Thread safety: reads only its arguments.
inline std::optional<LineHits> intersect(const Line& l, const Cylinder& c, double min_sin) noexcept {
  const std::array<double, 2> o = project(c.frame, l.origin);
  const double oa = o[0];
  const double ob = o[1];
  const double da = cad::math::dot(l.dir, c.frame.x_dir);
  const double db = cad::math::dot(l.dir, c.frame.y_dir);
  const double a = da * da + db * db;
  if (!(std::sqrt(a) > min_sin)) return std::nullopt;  // parallel to the axis, or NaN
  const double b = 2.0 * (oa * da + ob * db);
  const double cc = (oa * oa + ob * ob) - c.radius * c.radius;
  const cad::math::QuadraticRoots q = cad::math::solve_quadratic(a, b, cc);
  return LineHits{q.count, q.roots};
}

}  // namespace cad::geom
