// line_cylinder.hpp — where a line crosses a cylinder, the one intersection behind every hole
// (SPEC.md §13 "intersections") — a probe line through a bore, a ray test against a boss, an edge of
// a box cut by a drilled hole.
//
// Method. In the cylinder's frame the axis is the frame normal, so only the two in-plane coordinates
// of the line matter. With o = project(c.frame, l.origin), oa = o[0], ob = o[1] the frame coordinates
// of the origin, and da = dot(l.dir, c.frame.x_dir), db = dot(l.dir, c.frame.y_dir) those of the
// direction, a = da*da + db*db is the squared length of the in-plane part of l.dir, so it is 0
// exactly when the line is parallel to the axis. The line is then solved from its point of closest
// approach to the axis, not from its own origin (docs/decisions/D-008):
//   t0 = -(oa*da + ob*db) / a               // parameter of the closest approach to the axis
//   fa = oa + da*t0, fb = ob + db*t0        // its in-plane offset f from the axis
//   e = c.radius*c.radius - (fa*fa + fb*fb) // r^2 - |f|^2
//   s = sqrt(e / a)                         // half the chord, in t
// and the hits are t0 - s and t0 + s. The height of a point above the frame's plane never enters any
// of these expressions.
//
// Why the closest approach. A quadratic built from the line's own origin has the constant term
// |f|^2 - r^2 of that origin, so when the origin is a distance D from the axis it is rounded at the
// scale of D^2 and the hits lose digits in proportion to (D/r)^2 — near tangency, and for the far
// origins CAD lines often have (an edge line starts at a vertex, a 2 mm hole can be a metre from
// it), that is a real loss. The offset f of the closest approach is itself still rounded at the scale
// of D, so r^2 - |f|^2 is off by a term of the order of D instead of D^2 and the loss grows with D/r
// rather than (D/r)^2. The roots are accurate in absolute terms, which is what a geometric tolerance
// measures.
//
// Tangency. The count is decided by the exact sign of e: 0 gives 1 hit, negative gives 0, positive
// gives 2. That sign is exact for the doubles e holds, not for the line the caller meant, so a line
// meant to be tangent can come out as 0 hits or as 2 hits very close together. A caller that needs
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
// Reproducibility. No trigonometry and no quadratic solver are used, and every expression above is
// evaluated in the order written in the function body, so a given line and cylinder give
// bit-identical hits in every build (docs/decisions/D-004). No error bounds are proven here.
#pragma once

#include <array>
#include <cmath>
#include <optional>

#include "cad/geom/cylinder.hpp"
#include "cad/geom/line.hpp"
#include "cad/geom/line_hits.hpp"
#include "cad/geom/plane.hpp"
#include "cad/math/vec3.hpp"

namespace cad::geom {

// The points where line l crosses cylinder c, evaluated in the fixed order below, or std::nullopt
// when l is parallel to the axis within the tolerance (then it either misses or lies on the surface
// along its whole length):
//   o = project(c.frame, l.origin); oa = o[0]; ob = o[1]          // origin, in frame coordinates
//   da = cad::math::dot(l.dir, c.frame.x_dir)
//   db = cad::math::dot(l.dir, c.frame.y_dir)                     // direction, in frame coordinates
//   a = da * da + db * db
//   if (!(std::sqrt(a) > min_sin)) return std::nullopt;
//   t0 = -(oa * da + ob * db) / a                                 // closest approach to the axis
//   fa = oa + da * t0
//   fb = ob + db * t0                                             // its in-plane offset from the axis
//   e = c.radius * c.radius - (fa * fa + fb * fb)
//   if (!(e >= 0.0)) return LineHits{};                           // misses (or NaN): count 0
//   if (!(e > 0.0)) return LineHits{1, {t0, 0.0}};                // tangent: e is exactly 0
//   s = std::sqrt(e / a)                                          // half the chord, in t
//   return LineHits{2, {t0 - s, t0 + s}}
// In: l any line — unit dir is not required, and for a unit dir and a frame from make_plane the
// tolerance below is |sin| of the angle between the line and the axis; c the cylinder, its frame used
// as given; min_sin >= 0 the caller's tolerance on sqrt(a), which is never negative.
// Out: the LineHits of the crossing parameters, ascending for count 2; a returned t may be negative.
// Edge cases: a tangent line gives count 1 with t[1] still 0.0, a line that misses gives count 0 with
// both still 0.0, and count is never -1 here because the parallel test above leaves a > 0. A NaN that
// reaches a (in l.dir, c.frame.x_dir or c.frame.y_dir), or a NaN min_sin, gives std::nullopt; a NaN
// only in l.origin, c.frame.origin or c.radius makes e NaN and gives count 0.
// Thread safety: reads only its arguments.
inline std::optional<LineHits> intersect(const Line& l, const Cylinder& c, double min_sin) noexcept {
  const std::array<double, 2> o = project(c.frame, l.origin);
  const double oa = o[0];
  const double ob = o[1];
  const double da = cad::math::dot(l.dir, c.frame.x_dir);
  const double db = cad::math::dot(l.dir, c.frame.y_dir);
  const double a = da * da + db * db;
  if (!(std::sqrt(a) > min_sin)) return std::nullopt;  // parallel to the axis, or NaN
  const double t0 = -(oa * da + ob * db) / a;
  const double fa = oa + da * t0;
  const double fb = ob + db * t0;
  const double e = c.radius * c.radius - (fa * fa + fb * fb);
  if (!(e >= 0.0)) return LineHits{};  // misses the surface, or NaN
  if (!(e > 0.0)) return LineHits{1, {t0, 0.0}};
  const double s = std::sqrt(e / a);
  return LineHits{2, {t0 - s, t0 + s}};
}

}  // namespace cad::geom
