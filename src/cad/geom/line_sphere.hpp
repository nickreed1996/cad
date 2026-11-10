// line_sphere.hpp — where a line crosses a sphere, the closed-form intersection behind a probe
// through a ball seat and a ray against a ball end (SPEC.md §13 "intersections").
//
// Method. With w = l.origin - s.frame.origin the offset of the line's origin from the centre, and
// a = dot(l.dir, l.dir) the squared length of the direction, the line is solved from its point of
// closest approach to the centre rather than from its own origin (docs/decisions/D-008):
//   t0 = -dot(w, l.dir) / a                 // parameter of the closest approach to the centre
//   f  = w + l.dir * t0                     // the offset of that point from the centre
//   e  = s.radius * s.radius - dot(f, f)    // r^2 - |f|^2
//   h  = std::sqrt(e / a)                   // half the chord, in t
// and the hits are t0 - h and t0 + h. This is the method of "cad/geom/line_cylinder.hpp" in 3D
// instead of in the cylinder's plane: the centre replaces the axis, and f is a 3D offset.
//
// Why the closest approach. A quadratic built from the line's own origin has the constant term
// |w|^2 - r^2 of that origin, so when the origin is a distance D from the centre it is rounded at the
// scale of D^2 and the hits lose digits in proportion to (D/r)^2 — near tangency, and for the far
// origins CAD lines often have (an edge line starts at a vertex, a 2 mm ball seat can be a metre from
// it), that is a real loss. The offset f of the closest approach is itself still rounded at the scale
// of D, so the loss grows with D/r rather than (D/r)^2; the decision record has the measurements.
//
// Tangency. The count is decided by the exact sign of e: 0 gives 1 hit, negative gives 0, positive
// gives 2. That sign is exact for the doubles e holds, not for the line the caller meant, so a line
// meant to be tangent can come out as 0 hits or as 2 hits very close together. A caller that needs
// tolerance-based tangency compares the two t values itself.
//
// A sphere has no parallel case: a line either misses, touches or crosses it, so intersect takes no
// tolerance and always returns a LineHits. A direction whose squared length a is not greater than 0
// is not a line — a zero direction, or a NaN in any component of it — and gives count 0. A NaN in
// l.origin or s.radius reaches e and also gives count 0.
//
// The parameter. The hits are t values for point_at(l, t) (see "cad/geom/line.hpp"), so t is in
// units of |l.dir| — a signed distance along the line measured from l.origin when l.dir is unit
// length. l.dir need not be unit. A hit may be negative, which puts it behind the origin.
//
// Reproducibility. No trigonometry and no quadratic solver are used, std::sqrt is correctly rounded
// (IEEE 754), and every expression is evaluated in the order written in the function body, so a
// given line and sphere give bit-identical hits in every build (docs/decisions/D-004).
#pragma once

#include <cmath>

#include "cad/geom/line.hpp"
#include "cad/geom/line_hits.hpp"
#include "cad/geom/sphere.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"

namespace cad::geom {

// The points where line l crosses sphere s, evaluated in the fixed order below:
//   w = l.origin - s.frame.origin                             // origin, relative to the centre
//   a = cad::math::dot(l.dir, l.dir)
//   if (!(a > 0.0)) return LineHits{};                        // zero or NaN direction: no line
//   t0 = -cad::math::dot(w, l.dir) / a                        // closest approach to the centre
//   f = w + l.dir * t0                                        // its offset from the centre
//   e = s.radius * s.radius - cad::math::dot(f, f)
//   if (!(e >= 0.0)) return LineHits{};                       // misses (or NaN): count 0
//   if (!(e > 0.0)) return LineHits{1, {t0, 0.0}};            // tangent: e is exactly 0
//   h = std::sqrt(e / a)                                      // half the chord, in t
//   return LineHits{2, {t0 - h, t0 + h}}
// In: l any line — unit dir is not required, and t is then in units of |l.dir|; s the sphere, its
// centre s.frame.origin, its frame otherwise unused. No tolerance is taken: a sphere has no parallel
// case.
// Out: the LineHits of the crossing parameters, ascending for count 2; a returned t may be negative.
// Edge cases: a tangent line gives count 1 with t[1] still 0.0, a line that misses gives count 0 with
// both still 0.0; a direction whose squared length is not greater than 0 (zero, or a NaN component),
// and a NaN in l.origin or s.radius, all give count 0.
// Thread safety: reads only its arguments.
inline LineHits intersect(const Line& l, const Sphere& s) noexcept {
  const cad::math::Vec3 w = l.origin - s.frame.origin;
  const double a = cad::math::dot(l.dir, l.dir);
  if (!(a > 0.0)) return LineHits{};  // zero or NaN direction: no line
  const double t0 = -cad::math::dot(w, l.dir) / a;
  const cad::math::Vec3 f = w + l.dir * t0;
  const double e = s.radius * s.radius - cad::math::dot(f, f);
  if (!(e >= 0.0)) return LineHits{};  // misses the sphere, or NaN
  if (!(e > 0.0)) return LineHits{1, {t0, 0.0}};
  const double h = std::sqrt(e / a);
  return LineHits{2, {t0 - h, t0 + h}};
}

}  // namespace cad::geom
