// line_cone.hpp — where a line crosses a cone (both nappes), the closed-form intersection behind a
// probe through a countersink, an edge of a part cut by a chamfer cone, and a ray against a drill
// point (SPEC.md §13 "intersections").
//
// The equation. Write sa = std::sin(k.half_angle), ca = std::cos(k.half_angle), R = k.radius, and for
// a point q let a and b be its coordinates in k.frame, h its signed height above the frame's plane
// and rho = sqrt(a*a + b*b) its distance from the axis. The point is on the double cone exactly when
// ca*ca*rho*rho = (R*ca + h*sa)*(R*ca + h*sa), the squared form of cone.hpp's signed_distance = 0
// (rho*ca = |K| with K = R*ca + h*sa) with the absolute value dropped, which is why it describes both
// nappes at once. Along the line both sides are quadratic in the parameter, so the crossings are the
// roots of A t^2 + B t + C = 0.
//
// Where the coefficients come from. With o = point_at(l, ts) the point of the line closest to
// k.frame.origin, oa and ob its frame coordinates and oh its height, and da, db, dh the components of
// l.dir along x_dir, y_dir and normal, the point of the line at parameter ts + s has frame
// coordinates oa + da*s and ob + db*s and height oh + dh*s. Substituting those into the equation and
// collecting powers of s gives, with c2 = ca*ca, s2 = sa*sa and K0 = R*ca + oh*sa (the value of K at
// o), the s^2, s and constant terms of the expanded equation:
//   A = c2*(da*da + db*db) - s2*(dh*dh)
//   B = 2*(c2*(oa*da + ob*db) - sa*dh*K0)
//   C = c2*(oa*oa + ob*ob) - K0*K0
//
// The shift (docs/decisions/D-008). A quadratic written from l.origin itself has a constant term
// rounded at the scale of D^2, D being the distance from l.origin to the cone's frame origin, so its
// hits lose digits in proportion to (D/r)^2 — CAD lines routinely have a far origin, an edge line
// starting at a vertex on the other side of the part. Solving from the closest approach instead makes
// oa, ob and oh small, and the roots of the shifted equation are turned back into l's own parameter
// by adding ts, which keeps their order. The anchor is k.frame.origin because it lies on the cone's
// axis and comes straight from the frame, so one shift makes the in-plane coordinates and the height
// small together.
//
// Degenerate cases. solve_quadratic (T-021) reports the equations the quadratic degenerates to:
// a line whose direction makes the half-angle with the axis — for a unit l.dir and a frame from
// make_plane, a line parallel to a generator — has A of 0 and one crossing, reported as count 1;
// a tangent line has a double root, count 1 too, as does a line through the apex that meets the cone
// nowhere else. A line that lies on the cone along a generator through the apex makes every
// coefficient 0, solve_quadratic answers count -1, and the intersection returns std::nullopt because
// no finite set of hits describes it. The sine and cosine of the half-angle are rounded, so the
// coefficients of a case that is degenerate in exact arithmetic need not come out exactly 0.
//
// The hits. They are t values for point_at(l, t) (see "cad/geom/line.hpp"), so t is in units of
// |l.dir| — a signed distance along the line measured from l.origin when l.dir is unit length — and
// may be negative, which puts the hit behind the origin. They are ascending: solve_quadratic returns
// its roots ascending and adding ts to each keeps that order.
//
// Domain. The coefficients are passed to solve_quadratic, which needs them finite with B*B and 4*A*C
// neither overflowing nor in the subnormal range.
//
// Reproducibility. sa and ca are std::sin and std::cos of the half-angle, so hits agree across
// platforms within a tolerance rather than bit for bit (docs/decisions/D-004); the arithmetic that
// follows is evaluated in the fixed order written in the function body. No error bounds are proven
// here.
#pragma once

#include <cmath>
#include <optional>

#include "cad/geom/cone.hpp"
#include "cad/geom/line.hpp"
#include "cad/geom/line_hits.hpp"
#include "cad/geom/plane.hpp"
#include "cad/math/roots.hpp"
#include "cad/math/vec3.hpp"

namespace cad::geom {

// The points where line l crosses cone k, both nappes, or std::nullopt when every point of the line
// is on the cone (it lies along a generator through the apex). Evaluated in the fixed order below,
// with sa = std::sin(k.half_angle), ca = std::cos(k.half_angle) and R = k.radius:
//   dd = cad::math::dot(l.dir, l.dir)
//   if (!(dd > 0.0)) return LineHits{};                   // zero or NaN direction: no line
//   ts = -cad::math::dot(l.origin - k.frame.origin, l.dir) / dd   // closest approach to frame.origin
//   o = point_at(l, ts)
//   uv = project(k.frame, o); oa = uv[0]; ob = uv[1]
//   oh = signed_distance(k.frame, o)
//   da = dot(l.dir, x_dir); db = dot(l.dir, y_dir); dh = dot(l.dir, normal)
//   c2 = ca * ca; s2 = sa * sa
//   K0 = R * ca + oh * sa
//   A = c2 * (da * da + db * db) - s2 * (dh * dh)
//   B = 2.0 * (c2 * (oa * da + ob * db) - sa * dh * K0)
//   C = c2 * (oa * oa + ob * ob) - K0 * K0
//   q = cad::math::solve_quadratic(A, B, C)
//   if (q.count == -1) return std::nullopt;
//   hits = LineHits{q.count, {0.0, 0.0}}
//   for i < q.count: hits.t[i] = q.roots[i] + ts           // back to l's own parameter
//   return hits
// In: l any line — unit dir is not required, and t is then in units of |l.dir|; k the cone, its frame
// used as given. No tolerance is taken: the degenerate cases are decided by the coefficients
// themselves. The inputs must keep A, B and C inside solve_quadratic's domain.
// Out: the LineHits of the crossing parameters, ascending; a returned t may be negative.
// Edge cases: count 1 is a double root (a tangent line, or a line through the apex that crosses the
// cone nowhere else) or a line parallel to a generator (A of 0, one crossing), with the unused entry
// left 0.0; a line that misses gives count 0 with both entries 0.0; a line lying on the cone along a
// generator through the apex gives std::nullopt. A direction whose squared length is not greater
// than 0 (zero, or a NaN component) gives count 0; a NaN that reaches A, B or C gives
// solve_quadratic's unspecified output, and this function adds no check of its own.
// Thread safety: reads only its arguments.
inline std::optional<LineHits> intersect(const Line& l, const Cone& k) noexcept {
  const double sa = std::sin(k.half_angle);
  const double ca = std::cos(k.half_angle);
  const double dd = cad::math::dot(l.dir, l.dir);
  if (!(dd > 0.0)) return LineHits{};  // zero or NaN direction: no line
  const double ts = -cad::math::dot(l.origin - k.frame.origin, l.dir) / dd;
  const Point3 o = point_at(l, ts);
  const auto uv = project(k.frame, o);
  const double oa = uv[0];
  const double ob = uv[1];
  const double oh = signed_distance(k.frame, o);
  const double da = cad::math::dot(l.dir, k.frame.x_dir);
  const double db = cad::math::dot(l.dir, k.frame.y_dir);
  const double dh = cad::math::dot(l.dir, k.frame.normal);
  const double c2 = ca * ca;
  const double s2 = sa * sa;
  const double K0 = k.radius * ca + oh * sa;
  const double A = c2 * (da * da + db * db) - s2 * (dh * dh);
  const double B = 2.0 * (c2 * (oa * da + ob * db) - sa * dh * K0);
  const double C = c2 * (oa * oa + ob * ob) - K0 * K0;
  const cad::math::QuadraticRoots q = cad::math::solve_quadratic(A, B, C);
  if (q.count == -1) return std::nullopt;  // every point of the line is on the cone
  LineHits hits{q.count, {0.0, 0.0}};
  if (q.count >= 1) hits.t[0] = q.roots[0] + ts;
  if (q.count == 2) hits.t[1] = q.roots[1] + ts;
  return hits;
}

}  // namespace cad::geom
