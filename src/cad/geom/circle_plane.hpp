// circle_plane.hpp — the points where a circle crosses a plane, given as circle parameters (angles):
// the edge of a hole cut by a flat face, a fillet edge meeting a step (SPEC.md §13 "intersections").
// A circular edge trimmed by a planar face is one of the commonest cases in the boolean operations,
// and the pair is cheap here — one acos, no quadratic to solve.
//
// Method. With h = signed_distance(p, c.frame.origin), the height of the circle's centre above p, and
//   A = c.radius * cad::math::dot(c.frame.x_dir, p.normal)
//   B = c.radius * cad::math::dot(c.frame.y_dir, p.normal)
// the heights the circle's two frame axes reach, the height above p of the circle's point at angle t
// (point_at(c, t)) is H(t) = h + A cos t + B sin t. Writing
//   R = std::sqrt(A * A + B * B)   and   phi = std::atan2(B, A)
// turns A cos t + B sin t into R cos(t - phi), so the height is zero where
//   k = -h / R = cos(t - phi),  g = std::acos(k) in [0, pi],  t = phi -+ g.
// Near k = +-1 the acos amplifies whatever error k already carries. That is the conditioning of the
// problem — an almost-touching circle — and no formula avoids it; one built on std::sqrt(1 - k * k)
// would add its own rounding on top, so none is used.
//
// Result. The hits are parameters for point_at(c, t) in [0, 2pi), ascending for count 2, the range and
// direction the rest of "cad/geom/circle.hpp" uses; wrap_angle is what maps an angle into it. count is
// 0, 1 or 2 and the unused entries of t stay 0.0.
//
// Tangency. The touch is tested as s = (1 - k) * (1 + k), which is 0 exactly when k is -1 or 1 and so
// needs no floating-point equality; such a k gives count 1, the double root reported once. The sign of
// s is exact for the doubles the arithmetic produced, not for the circle and plane the caller meant, so
// a circle meant to touch can come out as 0 hits or as 2 hits close together. A caller that needs
// tolerance-based tangency compares the two t values itself.
//
// The parallel case. R is what the method divides by, so min_extent >= 0 is the caller's tolerance on
// it: R at or below min_extent gives std::nullopt, meaning the circle is parallel to the plane within
// that tolerance and either lies in it or never meets it. For unit frame axes and a unit plane normal
// R is the radius times |sin| of the angle between the circle's plane and p, which makes min_extent a
// length — 0 rejects only exactly parallel circles. The test is strict and written with ! so a NaN
// fails it, and nothing here re-normalizes the frame or the normal.
//
// Reproducibility. The trigonometry (std::atan2 and std::acos) comes from the platform's C library and
// may differ in the last bit between C libraries, so hits agree across platforms within a tolerance,
// not bit for bit (docs/decisions/D-004). Everything else is evaluated in the fixed order written in
// the function body.
#pragma once

#include <array>
#include <cmath>
#include <optional>

#include "cad/geom/circle.hpp"
#include "cad/geom/plane.hpp"
#include "cad/math/vec3.hpp"

namespace cad::geom {

// The points where a circle meets a plane. count is 0, 1 or 2, and the first count entries of t are
// circle parameters for point_at(circle, t[i]) in [0, 2pi), ascending; the rest stay 0.0. count 1 is a
// circle touching the plane — a double root, reported once.
struct CircleHits {
  int count = 0;
  std::array<double, 2> t{0.0, 0.0};
};

// x mapped into [0, 2pi), for x in [-2pi, 2pi], following exactly:
//   if (x < 0.0) x = x + kTwoPi;
//   if (!(x < kTwoPi)) x = x - kTwoPi;
//   return x;
// In: x an angle in radians, expected within [-2pi, 2pi]; one value outside that range comes back
// reduced by only one period.
// Out: the angle in [0, 2pi) — a negative x that rounds up to kTwoPi comes back as 0.0, and so does
// x = kTwoPi or x = -kTwoPi. A NaN input stays NaN: the second test is written with ! so NaN fails it
// and the subtraction returns NaN again.
// Thread safety: pure.
inline double wrap_angle(double x) noexcept {
  if (x < 0.0) x = x + kTwoPi;
  if (!(x < kTwoPi)) x = x - kTwoPi;
  return x;
}

// The parameters where circle c crosses plane p, evaluated in the fixed order below (a, b and r are
// A, B and R of this file's header comment):
//   h = signed_distance(p, c.frame.origin)
//   a = c.radius * cad::math::dot(c.frame.x_dir, p.normal)
//   b = c.radius * cad::math::dot(c.frame.y_dir, p.normal)
//   r = std::sqrt(a * a + b * b)
//   if (!(r > min_extent)) return std::nullopt;                   // parallel within the tolerance
//   k = -h / r
//   if (!(k >= -1.0 && k <= 1.0)) return CircleHits{};            // misses (or NaN): count 0
//   phi = std::atan2(b, a)
//   s = (1.0 - k) * (1.0 + k)
//   g = std::acos(k)
//   if (!(s > 0.0)) return CircleHits{1, {wrap_angle(phi + g), 0.0}};  // touches: k is -1 or 1
//   t1 = wrap_angle(phi - g); t2 = wrap_angle(phi + g)
//   return t1 < t2 ? CircleHits{2, {t1, t2}} : CircleHits{2, {t2, t1}}
// In: c the circle, its frame used as given; p the plane, infinite; min_extent >= 0 the caller's
// tolerance on r, a length for unit frame axes and a unit plane normal.
// Out: the CircleHits of the crossing parameters, in [0, 2pi) and ascending for count 2, or
// std::nullopt when the circle is parallel to the plane within min_extent.
// Edge cases: a circle whose centre is a distance from p that no point of it reaches gives count 0.
// A NaN that reaches r (in c.radius, c.frame.x_dir, c.frame.y_dir or p.normal) or a NaN min_extent
// gives std::nullopt; a NaN only in h (in c.frame.origin or p.origin) makes k NaN and gives count 0.
// p.x_dir and p.y_dir are not read. count 1 means k came out exactly -1 or 1.
// Thread safety: reads only its arguments.
inline std::optional<CircleHits> intersect(const Circle& c, const Plane& p,
                                           double min_extent) noexcept {
  const double h = signed_distance(p, c.frame.origin);
  const double a = c.radius * cad::math::dot(c.frame.x_dir, p.normal);
  const double b = c.radius * cad::math::dot(c.frame.y_dir, p.normal);
  const double r = std::sqrt(a * a + b * b);
  if (!(r > min_extent)) return std::nullopt;  // parallel within the tolerance, or NaN
  const double k = -h / r;
  if (!(k >= -1.0 && k <= 1.0)) return CircleHits{};  // misses, or NaN
  const double phi = std::atan2(b, a);
  const double s = (1.0 - k) * (1.0 + k);
  const double g = std::acos(k);
  if (!(s > 0.0)) return CircleHits{1, {wrap_angle(phi + g), 0.0}};  // k is -1 or 1
  const double t1 = wrap_angle(phi - g);
  const double t2 = wrap_angle(phi + g);
  return t1 < t2 ? CircleHits{2, {t1, t2}} : CircleHits{2, {t2, t1}};
}

}  // namespace cad::geom
