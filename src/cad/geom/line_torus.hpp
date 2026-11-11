// line_torus.hpp — the up to four points where a line crosses a torus: the probe through a rounded
// inside or outside corner of a revolved profile, and the ray against a torus face (SPEC.md §13
// "intersections"). See "cad/geom/torus.hpp" for the surface and "cad/geom/line.hpp" for the line.
//
// Method. As for the sphere (see "cad/geom/line_sphere.hpp" and docs/decisions/D-008) the line is
// solved from its point of closest approach to the torus centre instead of from its own origin,
// which is what keeps a far-away origin from costing digits. With w the offset of the line's origin
// from the centre, a the squared length of the direction, t0 the parameter of the closest approach
// and p the offset of that point from the centre,
//   w  = l.origin - tor.frame.origin
//   a  = dot(l.dir, l.dir)
//   t0 = -dot(w, l.dir) / a
//   p  = w + l.dir * t0
// the point of the line at parameter t = t0 + s is P(s) = p + l.dir * s. Write that point in the
// torus frame as (Px, Py, Pz), and let R = tor.major and r = tor.minor. The torus is the set of
// points where
//   (|P|^2 + R^2 - r^2)^2 = 4 R^2 (Px^2 + Py^2),
// and substituting P(s) gives two quadratic expressions in s:
//   |P(s)|^2          = aa s^2 + 2 b s + (px^2 + py^2 + pz^2)
//   Px(s)^2 + Py(s)^2 = e  s^2 + 2 f s + (px^2 + py^2)
// with aa = dx^2 + dy^2 + dz^2, b = dot(p, l.dir), e = dx^2 + dy^2, f = px dx + py dy (dx, dy, dz
// the frame components of l.dir). For an orthonormal frame aa equals a. Substituting and collecting
// with k = (px^2 + py^2 + pz^2) + (R^2 - r^2) and q = 4 R^2,
//   (k + 2 b s + aa s^2)^2 - q (g + 2 f s + e s^2) = 0,   g = px^2 + py^2,
// which is a quartic in s: the c of the function body, in the order c[0] + c[1] s + ... + c[4] s^4.
// A quartic has at most four real roots, which is why LineTorusHits has room for four hits.
//
// Which interval. cad::math::poly_roots_in wants a closed interval, and the one used here holds
// every hit. A point P(s) of the line has |P| >= |D| |s|, where |D| = std::sqrt(aa) is the length of
// the direction, because the offset p of the closest approach is perpendicular to l.dir up to
// rounding, so |P|^2 = |p|^2 + (|D| s)^2 >= (|D| s)^2. Every point of the torus has |P| <= R + r:
// the tube's centre line is at distance R from the centre and the tube radius is r. Hence every hit
// has |s| <= (R + r) / |D|, and the interval solved is [-bound, bound] with bound twice that.
//
// Tangency. A line that only touches the torus meets it in a root of even multiplicity, where the
// quartic keeps the same sign on both sides. cad::math::poly_roots_in reports a root from a sign
// change between the ends of a monotone piece, or from a computed value that is exactly 0, so such a
// root can be missed unless a breakpoint or a bisection midpoint lands exactly on it (the "Known
// limit" section of "cad/math/poly_roots.hpp"). A caller that needs tangency detects it separately,
// as docs/decisions/D-008 does for the line-cylinder intersection.
//
// The parameter. The hits are t values for point_at(l, t) (see "cad/geom/line.hpp"), so t is in
// units of |l.dir| — a signed distance along the line measured from l.origin when l.dir is unit
// length. l.dir need not be unit. A hit may be negative, which puts it behind the origin.
//
// Reproducibility. No trigonometry is used: only + - * / and std::sqrt, which are exact or correctly
// rounded, plus cad::math::poly_roots_in, which uses only those and std::fabs (exact). Every expression
// is evaluated in the order written in the function body, so a given line and torus give
// bit-identical hits in every build (docs/decisions/D-004).
//
// NaN and infinity. A direction whose squared length a is not greater than 0 — a zero direction, or
// a NaN in any component of it — is not a line and gives count 0 before anything else is computed. A
// NaN or an infinity in any other input (l.origin, the frame, either radius) reaches the coefficients
// or the bound, where the std::isfinite test below gives count 0. The same test also refuses a
// degenerate frame whose aa is 0, whose bound is then not a finite number.
#pragma once

#include <array>
#include <cmath>
#include <cstddef>

#include "cad/geom/line.hpp"
#include "cad/geom/torus.hpp"
#include "cad/math/poly_roots.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"

namespace cad::geom {

// Where a line meets a torus: count is 0 to 4, and the first count entries of t are the line
// parameters of the meeting points (point_at(line, t[i])), ascending; the rest stay 0.0.
struct LineTorusHits {
  int count = 0;
  std::array<double, 4> t{0.0, 0.0, 0.0, 0.0};
};

// The points where line l crosses torus tor, in the fixed order below — x, y, n are
// tor.frame.x_dir, tor.frame.y_dir and tor.frame.normal, R = tor.major, r = tor.minor and dot is
// cad::math::dot:
//   w = l.origin - tor.frame.origin
//   a = dot(l.dir, l.dir)
//   if (!(a > 0.0)) return LineTorusHits{};                   // zero or NaN direction: no line
//   t0 = -dot(w, l.dir) / a                                   // closest approach to the centre
//   p = w + l.dir * t0
//   px = dot(p, x), py = dot(p, y), pz = dot(p, n)
//   dx = dot(l.dir, x), dy = dot(l.dir, y), dz = dot(l.dir, n)
//   aa = dx * dx + dy * dy + dz * dz
//   b = px * dx + py * dy + pz * dz
//   k = (px * px + py * py + pz * pz) + (R * R - r * r)
//   e = dx * dx + dy * dy
//   f = px * dx + py * dy
//   g = px * px + py * py
//   q = 4.0 * R * R
//   c = {k * k - q * g,                                       // c[i]: coefficient of s^i
//        4.0 * b * k - 2.0 * q * f,
//        4.0 * b * b + 2.0 * aa * k - q * e,
//        4.0 * aa * b,
//        aa * aa}
//   bound = 2.0 * (R + r) / std::sqrt(aa)
//   if any of c[0..4] or bound is not finite (std::isfinite), return LineTorusHits{}
//   roots = cad::math::poly_roots_in(c, 4, -bound, bound)
//   return count = roots.count with t[i] = t0 + roots.roots[i] for the first roots.count entries;
//   the remaining entries stay 0.0
// In: l any line — unit dir is not required, and t is then in units of |l.dir|; tor a torus as
// make_torus builds it, with an orthonormal frame. |l.dir| must lie between 1e-100 and 1e100, so
// that aa * aa, the leading coefficient poly_roots_in requires as a nonzero normal double, is one.
// Out: the meeting parameters, ascending; a returned t may be negative. The interval [-bound, bound]
// solved for s holds every hit (file header).
// Edge cases: a direction whose squared length is not greater than 0 (zero, or a NaN component), and
// a NaN or an infinity in any other input, give count 0; a tangent line gives a double root that
// poly_roots_in can miss (file header).
// Thread safety: reads only its arguments.
inline LineTorusHits intersect(const Line& l, const Torus& tor) noexcept {
  const cad::math::Vec3 w = l.origin - tor.frame.origin;
  const double a = cad::math::dot(l.dir, l.dir);
  if (!(a > 0.0)) return LineTorusHits{};  // zero or NaN direction: no line
  const double t0 = -cad::math::dot(w, l.dir) / a;
  const cad::math::Vec3 p = w + l.dir * t0;
  const double px = cad::math::dot(p, tor.frame.x_dir);
  const double py = cad::math::dot(p, tor.frame.y_dir);
  const double pz = cad::math::dot(p, tor.frame.normal);
  const double dx = cad::math::dot(l.dir, tor.frame.x_dir);
  const double dy = cad::math::dot(l.dir, tor.frame.y_dir);
  const double dz = cad::math::dot(l.dir, tor.frame.normal);
  const double R = tor.major;
  const double r = tor.minor;
  const double aa = dx * dx + dy * dy + dz * dz;
  const double b = px * dx + py * dy + pz * dz;
  const double k = (px * px + py * py + pz * pz) + (R * R - r * r);
  const double e = dx * dx + dy * dy;
  const double f = px * dx + py * dy;
  const double g = px * px + py * py;
  const double q = 4.0 * R * R;
  const std::array<double, 5> c{k * k - q * g,
                                 4.0 * b * k - 2.0 * q * f,
                                 4.0 * b * b + 2.0 * aa * k - q * e,
                                 4.0 * aa * b,
                                 aa * aa};
  const double bound = 2.0 * (R + r) / std::sqrt(aa);
  if (!std::isfinite(bound)) return LineTorusHits{};
  for (const double ci : c) {
    if (!std::isfinite(ci)) return LineTorusHits{};
  }
  const cad::math::PolyRoots roots = cad::math::poly_roots_in(c, 4, -bound, bound);
  LineTorusHits out;
  out.count = roots.count;
  for (std::size_t i = 0; i < static_cast<std::size_t>(roots.count); ++i) {
    out.t[i] = t0 + roots.roots[i];
  }
  return out;
}

}  // namespace cad::geom
