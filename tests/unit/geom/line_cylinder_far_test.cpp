// line_cylinder_far_test.cpp — acceptance tests for T-038: intersect(Line, Cylinder) solves from the
// closest approach (docs/decisions/D-008), and LineHits lives in cad/geom/line_hits.hpp.
//
// - far origins, near tangency, axis-aligned: against a closed form in long double;
// - far origins, near tangency, random oblique lines and cylinders: against a long double reference;
// - a NaN in the origin gives count 0.
// The plain quadratic from the origin (T-036) fails the far cases by orders of magnitude.
#include "cad/geom/line_cylinder.hpp"
#include "cad/geom/line_hits.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>

using cad::geom::Cylinder;
using cad::geom::Line;
using cad::geom::LineHits;
using cad::geom::Plane;
using cad::math::Point3;
using cad::math::Vec3;
namespace g = cad::geom;
namespace m = cad::math;

namespace {

struct Lcg {
  std::uint64_t s;
  double uniform() {  // in [-1, 1)
    s = s * 6364136223846793005ULL + 1442695040888963407ULL;
    return static_cast<double>(s >> 11) * 0x1.0p-52 - 1.0;
  }
};

long double ld(double x) { return static_cast<long double>(x); }

}  // namespace

static_assert(sizeof(LineHits) >= sizeof(int) + 2 * sizeof(double));

CAD_TEST(far_origin_near_tangent_axis_aligned) {
  // Unit cylinder around Z; the line y = h, z = 0 along +X, starting at x = -D. Hits at
  // t = D -+ sqrt(1 - h^2).
  int cases = 0;
  for (const double D : {1e3, 3e4, 1e5}) {
    for (const double h : {0.5, 0.999, 0.999999, 0.99999999}) {
      const std::optional<LineHits> r = g::intersect(Line{Point3{-D, h, 0}, Vec3{1, 0, 0}}, Cylinder{}, 0.0);
      CAD_CHECK(r.has_value());
      if (!r) continue;
      CAD_CHECK(r->count == 2);
      const long double half = std::sqrt(1.0L - ld(h) * ld(h));
      const long double tol = 1e-13L * ld(D);
      CAD_CHECK(std::fabs(ld(r->t[0]) - (ld(D) - half)) <= tol);
      CAD_CHECK(std::fabs(ld(r->t[1]) - (ld(D) + half)) <= tol);
      ++cases;
    }
  }
  CAD_CHECK(cases == 12);
}

CAD_TEST(far_origin_near_tangent_random) {
  Lcg rng{38};
  int bad = 0;
  int tested = 0;
  for (int i = 0; i < 2000; ++i) {
    const std::optional<Plane> pl = g::make_plane(
        Point3{rng.uniform() * 100, rng.uniform() * 100, rng.uniform() * 100},
        Vec3{rng.uniform(), rng.uniform(), rng.uniform()},
        Vec3{rng.uniform(), rng.uniform(), rng.uniform()}, 1e-3);
    if (!pl) continue;
    const double r = 0.5 + (rng.uniform() + 1.0) * 10.0;
    const Cylinder c{*pl, r};
    // A closest-approach point P at distance h = r (1 - gap) from the axis, at angle phi and height z.
    const double phi = rng.uniform() * 3.0;
    const double gap = std::pow(10.0, -2.0 - 6.0 * (rng.uniform() + 1.0) / 2.0);  // 1e-2 .. 1e-8
    const double h = r * (1.0 - gap);
    const Vec3 radial = pl->x_dir * std::cos(phi) + pl->y_dir * std::sin(phi);
    const Vec3 tangent = pl->x_dir * -std::sin(phi) + pl->y_dir * std::cos(phi);
    const Point3 p = pl->origin + radial * h + pl->normal * (rng.uniform() * 50.0);
    // Direction: the tangent tilted toward the axis by up to 60 degrees (perpendicular to radial).
    const double tilt = rng.uniform() * 1.0;
    const Vec3 dir = tangent * std::cos(tilt) + pl->normal * std::sin(tilt);
    const double D = r * std::pow(10.0, 3.0 + (rng.uniform() + 1.0));  // 1e3 r .. 1e5 r
    const std::optional<Line> l = g::make_line(p - dir * D, dir, 1e-3);
    if (!l) continue;
    // Reference: the same closest-approach formulas in long double from the same doubles.
    const Vec3 w = l->origin - pl->origin;
    const long double oa = ld(w.x) * ld(pl->x_dir.x) + ld(w.y) * ld(pl->x_dir.y) + ld(w.z) * ld(pl->x_dir.z);
    const long double ob = ld(w.x) * ld(pl->y_dir.x) + ld(w.y) * ld(pl->y_dir.y) + ld(w.z) * ld(pl->y_dir.z);
    const long double da =
        ld(l->dir.x) * ld(pl->x_dir.x) + ld(l->dir.y) * ld(pl->x_dir.y) + ld(l->dir.z) * ld(pl->x_dir.z);
    const long double db =
        ld(l->dir.x) * ld(pl->y_dir.x) + ld(l->dir.y) * ld(pl->y_dir.y) + ld(l->dir.z) * ld(pl->y_dir.z);
    const long double a = da * da + db * db;
    const long double t0 = -(oa * da + ob * db) / a;
    const long double fa = oa + da * t0;
    const long double fb = ob + db * t0;
    const long double e = ld(r) * ld(r) - (fa * fa + fb * fb);
    if (!(e > 0.0L)) continue;
    const long double s = std::sqrt(e / a);
    const std::optional<LineHits> hit = g::intersect(*l, c, 1e-6);
    ++tested;
    if (!hit || hit->count != 2) {
      ++bad;
      continue;
    }
    // Near tangency s is ill-conditioned (ds = de / (2 s a)); the shifted form stays near 1e-12 D
    // here, the T-036 form reaches 1.5e-8 D.
    const long double tol = 1e-11L * ld(D);
    bad += std::fabs(ld(hit->t[0]) - (t0 - s)) <= tol ? 0 : 1;
    bad += std::fabs(ld(hit->t[1]) - (t0 + s)) <= tol ? 0 : 1;
  }
  CAD_CHECK(tested > 1500);
  CAD_CHECK(bad == 0);
}

CAD_TEST(nan_origin_gives_no_hits) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const std::optional<LineHits> r = g::intersect(Line{Point3{nan, 0, 0}, Vec3{1, 0, 0}}, Cylinder{}, 0.0);
  CAD_CHECK(r.has_value());
  if (r) CAD_CHECK(r->count == 0);
  const std::optional<LineHits> rr = g::intersect(Line{Point3{-5, 0, 0}, Vec3{1, 0, 0}}, Cylinder{Plane{}, nan}, 0.0);
  CAD_CHECK(rr.has_value());
  if (rr) CAD_CHECK(rr->count == 0);
}
