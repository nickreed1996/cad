// plane_sphere_test.cpp — acceptance tests for T-041: intersect(Plane, Sphere) in
// cad/geom/plane_sphere.hpp.
//
// No trigonometry is involved, so exact cases are checked exactly.
// - axis-aligned cuts: centre, radius, the circle's frame (the plane's axes);
// - planes that miss, touch, or cut below min_radius; NaN;
// - near tangency: the radius keeps its digits ((r - h)(r + h), not r^2 - h^2);
// - random planes and spheres: the circle lies on both surfaces.
#include "cad/geom/plane_sphere.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>

using cad::geom::Circle;
using cad::geom::Plane;
using cad::geom::Sphere;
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

// The plane z = c with its origin at (ox, oy, c).
Plane plane_z(double c, double ox = 0.0, double oy = 0.0) {
  return Plane{Point3{ox, oy, c}, Vec3{1, 0, 0}, Vec3{0, 1, 0}, Vec3{0, 0, 1}};
}

}  // namespace

static_assert(noexcept(g::intersect(Plane{}, Sphere{}, 0.0)));

CAD_TEST(axis_aligned_cuts) {
  // Radius 5 at (1, 2, 3), cut by z = 7: h = -4, the circle has radius 3 and centre (1, 2, 7).
  const Sphere s{Plane{Point3{1, 2, 3}, Vec3{0, 1, 0}, Vec3{0, 0, 1}, Vec3{1, 0, 0}}, 5.0};
  const std::optional<Circle> c = g::intersect(plane_z(7.0, -20.0, 30.0), s, 0.0);
  CAD_CHECK(c.has_value());
  if (c) {
    CAD_CHECK_EXACT(c->radius, 3.0);
    CAD_CHECK_EXACT(c->frame.origin.x, 1.0);
    CAD_CHECK_EXACT(c->frame.origin.y, 2.0);
    CAD_CHECK_EXACT(c->frame.origin.z, 7.0);
    // The plane's axes, not the sphere's.
    CAD_CHECK_EXACT(c->frame.x_dir.x, 1.0);
    CAD_CHECK_EXACT(c->frame.y_dir.y, 1.0);
    CAD_CHECK_EXACT(c->frame.normal.z, 1.0);
    // Parameter 0 is along p.x_dir from the centre.
    const Point3 p0 = g::point_at(*c, 0.0);
    CAD_CHECK_EXACT(p0.x, 4.0);
    CAD_CHECK_EXACT(p0.y, 2.0);
    CAD_CHECK_EXACT(p0.z, 7.0);
  }
  // Below the centre: z = -1, h = 4.
  const std::optional<Circle> d = g::intersect(plane_z(-1.0), s, 0.0);
  CAD_CHECK(d.has_value());
  if (d) {
    CAD_CHECK_EXACT(d->radius, 3.0);
    CAD_CHECK_EXACT(d->frame.origin.z, -1.0);
  }
  // Through the centre: a great circle.
  const std::optional<Circle> e = g::intersect(plane_z(3.0), s, 0.0);
  CAD_CHECK(e.has_value());
  if (e) {
    CAD_CHECK_EXACT(e->radius, 5.0);
    CAD_CHECK_EXACT(e->frame.origin.z, 3.0);
  }
  // A plane whose normal points down: h changes sign, the circle does not.
  const Plane down{Point3{0, 0, 7}, Vec3{1, 0, 0}, Vec3{0, -1, 0}, Vec3{0, 0, -1}};
  const std::optional<Circle> f = g::intersect(down, s, 0.0);
  CAD_CHECK(f.has_value());
  if (f) {
    CAD_CHECK_EXACT(f->radius, 3.0);
    CAD_CHECK_EXACT(f->frame.origin.z, 7.0);
    CAD_CHECK_EXACT(f->frame.normal.z, -1.0);
  }
}

CAD_TEST(misses_touches_and_the_tolerance) {
  const Sphere s{Plane{}, 2.0};
  CAD_CHECK(!g::intersect(plane_z(3.0), s, 0.0).has_value());   // apart
  CAD_CHECK(!g::intersect(plane_z(-3.0), s, 0.0).has_value());  // apart, below
  CAD_CHECK(!g::intersect(plane_z(2.0), s, 0.0).has_value());   // touches: a point
  CAD_CHECK(!g::intersect(plane_z(-2.0), s, 0.0).has_value());
  // z = 1.6: radius sqrt(0.4 * 3.6) = 1.2 within rounding.
  const std::optional<Circle> c = g::intersect(plane_z(1.6), s, 1.0);
  CAD_CHECK(c.has_value());
  if (c) CAD_CHECK_NEAR(c->radius, 1.2, 1e-15);
  CAD_CHECK(!g::intersect(plane_z(1.6), s, 1.3).has_value());
  // Exact: radius 5, h = 4 gives exactly 3, and min_radius 3 is rejected (strict).
  const Sphere five{Plane{}, 5.0};
  CAD_CHECK(!g::intersect(plane_z(4.0), five, 3.0).has_value());
  CAD_CHECK(g::intersect(plane_z(4.0), five, 2.5).has_value());
  const double nan = std::numeric_limits<double>::quiet_NaN();
  CAD_CHECK(!g::intersect(plane_z(nan), s, 0.0).has_value());
  CAD_CHECK(!g::intersect(plane_z(0.0), Sphere{Plane{}, nan}, 0.0).has_value());
}

CAD_TEST(near_tangency_keeps_its_digits) {
  // Unit sphere; the plane z = 1 - 2^-k. The true radius is sqrt(2^-k (2 - 2^-k)), and
  // (1 - h)(1 + h) is exact here, while 1 - h*h rounds h*h first.
  for (int k = 20; k <= 50; k += 5) {
    const double eps = std::ldexp(1.0, -k);
    const double h = 1.0 - eps;
    const std::optional<Circle> c = g::intersect(plane_z(h), Sphere{}, 0.0);
    CAD_CHECK(c.has_value());
    if (!c) continue;
    const long double want = std::sqrt(ld(eps) * (2.0L - ld(eps)));
    CAD_CHECK(std::fabs(ld(c->radius) / want - 1.0L) <= 1e-15L);
  }
}

CAD_TEST(random_cuts_lie_on_both_surfaces) {
  Lcg rng{41};
  int bad = 0;
  int built = 0;
  for (int i = 0; i < 3000; ++i) {
    const std::optional<Plane> sf = g::make_plane(
        Point3{rng.uniform() * 50, rng.uniform() * 50, rng.uniform() * 50},
        Vec3{rng.uniform(), rng.uniform(), rng.uniform()},
        Vec3{rng.uniform(), rng.uniform(), rng.uniform()}, 1e-3);
    const double r = 0.5 + (rng.uniform() + 1.0) * 20.0;
    // A plane through a point at a random height in (-r, r) from the centre.
    const std::optional<Vec3> n = m::normalized(Vec3{rng.uniform(), rng.uniform(), rng.uniform()}, 1e-3);
    if (!sf || !n) continue;
    const double h = rng.uniform() * r;
    const std::optional<Plane> p = g::make_plane(
        sf->origin + *n * h, *n,
        Vec3{rng.uniform(), rng.uniform(), rng.uniform()}, 1e-3);
    if (!p) continue;
    const Sphere s{*sf, r};
    const std::optional<Circle> c = g::intersect(*p, s, 1e-9);
    const double rr = std::sqrt((r - std::fabs(h)) * (r + std::fabs(h)));
    if (!(rr > 1e-6)) continue;
    if (!c) {
      ++bad;
      continue;
    }
    ++built;
    const double tol = 1e-12 * (1.0 + r + 100.0);
    bad += std::fabs(c->radius - rr) <= tol ? 0 : 1;
    bad += std::fabs(g::signed_distance(*p, c->frame.origin)) <= tol ? 0 : 1;
    for (const double t : {0.0, 1.0, 2.5, 4.0, 5.5}) {
      const Point3 q = g::point_at(*c, t);
      bad += std::fabs(g::signed_distance(*p, q)) <= tol ? 0 : 1;
      bad += std::fabs(g::signed_distance(s, q)) <= tol ? 0 : 1;
    }
  }
  CAD_CHECK(built > 2500);
  CAD_CHECK(bad == 0);
}
