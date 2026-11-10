// circle_plane_test.cpp — acceptance tests for T-044: intersect(Circle, Plane) and wrap_angle in
// cad/geom/circle_plane.hpp.
//
// Trigonometry comes from the C library (D-004): angles are checked within tolerances, except where
// the formulas give exact values (acos(1) = 0).
// - wrap_angle on its range;
// - axis-aligned cuts: two hits, the order and range, tangency (one hit), misses;
// - the parallel case, the strict min_extent test, NaN;
// - near tangency with an exact k: g keeps its digits;
// - random circles and planes: the hits lie on the plane, are in [0, 2pi) and ascending, and the
//   count agrees with the geometry where it is clear.
#include "cad/geom/circle_plane.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <optional>

using cad::geom::Circle;
using cad::geom::CircleHits;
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

constexpr double kPi = std::numbers::pi;

// The plane x = c: normal +X.
Plane plane_x(double c) { return Plane{Point3{c, 0, 0}, Vec3{0, 1, 0}, Vec3{0, 0, 1}, Vec3{1, 0, 0}}; }

}  // namespace

static_assert(noexcept(g::intersect(Circle{}, Plane{}, 0.0)));
static_assert(noexcept(g::wrap_angle(0.0)));

CAD_TEST(wrap_angle_range) {
  CAD_CHECK_EXACT(g::wrap_angle(0.0), 0.0);
  CAD_CHECK_EXACT(g::wrap_angle(1.0), 1.0);
  CAD_CHECK_EXACT(g::wrap_angle(-1.0), -1.0 + g::kTwoPi);
  CAD_CHECK_EXACT(g::wrap_angle(g::kTwoPi), 0.0);
  CAD_CHECK_EXACT(g::wrap_angle(7.0), 7.0 - g::kTwoPi);
  CAD_CHECK_EXACT(g::wrap_angle(-1e-300), 0.0);  // rounds up to 2pi, then wraps to 0
  CAD_CHECK_EXACT(g::wrap_angle(-g::kTwoPi), 0.0);
}

CAD_TEST(axis_aligned_cuts) {
  // The unit circle in the XY plane, cut by x = 0.5: at t = pi/3 and 5pi/3.
  const std::optional<CircleHits> h = g::intersect(Circle{}, plane_x(0.5), 0.0);
  CAD_CHECK(h.has_value());
  if (h) {
    CAD_CHECK(h->count == 2);
    CAD_CHECK_NEAR(h->t[0], kPi / 3, 1e-15);
    CAD_CHECK_NEAR(h->t[1], 5 * kPi / 3, 1e-14);
  }
  // x = -0.5: at 2pi/3 and 4pi/3.
  const std::optional<CircleHits> l = g::intersect(Circle{}, plane_x(-0.5), 0.0);
  CAD_CHECK(l.has_value());
  if (l) {
    CAD_CHECK(l->count == 2);
    CAD_CHECK_NEAR(l->t[0], 2 * kPi / 3, 1e-15);
    CAD_CHECK_NEAR(l->t[1], 4 * kPi / 3, 1e-14);
  }
  // y = 0.5 (normal +Y): at pi/6 and 5pi/6.
  const Plane py{Point3{0, 0.5, 0}, Vec3{0, 0, 1}, Vec3{1, 0, 0}, Vec3{0, 1, 0}};
  const std::optional<CircleHits> y = g::intersect(Circle{}, py, 0.0);
  CAD_CHECK(y.has_value());
  if (y) {
    CAD_CHECK(y->count == 2);
    CAD_CHECK_NEAR(y->t[0], kPi / 6, 1e-15);
    CAD_CHECK_NEAR(y->t[1], 5 * kPi / 6, 1e-15);
  }
  // The points are on the plane.
  if (h) {
    CAD_CHECK_NEAR(g::point_at(Circle{}, h->t[0]).x, 0.5, 1e-15);
    CAD_CHECK_NEAR(g::point_at(Circle{}, h->t[1]).x, 0.5, 1e-15);
  }
}

CAD_TEST(touching_and_missing) {
  // x = 1 touches at t = 0 exactly (k = 1: acos(1) = 0, phi = 0).
  const std::optional<CircleHits> t = g::intersect(Circle{}, plane_x(1.0), 0.0);
  CAD_CHECK(t.has_value());
  if (t) {
    CAD_CHECK(t->count == 1);
    CAD_CHECK_EXACT(t->t[0], 0.0);
    CAD_CHECK_EXACT(t->t[1], 0.0);
  }
  // x = -1 touches at t = pi.
  const std::optional<CircleHits> b = g::intersect(Circle{}, plane_x(-1.0), 0.0);
  CAD_CHECK(b.has_value());
  if (b) {
    CAD_CHECK(b->count == 1);
    CAD_CHECK_NEAR(b->t[0], kPi, 1e-15);
  }
  // A circle of radius 2 centred at (5, 0, 0) misses x = 2 and x = 8 is beyond it too.
  const Circle c5{Plane{Point3{5, 0, 0}, Vec3{1, 0, 0}, Vec3{0, 1, 0}, Vec3{0, 0, 1}}, 2.0};
  const std::optional<CircleHits> m1 = g::intersect(c5, plane_x(2.0), 0.0);
  CAD_CHECK(m1.has_value() && m1->count == 0);
  if (m1) CAD_CHECK(!(m1->t[0] < 0.0) && !(m1->t[0] > 0.0) && !(m1->t[1] < 0.0) && !(m1->t[1] > 0.0));
  const std::optional<CircleHits> m2 = g::intersect(c5, plane_x(8.0), 0.0);
  CAD_CHECK(m2.has_value() && m2->count == 0);
  const std::optional<CircleHits> two = g::intersect(c5, plane_x(6.0), 0.0);
  CAD_CHECK(two.has_value() && two->count == 2);
  if (two) {
    CAD_CHECK_NEAR(two->t[0], kPi / 3, 1e-15);
    CAD_CHECK_NEAR(two->t[1], 5 * kPi / 3, 1e-14);
  }
}

CAD_TEST(parallel_and_the_tolerance) {
  // The circle's own plane, and a parallel one.
  CAD_CHECK(!g::intersect(Circle{}, Plane{}, 0.0).has_value());
  const Plane up{Point3{0, 0, 3}, Vec3{1, 0, 0}, Vec3{0, 1, 0}, Vec3{0, 0, 1}};
  CAD_CHECK(!g::intersect(Circle{}, up, 0.0).has_value());
  // Radius 4, plane normal (0, 0.5, sqrt(0.75)): B = 4 * 0.5 = 2 = R exactly. Strict.
  const Plane tilted{Point3{0, 0, 0}, Vec3{1, 0, 0}, Vec3{0, std::sqrt(0.75), -0.5},
                     Vec3{0, 0.5, std::sqrt(0.75)}};
  const Circle c4{Plane{}, 4.0};
  CAD_CHECK(!g::intersect(c4, tilted, 2.0).has_value());
  const std::optional<CircleHits> ok = g::intersect(c4, tilted, 1.5);
  CAD_CHECK(ok.has_value());
  if (ok) {
    // Through the centre: the hits are opposite, at 0 and pi (phi = pi/2, g = pi/2).
    CAD_CHECK(ok->count == 2);
    CAD_CHECK_NEAR(ok->t[0], 0.0, 1e-15);
    CAD_CHECK_NEAR(ok->t[1], kPi, 1e-15);
  }
  const double nan = std::numeric_limits<double>::quiet_NaN();
  CAD_CHECK(!g::intersect(Circle{Plane{}, nan}, plane_x(0.5), 0.0).has_value());
  const std::optional<CircleHits> hn = g::intersect(Circle{}, plane_x(nan), 0.0);
  CAD_CHECK(hn.has_value() && hn->count == 0);
}

CAD_TEST(near_tangency_keeps_its_digits) {
  // Unit circle, plane x = 1 - eps: k = 1 - eps exactly and g = acos(1 - eps), about sqrt(2 eps).
  // With k exact, g keeps full relative accuracy; a form built on sqrt(1 - k * k) rounds k * k first
  // and loses digits in proportion to 1 / eps.
  for (int e = 20; e <= 50; e += 5) {
    const double eps = std::ldexp(1.0, -e);
    const std::optional<CircleHits> h = g::intersect(Circle{}, plane_x(1.0 - eps), 0.0);
    CAD_CHECK(h.has_value());
    if (!h) continue;
    CAD_CHECK(h->count == 2);
    const long double want = std::acos(1.0L - static_cast<long double>(eps));
    CAD_CHECK(std::fabs(static_cast<long double>(h->t[0]) / want - 1.0L) <= 1e-14L);
    CAD_CHECK(std::fabs((static_cast<long double>(g::kTwoPi) - static_cast<long double>(h->t[1])) / want - 1.0L) <=
              1e-14L / static_cast<long double>(h->t[0]) + 1e-14L);
  }
}

CAD_TEST(random_circles_and_planes) {
  Lcg rng{44};
  int bad = 0;
  int counts[3] = {0, 0, 0};
  for (int i = 0; i < 3000; ++i) {
    const std::optional<Plane> cf = g::make_plane(
        Point3{rng.uniform() * 50, rng.uniform() * 50, rng.uniform() * 50},
        Vec3{rng.uniform(), rng.uniform(), rng.uniform()},
        Vec3{rng.uniform(), rng.uniform(), rng.uniform()}, 1e-3);
    const std::optional<Plane> p = g::make_plane(
        Point3{rng.uniform() * 50, rng.uniform() * 50, rng.uniform() * 50},
        Vec3{rng.uniform(), rng.uniform(), rng.uniform()},
        Vec3{rng.uniform(), rng.uniform(), rng.uniform()}, 1e-3);
    if (!cf || !p) continue;
    const double r = 0.5 + (rng.uniform() + 1.0) * 30.0;
    const Circle c{*cf, r};
    const std::optional<CircleHits> h = g::intersect(c, *p, 1e-9);
    // Reference: height of the centre and the extent.
    const double hc = g::signed_distance(*p, cf->origin);
    const double ext = r * m::length(m::cross(cf->normal, p->normal));
    if (!(ext > 1e-6)) continue;
    if (!h || h->count < 0 || h->count > 2) {
      ++bad;
      continue;
    }
    ++counts[h->count];
    // Clear cases: |hc| well inside or outside the extent.
    if (std::fabs(std::fabs(hc) - ext) > 1e-6 * (1.0 + ext)) bad += h->count == (std::fabs(hc) < ext ? 2 : 0) ? 0 : 1;
    for (int k = 0; k < h->count; ++k) {
      const double t = h->t[static_cast<std::size_t>(k)];
      bad += !(t < 0.0) && t < g::kTwoPi ? 0 : 1;
      const Point3 q = g::point_at(c, t);
      // On the plane; near tangency the angle is ill-conditioned but the height is not.
      bad += std::fabs(g::signed_distance(*p, q)) <= 1e-11 * (1.0 + r + 100.0) ? 0 : 1;
    }
    if (h->count == 2) bad += h->t[0] < h->t[1] ? 0 : 1;
  }
  CAD_CHECK(counts[0] > 300);
  CAD_CHECK(counts[2] > 300);
  CAD_CHECK(bad == 0);
}
