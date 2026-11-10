// ellipse_test.cpp — acceptance tests for T-046: Ellipse in cad/geom/ellipse.hpp.
//
// Trigonometry comes from the C library (D-004), so values that depend on sin or cos are checked
// within explicit tolerances; t = 0 and the non-trigonometric parts (foci) are checked exactly.
// - make_ellipse: the axis tests, a circle allowed, non-finite axes;
// - evaluation on a rotated, offset ellipse; the eccentric angle is not the polar angle;
// - derivatives against finite differences, second derivative = -(point - centre);
// - foci: exact positions, and the sum of distances to them is 2a on random ellipses.
#include "cad/geom/ellipse.hpp"
#include "cad_test.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numbers>
#include <optional>

using cad::geom::Ellipse;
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

// Semi-axes 5 and 3, centred at (0, 0, 5); x_dir +Y, y_dir +Z, normal +X.
Ellipse x_ellipse() { return Ellipse{Plane{Point3{0, 0, 5}, Vec3{0, 1, 0}, Vec3{0, 0, 1}, Vec3{1, 0, 0}}, 5.0, 3.0}; }

}  // namespace

static_assert(noexcept(g::make_ellipse(Plane{}, 2.0, 1.0, 0.0)));
static_assert(noexcept(g::point_at(Ellipse{}, 0.0)));
static_assert(noexcept(g::derivative(Ellipse{}, 0.0)));
static_assert(noexcept(g::second_derivative(Ellipse{}, 0.0)));
static_assert(noexcept(g::foci(Ellipse{})));

CAD_TEST(defaults) {
  const Ellipse e;
  CAD_CHECK_EXACT(e.major, 2.0);
  CAD_CHECK_EXACT(e.minor, 1.0);
  const Point3 p = g::point_at(e, 0.0);
  CAD_CHECK_EXACT(p.x, 2.0);
  CAD_CHECK_EXACT(p.y, 0.0);
  CAD_CHECK_EXACT(p.z, 0.0);
}

CAD_TEST(make_ellipse_checks_the_axes) {
  CAD_CHECK(g::make_ellipse(Plane{}, 5.0, 3.0, 0.0).has_value());
  CAD_CHECK(g::make_ellipse(Plane{}, 3.0, 3.0, 0.0).has_value());   // a circle
  CAD_CHECK(!g::make_ellipse(Plane{}, 3.0, 5.0, 0.0).has_value());  // minor > major
  CAD_CHECK(!g::make_ellipse(Plane{}, 5.0, 0.0, 0.0).has_value());
  CAD_CHECK(!g::make_ellipse(Plane{}, 5.0, -1.0, 0.0).has_value());
  CAD_CHECK(!g::make_ellipse(Plane{}, 5.0, 0.5, 0.5).has_value());  // strict
  CAD_CHECK(g::make_ellipse(Plane{}, 5.0, 0.5, 0.25).has_value());
  const double inf = std::numeric_limits<double>::infinity();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  CAD_CHECK(!g::make_ellipse(Plane{}, inf, 1.0, 0.0).has_value());
  CAD_CHECK(!g::make_ellipse(Plane{}, nan, 1.0, 0.0).has_value());
  CAD_CHECK(!g::make_ellipse(Plane{}, 5.0, nan, 0.0).has_value());
  CAD_CHECK(!g::make_ellipse(Plane{}, inf, inf, 0.0).has_value());
}

CAD_TEST(evaluation_on_a_rotated_ellipse) {
  const Ellipse e = x_ellipse();
  const Point3 p = g::point_at(e, 0.0);
  CAD_CHECK_EXACT(p.x, 0.0);
  CAD_CHECK_EXACT(p.y, 5.0);
  CAD_CHECK_EXACT(p.z, 5.0);
  const Vec3 d0 = g::derivative(e, 0.0);
  CAD_CHECK_EXACT(d0.z, 3.0);
  CAD_CHECK_NEAR(d0.y, 0.0, 0.0);
  const Vec3 s0 = g::second_derivative(e, 0.0);
  CAD_CHECK_EXACT(s0.y, -5.0);
  // t = pi/2: the end of the minor axis, along y_dir (+Z).
  const Point3 q = g::point_at(e, kPi / 2);
  CAD_CHECK_NEAR(q.y, 0.0, 1e-15);
  CAD_CHECK_NEAR(q.z, 8.0, 1e-15);
  const Vec3 dq = g::derivative(e, kPi / 2);
  CAD_CHECK_NEAR(dq.y, -5.0, 1e-15);
  CAD_CHECK_NEAR(dq.z, 0.0, 1e-15);
  // The eccentric angle is not the polar angle: at t = pi/4 the point is (5, 3) / sqrt(2) in the
  // frame, at polar angle atan(3/5), not pi/4.
  const Point3 r = g::point_at(e, kPi / 4);
  CAD_CHECK_NEAR(r.y, 5.0 * std::sqrt(0.5), 1e-14);
  CAD_CHECK_NEAR(r.z - 5.0, 3.0 * std::sqrt(0.5), 1e-14);
  CAD_CHECK_NEAR(std::atan2(r.z - 5.0, r.y), std::atan(0.6), 1e-14);
}

CAD_TEST(foci) {
  // a = 5, b = 3: c = sqrt(2 * 8) = 4, exactly.
  const std::array<Point3, 2> f = g::foci(x_ellipse());
  CAD_CHECK_EXACT(f[0].x, 0.0);
  CAD_CHECK_EXACT(f[0].y, -4.0);
  CAD_CHECK_EXACT(f[0].z, 5.0);
  CAD_CHECK_EXACT(f[1].y, 4.0);
  // A circle: both foci are the centre.
  const std::array<Point3, 2> c = g::foci(Ellipse{Plane{}, 3.0, 3.0});
  CAD_CHECK_EXACT(c[0].x, 0.0);
  CAD_CHECK_EXACT(c[1].x, 0.0);
  // Nearly a circle: (a - b)(a + b) keeps the digits that a * a - b * b loses.
  const double b = 1.0 - 0x1.0p-30;
  const std::array<Point3, 2> n = g::foci(Ellipse{Plane{}, 1.0, b});
  const long double want = std::sqrt(static_cast<long double>(0x1.0p-30) * (2.0L - static_cast<long double>(0x1.0p-30)));
  CAD_CHECK(std::fabs(static_cast<long double>(n[1].x) / want - 1.0L) <= 1e-15L);
}

CAD_TEST(random_ellipses_are_consistent) {
  Lcg rng{46};
  int bad = 0;
  int built = 0;
  for (int i = 0; i < 1000; ++i) {
    const std::optional<Plane> pl = g::make_plane(
        Point3{rng.uniform() * 100, rng.uniform() * 100, rng.uniform() * 100},
        Vec3{rng.uniform(), rng.uniform(), rng.uniform()},
        Vec3{rng.uniform(), rng.uniform(), rng.uniform()}, 1e-3);
    if (!pl) continue;
    const double b = 0.5 + (rng.uniform() + 1.0) * 10.0;
    const double a = b + (rng.uniform() + 1.0) * 10.0;
    const std::optional<Ellipse> e = g::make_ellipse(*pl, a, b, 1e-9);
    if (!e) {
      ++bad;
      continue;
    }
    ++built;
    const double t = rng.uniform() * 10.0;
    const Point3 p = g::point_at(*e, t);
    const double tol = 1e-12 * (1.0 + a + 200.0);
    // In the plane, on the ellipse: (u/a)^2 + (v/b)^2 = 1, and |PF1| + |PF2| = 2a.
    bad += std::fabs(g::signed_distance(*pl, p)) <= tol ? 0 : 1;
    const std::array<double, 2> uv = g::project(*pl, p);
    const double q = (uv[0] / a) * (uv[0] / a) + (uv[1] / b) * (uv[1] / b);
    bad += std::fabs(q - 1.0) <= 1e-12 ? 0 : 1;
    const std::array<Point3, 2> f = g::foci(*e);
    bad += std::fabs(m::distance(p, f[0]) + m::distance(p, f[1]) - 2.0 * a) <= tol ? 0 : 1;
    // Derivatives against central differences; the second derivative points back at the centre.
    const double h = 1e-5;
    const Vec3 fd = (g::point_at(*e, t + h) - g::point_at(*e, t - h)) / (2 * h);
    bad += m::approx_equal(fd, g::derivative(*e, t), 1e-6 * a + 1e-6) ? 0 : 1;
    const Vec3 fs = (g::derivative(*e, t + h) - g::derivative(*e, t - h)) / (2 * h);
    bad += m::approx_equal(fs, g::second_derivative(*e, t), 1e-6 * a + 1e-6) ? 0 : 1;
    bad += m::approx_equal(g::second_derivative(*e, t), pl->origin - p, tol) ? 0 : 1;
    // The derivative is in the plane.
    bad += std::fabs(m::dot(g::derivative(*e, t), pl->normal)) <= tol ? 0 : 1;
  }
  CAD_CHECK(built > 900);
  CAD_CHECK(bad == 0);
}
