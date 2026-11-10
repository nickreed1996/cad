// circle_test.cpp — acceptance tests for T-034: Circle in cad/geom/circle.hpp.
//
// Trigonometry comes from the C library (D-004), so values that depend on sin, cos or atan2 are
// checked within explicit tolerances; only t = 0 (cos 0 = 1, sin 0 = 0 exactly in every C library)
// and the non-trigonometric parts are checked exactly.
// - make_circle: the strict radius test, non-finite radius;
// - evaluation: points on the circle, in its plane, the angle convention (x toward y);
// - derivatives: against central finite differences, perpendicular to the radius, the second
//   derivative pointing at the centre;
// - project / closest_point: angle range [0, 2pi), the axis case, off-plane points, the 2pi wrap.
#include "cad/geom/circle.hpp"
#include "cad_test.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numbers>
#include <optional>

using cad::geom::Circle;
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

// The circle of radius 2 in the plane x = 1 (normal +X), x_dir +Y, y_dir +Z: points (1, 2cos t, 2sin t).
Circle yz_circle() {
  const Plane p{Point3{1, 0, 0}, Vec3{0, 1, 0}, Vec3{0, 0, 1}, Vec3{1, 0, 0}};
  return Circle{p, 2.0};
}

// Smallest difference between two angles, modulo 2pi.
double angle_diff(double a, double b) {
  double d = std::fmod(std::fabs(a - b), g::kTwoPi);
  return d > kPi ? g::kTwoPi - d : d;
}

}  // namespace

static_assert(noexcept(g::make_circle(Plane{}, 1.0, 0.0)));
static_assert(noexcept(g::point_at(Circle{}, 0.0)));
static_assert(noexcept(g::derivative(Circle{}, 0.0)));
static_assert(noexcept(g::second_derivative(Circle{}, 0.0)));
static_assert(noexcept(g::project(Circle{}, Point3{}, 0.0)));
static_assert(noexcept(g::closest_point(Circle{}, Point3{}, 0.0)));

CAD_TEST(defaults_and_constant) {
  const Circle c;
  CAD_CHECK_EXACT(c.radius, 1.0);
  CAD_CHECK_EXACT(c.frame.normal.z, 1.0);
  static_assert(!(g::kTwoPi < 2.0 * std::numbers::pi) && !(g::kTwoPi > 2.0 * std::numbers::pi));
  const Point3 p = g::point_at(c, 0.0);  // cos 0 = 1, sin 0 = 0 exactly
  CAD_CHECK_EXACT(p.x, 1.0);
  CAD_CHECK_EXACT(p.y, 0.0);
  CAD_CHECK_EXACT(p.z, 0.0);
}

CAD_TEST(make_circle_checks_the_radius) {
  CAD_CHECK(g::make_circle(Plane{}, 2.0, 0.0).has_value());
  CAD_CHECK(!g::make_circle(Plane{}, 0.0, 0.0).has_value());   // strict: 0 > 0 is false
  CAD_CHECK(!g::make_circle(Plane{}, -1.0, 0.0).has_value());
  CAD_CHECK(!g::make_circle(Plane{}, 0.5, 0.5).has_value());
  CAD_CHECK(g::make_circle(Plane{}, 0.5, 0.25).has_value());
  CAD_CHECK(!g::make_circle(Plane{}, std::numeric_limits<double>::infinity(), 0.0).has_value());
  CAD_CHECK(!g::make_circle(Plane{}, std::numeric_limits<double>::quiet_NaN(), 0.0).has_value());
  const std::optional<Circle> c = g::make_circle(yz_circle().frame, 3.0, 0.0);
  CAD_CHECK(c.has_value() && !(c->radius < 3.0) && !(c->radius > 3.0) &&
            !(c->frame.origin.x < 1.0) && !(c->frame.origin.x > 1.0));
}

CAD_TEST(evaluation_follows_the_frame) {
  const Circle c = yz_circle();
  const Point3 p0 = g::point_at(c, 0.0);
  CAD_CHECK_EXACT(p0.x, 1.0);
  CAD_CHECK_EXACT(p0.y, 2.0);
  CAD_CHECK_EXACT(p0.z, 0.0);
  // A quarter turn goes from x_dir (+Y) toward y_dir (+Z).
  const Point3 p1 = g::point_at(c, kPi / 2);
  CAD_CHECK_NEAR(p1.x, 1.0, 1e-15);
  CAD_CHECK_NEAR(p1.y, 0.0, 1e-15);
  CAD_CHECK_NEAR(p1.z, 2.0, 1e-15);
  const Point3 p2 = g::point_at(c, kPi);
  CAD_CHECK_NEAR(p2.y, -2.0, 1e-15);
  CAD_CHECK_NEAR(p2.z, 0.0, 1e-15);
  const Point3 p3 = g::point_at(c, -kPi / 2);
  CAD_CHECK_NEAR(p3.z, -2.0, 1e-15);
  // Derivatives at t = 0 are exact: d = y_dir * r, dd = -x_dir * r.
  const Vec3 d0 = g::derivative(c, 0.0);
  CAD_CHECK_EXACT(d0.x, 0.0);
  CAD_CHECK_EXACT(d0.y, 0.0);  // -2 * sin 0 = -0.0, and +Y * -0.0 + +Z * 2 has y = -0.0 + 0 = 0
  CAD_CHECK_EXACT(d0.z, 2.0);
  const Vec3 dd0 = g::second_derivative(c, 0.0);
  CAD_CHECK_EXACT(dd0.y, -2.0);
  CAD_CHECK_EXACT(dd0.z, -0.0);  // (0 * -2) + (1 * -(2 * sin 0)) = -0 + -0 = -0, by the fixed formula
}

CAD_TEST(project_angles) {
  const Circle c = yz_circle();
  // Points in the plane at various angles and radii; the angle does not depend on the radius.
  const std::optional<double> a0 = g::project(c, Point3{1, 5, 0}, 0.0);
  CAD_CHECK(a0.has_value());
  if (a0) CAD_CHECK_EXACT(*a0, 0.0);  // atan2(0, 5) = 0
  const std::optional<double> a1 = g::project(c, Point3{1, 0, 0.5}, 0.0);
  CAD_CHECK(a1.has_value());
  if (a1) CAD_CHECK_NEAR(*a1, kPi / 2, 1e-15);
  const std::optional<double> a2 = g::project(c, Point3{1, 0, -7}, 0.0);  // below: 3pi/2, not -pi/2
  CAD_CHECK(a2.has_value());
  if (a2) CAD_CHECK_NEAR(*a2, 3 * kPi / 2, 1e-14);
  const std::optional<double> a3 = g::project(c, Point3{1, -3, 0}, 0.0);  // atan2(+0, -3) = pi
  CAD_CHECK(a3.has_value());
  if (a3) CAD_CHECK_NEAR(*a3, kPi, 1e-15);
  // Off the plane: the height along the normal is ignored.
  const std::optional<double> a4 = g::project(c, Point3{50, 3, 3}, 0.0);
  CAD_CHECK(a4.has_value());
  if (a4) CAD_CHECK_NEAR(*a4, kPi / 4, 1e-15);
  // The wrap: a tiny negative angle plus 2pi rounds to 2pi, which becomes 0.
  const std::optional<double> a5 = g::project(c, Point3{1, 1.0, -1e-300}, 0.0);
  CAD_CHECK(a5.has_value());
  if (a5) CAD_CHECK(!(*a5 < 0.0) && *a5 < g::kTwoPi);
  if (a5) CAD_CHECK_EXACT(*a5, 0.0);
  // A small negative angle that does not round up stays just below 2pi.
  const std::optional<double> a6 = g::project(c, Point3{1, 1.0, -1e-3}, 0.0);
  CAD_CHECK(a6.has_value());
  if (a6) CAD_CHECK(*a6 > 6.28 && *a6 < g::kTwoPi);
}

CAD_TEST(project_on_the_axis_fails) {
  const Circle c = yz_circle();
  CAD_CHECK(!g::project(c, Point3{1, 0, 0}, 0.0).has_value());      // the centre
  CAD_CHECK(!g::project(c, Point3{-4, 0, 0}, 0.0).has_value());     // on the axis, off the plane
  CAD_CHECK(!g::closest_point(c, Point3{9, 0, 0}, 0.0).has_value());
  // min_distance is strict: rho = 0.5 fails at 0.5, passes at 0.25.
  CAD_CHECK(!g::project(c, Point3{1, 0.5, 0}, 0.5).has_value());
  CAD_CHECK(g::project(c, Point3{1, 0.5, 0}, 0.25).has_value());
  // rho is computed from (u, v) = (0.3, 0.4): sqrt(0.09 + 0.16) = 0.5 rounded; just check the sides.
  CAD_CHECK(g::project(c, Point3{1, 0.3, 0.4}, 0.49).has_value());
  CAD_CHECK(!g::project(c, Point3{1, 0.3, 0.4}, 0.51).has_value());
  // NaN fails.
  CAD_CHECK(!g::project(c, Point3{1, std::numeric_limits<double>::quiet_NaN(), 0}, 0.0).has_value());
}

CAD_TEST(closest_point_and_distance) {
  const Circle c = yz_circle();
  const std::optional<Point3> p = g::closest_point(c, Point3{4, 0, 6}, 1e-9);
  CAD_CHECK(p.has_value());
  if (p) {
    CAD_CHECK_NEAR(p->x, 1.0, 1e-15);
    CAD_CHECK_NEAR(p->y, 0.0, 1e-15);
    CAD_CHECK_NEAR(p->z, 2.0, 1e-15);
  }
}

CAD_TEST(random_circles_are_consistent) {
  Lcg rng{34};
  int bad = 0;
  int built = 0;
  for (int i = 0; i < 1000; ++i) {
    const std::optional<Plane> pl = g::make_plane(
        Point3{rng.uniform() * 100, rng.uniform() * 100, rng.uniform() * 100},
        Vec3{rng.uniform(), rng.uniform(), rng.uniform()},
        Vec3{rng.uniform(), rng.uniform(), rng.uniform()}, 1e-3);
    if (!pl) continue;
    const double r = 0.5 + (rng.uniform() + 1.0) * 20.0;
    const std::optional<Circle> c = g::make_circle(*pl, r, 1e-9);
    if (!c) {
      ++bad;
      continue;
    }
    ++built;
    const double t = (rng.uniform() + 1.0) * kPi;  // [0, 2pi)
    const Point3 q = g::point_at(*c, t);
    const double tol = 1e-12 * (1.0 + r + 100.0);
    // On the circle: distance r from the centre, in the plane.
    bad += std::fabs(m::distance(q, pl->origin) - r) <= tol ? 0 : 1;
    bad += std::fabs(g::signed_distance(*pl, q)) <= tol ? 0 : 1;
    // Derivatives: |d| = r, d perpendicular to the radius, dd = -(q - centre), central difference.
    const Vec3 d = g::derivative(*c, t);
    const Vec3 dd = g::second_derivative(*c, t);
    bad += std::fabs(m::length(d) - r) <= tol ? 0 : 1;
    bad += std::fabs(m::dot(d, q - pl->origin)) <= tol * r ? 0 : 1;
    bad += m::approx_equal(dd, -(q - pl->origin), tol) ? 0 : 1;
    const double h = 1e-5;
    const Vec3 fd = (g::point_at(*c, t + h) - g::point_at(*c, t - h)) / (2 * h);
    bad += m::approx_equal(fd, d, 1e-6 * r + 1e-6) ? 0 : 1;
    // The direction of travel: cross(q - centre, d) points along the normal (counter-clockwise).
    bad += m::dot(m::cross(q - pl->origin, d), pl->normal) > 0.0 ? 0 : 1;
    // project inverts point_at (mod 2pi), and the result is in [0, 2pi).
    const std::optional<double> tp = g::project(*c, q, 1e-9);
    bad += tp.has_value() && !(*tp < 0.0) && *tp < g::kTwoPi && angle_diff(*tp, t) <= 1e-10 ? 0 : 1;
    // An arbitrary point: the closest point is on the circle, and the distance to it matches
    // sqrt((rho - r)^2 + h^2) with rho the distance from the axis and h the height.
    const Point3 x{rng.uniform() * 100, rng.uniform() * 100, rng.uniform() * 100};
    const std::optional<Point3> cp = g::closest_point(*c, x, 1e-9);
    if (cp) {
      const double height = g::signed_distance(*pl, x);
      const std::array<double, 2> uv = g::project(*pl, x);
      const double rho = std::sqrt(uv[0] * uv[0] + uv[1] * uv[1]);
      const double want = std::sqrt((rho - r) * (rho - r) + height * height);
      bad += std::fabs(m::distance(x, *cp) - want) <= 1e-9 * (1.0 + want) ? 0 : 1;
      bad += std::fabs(m::distance(*cp, pl->origin) - r) <= tol ? 0 : 1;
    }
  }
  CAD_CHECK(built > 900);
  CAD_CHECK(bad == 0);
}
