// cylinder_test.cpp — acceptance tests for T-035: Cylinder in cad/geom/cylinder.hpp.
//
// Trigonometry comes from the C library (D-004), so values that depend on sin, cos or atan2 are
// checked within explicit tolerances; u = 0 (cos 0 = 1, sin 0 = 0 exactly) and the
// non-trigonometric parts are checked exactly.
// - make_cylinder: strict radius test, non-finite radius;
// - evaluation and derivatives on an axis-aligned cylinder, the (u, v) convention;
// - project / closest_point / signed_distance, including the axis case and the u range;
// - random cylinders: points on the surface, outward unit normal perpendicular to both partials,
//   partials against finite differences, project inverting point_at, distances to random points.
#include "cad/geom/cylinder.hpp"
#include "cad_test.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numbers>
#include <optional>

using cad::geom::Cylinder;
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

// Radius 3 around the line through (0, 0, 5) along +X; x_dir +Y, y_dir +Z.
Cylinder x_cylinder() {
  return Cylinder{Plane{Point3{0, 0, 5}, Vec3{0, 1, 0}, Vec3{0, 0, 1}, Vec3{1, 0, 0}}, 3.0};
}

double angle_diff(double a, double b) {
  const double d = std::fmod(std::fabs(a - b), g::kTwoPi);
  return d > kPi ? g::kTwoPi - d : d;
}

}  // namespace

static_assert(noexcept(g::make_cylinder(Plane{}, 1.0, 0.0)));
static_assert(noexcept(g::point_at(Cylinder{}, 0.0, 0.0)));
static_assert(noexcept(g::du(Cylinder{}, 0.0, 0.0)));
static_assert(noexcept(g::dv(Cylinder{}, 0.0, 0.0)));
static_assert(noexcept(g::normal_at(Cylinder{}, 0.0, 0.0)));
static_assert(noexcept(g::project(Cylinder{}, Point3{}, 0.0)));
static_assert(noexcept(g::closest_point(Cylinder{}, Point3{}, 0.0)));
static_assert(noexcept(g::signed_distance(Cylinder{}, Point3{})));

CAD_TEST(defaults) {
  const Cylinder c;
  CAD_CHECK_EXACT(c.radius, 1.0);
  const Point3 p = g::point_at(c, 0.0, 2.5);
  CAD_CHECK_EXACT(p.x, 1.0);
  CAD_CHECK_EXACT(p.y, 0.0);
  CAD_CHECK_EXACT(p.z, 2.5);
}

CAD_TEST(make_cylinder_checks_the_radius) {
  CAD_CHECK(g::make_cylinder(Plane{}, 2.0, 0.0).has_value());
  CAD_CHECK(!g::make_cylinder(Plane{}, 0.0, 0.0).has_value());
  CAD_CHECK(!g::make_cylinder(Plane{}, -2.0, 0.0).has_value());
  CAD_CHECK(!g::make_cylinder(Plane{}, 0.5, 0.5).has_value());
  CAD_CHECK(g::make_cylinder(Plane{}, 0.5, 0.25).has_value());
  CAD_CHECK(!g::make_cylinder(Plane{}, std::numeric_limits<double>::infinity(), 0.0).has_value());
  CAD_CHECK(!g::make_cylinder(Plane{}, std::numeric_limits<double>::quiet_NaN(), 0.0).has_value());
}

CAD_TEST(evaluation_on_an_axis_aligned_cylinder) {
  const Cylinder c = x_cylinder();
  // u = 0 is exact: point = origin + x_dir * 3 + normal * v.
  const Point3 p = g::point_at(c, 0.0, 4.0);
  CAD_CHECK_EXACT(p.x, 4.0);
  CAD_CHECK_EXACT(p.y, 3.0);
  CAD_CHECK_EXACT(p.z, 5.0);
  const Vec3 n0 = g::normal_at(c, 0.0, 4.0);
  CAD_CHECK_EXACT(n0.x, 0.0);
  CAD_CHECK_EXACT(n0.y, 1.0);
  CAD_CHECK_EXACT(n0.z, 0.0);
  const Vec3 du0 = g::du(c, 0.0, 4.0);
  CAD_CHECK_EXACT(du0.z, 3.0);
  const Vec3 dv0 = g::dv(c, 0.0, 4.0);
  CAD_CHECK_EXACT(dv0.x, 1.0);
  CAD_CHECK_EXACT(dv0.y, 0.0);
  CAD_CHECK_EXACT(dv0.z, 0.0);
  // A quarter turn: from x_dir (+Y) toward y_dir (+Z).
  const Point3 q = g::point_at(c, kPi / 2, -1.0);
  CAD_CHECK_NEAR(q.x, -1.0, 1e-15);
  CAD_CHECK_NEAR(q.y, 0.0, 1e-15);
  CAD_CHECK_NEAR(q.z, 8.0, 1e-15);
  const Vec3 nq = g::normal_at(c, kPi / 2, -1.0);
  CAD_CHECK_NEAR(nq.z, 1.0, 1e-15);
}

CAD_TEST(project_and_distance) {
  const Cylinder c = x_cylinder();
  // (7, 0, 9): 7 along the axis, 4 above it in +Z (u = pi/2).
  const std::optional<std::array<double, 2>> uv = g::project(c, Point3{7, 0, 9}, 0.0);
  CAD_CHECK(uv.has_value());
  if (uv) {
    CAD_CHECK_NEAR((*uv)[0], kPi / 2, 1e-15);
    CAD_CHECK_EXACT((*uv)[1], 7.0);
  }
  CAD_CHECK_EXACT(g::signed_distance(c, Point3{7, 0, 9}), 1.0);   // rho 4, radius 3
  CAD_CHECK_EXACT(g::signed_distance(c, Point3{-2, 2, 5}), -1.0); // rho 2: inside
  CAD_CHECK_EXACT(g::signed_distance(c, Point3{9, 0, 5}), -3.0);  // on the axis
  const std::optional<Point3> cp = g::closest_point(c, Point3{7, 0, 9}, 0.0);
  CAD_CHECK(cp.has_value());
  if (cp) {
    CAD_CHECK_NEAR(cp->x, 7.0, 1e-15);
    CAD_CHECK_NEAR(cp->y, 0.0, 1e-15);
    CAD_CHECK_NEAR(cp->z, 8.0, 1e-15);
  }
  // Below the axis: u = 3pi/2, not -pi/2.
  const std::optional<std::array<double, 2>> low = g::project(c, Point3{0, 0, 1}, 0.0);
  CAD_CHECK(low.has_value());
  if (low) CAD_CHECK_NEAR((*low)[0], 3 * kPi / 2, 1e-14);
  // u = 0 exactly along x_dir. (The 2pi wrap rule is shared with Circle and tested there; here the
  // axis is at z = 5, where a -1e-300 offset is lost to rounding.)
  const std::optional<std::array<double, 2>> zero = g::project(c, Point3{0, 2, 5}, 0.0);
  CAD_CHECK(zero.has_value() && !((*zero)[0] < 0.0) && !((*zero)[0] > 0.0));
  // A cylinder through the origin can reach the wrap: b = -1e-300 rounds u up to 2pi, which is 0.
  const Cylinder z0{Plane{}, 1.0};
  const std::optional<std::array<double, 2>> wrap = g::project(z0, Point3{2, -1e-300, 0}, 0.0);
  CAD_CHECK(wrap.has_value());
  if (wrap) CAD_CHECK_EXACT((*wrap)[0], 0.0);
}

CAD_TEST(project_on_the_axis_fails) {
  const Cylinder c = x_cylinder();
  CAD_CHECK(!g::project(c, Point3{3, 0, 5}, 0.0).has_value());
  CAD_CHECK(!g::closest_point(c, Point3{-8, 0, 5}, 0.0).has_value());
  CAD_CHECK(!g::project(c, Point3{0, 0.5, 5}, 0.5).has_value());  // strict
  CAD_CHECK(g::project(c, Point3{0, 0.5, 5}, 0.25).has_value());
  CAD_CHECK(!g::project(c, Point3{0, std::numeric_limits<double>::quiet_NaN(), 5}, 0.0).has_value());
}

CAD_TEST(random_cylinders_are_consistent) {
  Lcg rng{35};
  int bad = 0;
  int built = 0;
  for (int i = 0; i < 1000; ++i) {
    const std::optional<Plane> pl = g::make_plane(
        Point3{rng.uniform() * 100, rng.uniform() * 100, rng.uniform() * 100},
        Vec3{rng.uniform(), rng.uniform(), rng.uniform()},
        Vec3{rng.uniform(), rng.uniform(), rng.uniform()}, 1e-3);
    if (!pl) continue;
    const double r = 0.5 + (rng.uniform() + 1.0) * 20.0;
    const std::optional<Cylinder> c = g::make_cylinder(*pl, r, 1e-9);
    if (!c) {
      ++bad;
      continue;
    }
    ++built;
    const double u = (rng.uniform() + 1.0) * kPi;
    const double v = rng.uniform() * 50.0;
    const Point3 p = g::point_at(*c, u, v);
    const double tol = 1e-12 * (1.0 + r + 200.0);
    // On the surface: distance r from the axis, height v.
    bad += std::fabs(g::signed_distance(*c, p)) <= tol ? 0 : 1;
    bad += std::fabs(g::signed_distance(*pl, p) - v) <= tol ? 0 : 1;
    // Normal: unit, perpendicular to both partials, outward (along p minus its foot on the axis).
    const Vec3 n = g::normal_at(*c, u, v);
    const Vec3 pu = g::du(*c, u, v);
    const Vec3 pv = g::dv(*c, u, v);
    bad += std::fabs(m::length(n) - 1.0) <= 1e-14 ? 0 : 1;
    bad += std::fabs(m::dot(n, pu)) <= tol ? 0 : 1;
    bad += std::fabs(m::dot(n, pv)) <= 1e-14 ? 0 : 1;
    const Point3 foot = pl->origin + pl->normal * v;
    bad += m::approx_equal(p, foot + n * r, tol) ? 0 : 1;
    // Partials against central differences.
    const double h = 1e-5;
    const Vec3 fu = (g::point_at(*c, u + h, v) - g::point_at(*c, u - h, v)) / (2 * h);
    const Vec3 fv = (g::point_at(*c, u, v + h) - g::point_at(*c, u, v - h)) / (2 * h);
    bad += m::approx_equal(fu, pu, 1e-6 * r + 1e-6) ? 0 : 1;
    bad += m::approx_equal(fv, pv, 1e-6) ? 0 : 1;
    // project inverts point_at.
    const std::optional<std::array<double, 2>> back = g::project(*c, p, 1e-9);
    bad += back && !((*back)[0] < 0.0) && (*back)[0] < g::kTwoPi && angle_diff((*back)[0], u) <= 1e-10 &&
                   std::fabs((*back)[1] - v) <= tol
               ? 0
               : 1;
    // A random point: the closest point is on the surface, at |signed_distance| from it.
    const Point3 x{rng.uniform() * 100, rng.uniform() * 100, rng.uniform() * 100};
    const std::optional<Point3> cp = g::closest_point(*c, x, 1e-9);
    if (cp) {
      bad += std::fabs(g::signed_distance(*c, *cp)) <= tol ? 0 : 1;
      bad += std::fabs(m::distance(x, *cp) - std::fabs(g::signed_distance(*c, x))) <= 1e-9 ? 0 : 1;
    }
  }
  CAD_CHECK(built > 900);
  CAD_CHECK(bad == 0);
}
