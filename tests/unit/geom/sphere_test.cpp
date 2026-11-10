// sphere_test.cpp — acceptance tests for T-037: Sphere in cad/geom/sphere.hpp.
//
// Trigonometry comes from the C library (D-004), so values that depend on sin, cos or atan2 are
// checked within explicit tolerances; (u, v) = (0, 0) and the non-trigonometric parts are checked
// exactly.
// - make_sphere: strict radius test, non-finite radius;
// - evaluation and derivatives on a rotated, offset sphere; the (u, v) convention and the poles;
// - project / closest_point / signed_distance, including the centre, the polar axis (u = 0 by
//   convention) and the longitude range;
// - random spheres: points on the surface, outward unit normal perpendicular to both partials,
//   partials against finite differences, project inverting point_at, distances to random points.
#include "cad/geom/sphere.hpp"
#include "cad_test.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numbers>
#include <optional>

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

constexpr double kPi = std::numbers::pi;

// Radius 3 centred at (0, 0, 5); x_dir +Y, y_dir +Z, normal (the north pole direction) +X.
Sphere x_sphere() {
  return Sphere{Plane{Point3{0, 0, 5}, Vec3{0, 1, 0}, Vec3{0, 0, 1}, Vec3{1, 0, 0}}, 3.0};
}

double angle_diff(double a, double b) {
  const double d = std::fmod(std::fabs(a - b), g::kTwoPi);
  return d > kPi ? g::kTwoPi - d : d;
}

}  // namespace

static_assert(noexcept(g::make_sphere(Plane{}, 1.0, 0.0)));
static_assert(noexcept(g::point_at(Sphere{}, 0.0, 0.0)));
static_assert(noexcept(g::du(Sphere{}, 0.0, 0.0)));
static_assert(noexcept(g::dv(Sphere{}, 0.0, 0.0)));
static_assert(noexcept(g::normal_at(Sphere{}, 0.0, 0.0)));
static_assert(noexcept(g::project(Sphere{}, Point3{}, 0.0)));
static_assert(noexcept(g::closest_point(Sphere{}, Point3{}, 0.0)));
static_assert(noexcept(g::signed_distance(Sphere{}, Point3{})));

CAD_TEST(defaults) {
  const Sphere s;
  CAD_CHECK_EXACT(s.radius, 1.0);
  const Point3 p = g::point_at(s, 0.0, 0.0);
  CAD_CHECK_EXACT(p.x, 1.0);
  CAD_CHECK_EXACT(p.y, 0.0);
  CAD_CHECK_EXACT(p.z, 0.0);
}

CAD_TEST(make_sphere_checks_the_radius) {
  CAD_CHECK(g::make_sphere(Plane{}, 2.0, 0.0).has_value());
  CAD_CHECK(!g::make_sphere(Plane{}, 0.0, 0.0).has_value());
  CAD_CHECK(!g::make_sphere(Plane{}, -2.0, 0.0).has_value());
  CAD_CHECK(!g::make_sphere(Plane{}, 0.5, 0.5).has_value());
  CAD_CHECK(g::make_sphere(Plane{}, 0.5, 0.25).has_value());
  CAD_CHECK(!g::make_sphere(Plane{}, std::numeric_limits<double>::infinity(), 0.0).has_value());
  CAD_CHECK(!g::make_sphere(Plane{}, std::numeric_limits<double>::quiet_NaN(), 0.0).has_value());
}

CAD_TEST(evaluation_on_a_rotated_sphere) {
  const Sphere s = x_sphere();
  // (0, 0) is exact: centre + x_dir * 3.
  const Point3 p = g::point_at(s, 0.0, 0.0);
  CAD_CHECK_EXACT(p.x, 0.0);
  CAD_CHECK_EXACT(p.y, 3.0);
  CAD_CHECK_EXACT(p.z, 5.0);
  const Vec3 n0 = g::normal_at(s, 0.0, 0.0);
  CAD_CHECK_EXACT(n0.x, 0.0);
  CAD_CHECK_EXACT(n0.y, 1.0);
  CAD_CHECK_EXACT(n0.z, 0.0);
  const Vec3 du0 = g::du(s, 0.0, 0.0);
  CAD_CHECK_NEAR(du0.x, 0.0, 0.0);
  CAD_CHECK_NEAR(du0.y, 0.0, 0.0);
  CAD_CHECK_EXACT(du0.z, 3.0);
  const Vec3 dv0 = g::dv(s, 0.0, 0.0);
  CAD_CHECK_EXACT(dv0.x, 3.0);
  CAD_CHECK_NEAR(dv0.y, 0.0, 0.0);
  CAD_CHECK_NEAR(dv0.z, 0.0, 0.0);
  // A quarter turn of longitude: from x_dir (+Y) toward y_dir (+Z).
  const Point3 q = g::point_at(s, kPi / 2, 0.0);
  CAD_CHECK_NEAR(q.x, 0.0, 1e-15);
  CAD_CHECK_NEAR(q.y, 0.0, 1e-15);
  CAD_CHECK_NEAR(q.z, 8.0, 1e-15);
  // Latitude: the north pole is along the frame normal (+X), the south pole opposite.
  const Point3 north = g::point_at(s, 1.0, kPi / 2);
  CAD_CHECK_NEAR(north.x, 3.0, 1e-15);
  CAD_CHECK_NEAR(north.y, 0.0, 1e-15);
  CAD_CHECK_NEAR(north.z, 5.0, 1e-15);
  const Vec3 ns = g::normal_at(s, 2.0, -kPi / 2);
  CAD_CHECK_NEAR(ns.x, -1.0, 1e-15);
  // Halfway up at u = 0: (r cos 45°) along x_dir, (r sin 45°) along the normal.
  const Point3 mid = g::point_at(s, 0.0, kPi / 4);
  CAD_CHECK_NEAR(mid.x, 3.0 * std::sqrt(0.5), 1e-14);
  CAD_CHECK_NEAR(mid.y, 3.0 * std::sqrt(0.5), 1e-14);
  CAD_CHECK_NEAR(mid.z, 5.0, 1e-14);
  // du shrinks toward the poles: its length is r cos v.
  CAD_CHECK_NEAR(m::length(g::du(s, 0.7, kPi / 3)), 1.5, 1e-14);
  CAD_CHECK_NEAR(m::length(g::du(s, 0.7, kPi / 2)), 0.0, 1e-15);
  // dv at the equator points north with length r; at u = 0, v = pi/2 it points back along -x_dir.
  const Vec3 dvn = g::dv(s, 0.0, kPi / 2);
  CAD_CHECK_NEAR(dvn.y, -3.0, 1e-15);
  CAD_CHECK_NEAR(dvn.x, 0.0, 1e-15);
}

CAD_TEST(project_and_distance) {
  const Sphere s = x_sphere();
  // (0, -3, 9): offset (0, -3, 4) from the centre, in the frame's plane: a = -3, b = 4, h = 0.
  const std::optional<std::array<double, 2>> uv = g::project(s, Point3{0, -3, 9}, 0.0);
  CAD_CHECK(uv.has_value());
  if (uv) {
    CAD_CHECK_NEAR((*uv)[0], std::atan2(4.0, -3.0), 1e-15);
    CAD_CHECK_EXACT((*uv)[1], 0.0);
  }
  CAD_CHECK_EXACT(g::signed_distance(s, Point3{0, -3, 9}), 2.0);  // 5 from the centre
  CAD_CHECK_EXACT(g::signed_distance(s, Point3{0, 0, 7}), -1.0);  // 2 from the centre: inside
  CAD_CHECK_EXACT(g::signed_distance(s, Point3{0, 0, 5}), -3.0);  // the centre
  const std::optional<Point3> cp = g::closest_point(s, Point3{0, -3, 9}, 0.0);
  CAD_CHECK(cp.has_value());
  if (cp) {
    CAD_CHECK_NEAR(cp->x, 0.0, 1e-14);
    CAD_CHECK_NEAR(cp->y, -1.8, 1e-14);
    CAD_CHECK_NEAR(cp->z, 7.4, 1e-14);
  }
  // Below the frame's x axis: u = 3pi/2, not -pi/2.
  const std::optional<std::array<double, 2>> low = g::project(s, Point3{0, 0, 1}, 0.0);
  CAD_CHECK(low.has_value());
  if (low) CAD_CHECK_NEAR((*low)[0], 3 * kPi / 2, 1e-14);
  // Latitude from the height: 45° north.
  const std::optional<std::array<double, 2>> up = g::project(s, Point3{2, 2, 5}, 0.0);
  CAD_CHECK(up.has_value());
  if (up) {
    CAD_CHECK_EXACT((*up)[0], 0.0);
    CAD_CHECK_NEAR((*up)[1], kPi / 4, 1e-15);
  }
  // The longitude wrap: b = -1e-300 rounds u up to 2pi, which is 0.
  const std::optional<std::array<double, 2>> wrap = g::project(Sphere{}, Point3{2, -1e-300, 0}, 0.0);
  CAD_CHECK(wrap.has_value());
  if (wrap) CAD_CHECK_EXACT((*wrap)[0], 0.0);
}

CAD_TEST(the_polar_axis_and_the_centre) {
  const Sphere s = x_sphere();
  // On the polar axis the longitude is 0 by convention; the latitude is +-pi/2.
  const std::optional<std::array<double, 2>> n = g::project(s, Point3{4, 0, 5}, 0.0);
  CAD_CHECK(n.has_value());
  if (n) {
    CAD_CHECK_EXACT((*n)[0], 0.0);
    CAD_CHECK_NEAR((*n)[1], kPi / 2, 1e-15);
  }
  CAD_CHECK_EXACT(g::signed_distance(s, Point3{4, 0, 5}), 1.0);
  const std::optional<std::array<double, 2>> so = g::project(s, Point3{-2, 0, 5}, 0.0);
  CAD_CHECK(so.has_value());
  if (so) {
    CAD_CHECK_EXACT((*so)[0], 0.0);
    CAD_CHECK_NEAR((*so)[1], -kPi / 2, 1e-15);
  }
  // A frame whose x_dir has negative zeros makes a = -0.0 on the axis, where atan2(+0, -0) would be
  // pi: the convention still gives 0.
  const Sphere z{Plane{Point3{0, 0, 0}, Vec3{-1, -0.0, -0.0}, Vec3{0, -1, 0}, Vec3{0, 0, 1}}, 1.0};
  const std::optional<std::array<double, 2>> zp = g::project(z, Point3{0, 0, 2}, 0.0);
  CAD_CHECK(zp.has_value());
  if (zp) CAD_CHECK_EXACT((*zp)[0], 0.0);
  const std::optional<Point3> pole = g::closest_point(s, Point3{4, 0, 5}, 0.0);
  CAD_CHECK(pole.has_value());
  if (pole) {
    CAD_CHECK_NEAR(pole->x, 3.0, 1e-15);
    CAD_CHECK_NEAR(pole->y, 0.0, 1e-15);
    CAD_CHECK_NEAR(pole->z, 5.0, 1e-15);
  }
  // The centre fails; the tolerance is strict.
  CAD_CHECK(!g::project(s, Point3{0, 0, 5}, 0.0).has_value());
  CAD_CHECK(!g::closest_point(s, Point3{0, 0, 5}, 0.0).has_value());
  CAD_CHECK(!g::project(s, Point3{0.5, 0, 5}, 0.5).has_value());
  CAD_CHECK(g::project(s, Point3{0.5, 0, 5}, 0.25).has_value());
  CAD_CHECK(!g::project(s, Point3{0, 0, 5.5}, 0.5).has_value());
  CAD_CHECK(!g::project(s, Point3{0, std::numeric_limits<double>::quiet_NaN(), 5}, 0.0).has_value());
}

CAD_TEST(random_spheres_are_consistent) {
  Lcg rng{37};
  int bad = 0;
  int built = 0;
  for (int i = 0; i < 1000; ++i) {
    const std::optional<Plane> pl = g::make_plane(
        Point3{rng.uniform() * 100, rng.uniform() * 100, rng.uniform() * 100},
        Vec3{rng.uniform(), rng.uniform(), rng.uniform()},
        Vec3{rng.uniform(), rng.uniform(), rng.uniform()}, 1e-3);
    if (!pl) continue;
    const double r = 0.5 + (rng.uniform() + 1.0) * 20.0;
    const std::optional<Sphere> s = g::make_sphere(*pl, r, 1e-9);
    if (!s) {
      ++bad;
      continue;
    }
    ++built;
    const double u = (rng.uniform() + 1.0) * kPi;
    const double v = rng.uniform() * 1.5;  // away from the poles, where u is ill-conditioned
    const Point3 p = g::point_at(*s, u, v);
    const double tol = 1e-12 * (1.0 + r + 200.0);
    // On the surface: distance r from the centre, height r sin v.
    bad += std::fabs(g::signed_distance(*s, p)) <= tol ? 0 : 1;
    bad += std::fabs(g::signed_distance(*pl, p) - r * std::sin(v)) <= tol ? 0 : 1;
    // Normal: unit, perpendicular to both partials, outward (p = centre + n r).
    const Vec3 n = g::normal_at(*s, u, v);
    const Vec3 pu = g::du(*s, u, v);
    const Vec3 pv = g::dv(*s, u, v);
    bad += std::fabs(m::length(n) - 1.0) <= 1e-14 ? 0 : 1;
    bad += std::fabs(m::dot(n, pu)) <= tol ? 0 : 1;
    bad += std::fabs(m::dot(n, pv)) <= tol ? 0 : 1;
    bad += std::fabs(m::dot(pu, pv)) <= tol * r ? 0 : 1;
    bad += m::approx_equal(p, pl->origin + n * r, tol) ? 0 : 1;
    // Partials against central differences.
    const double h = 1e-5;
    const Vec3 fu = (g::point_at(*s, u + h, v) - g::point_at(*s, u - h, v)) / (2 * h);
    const Vec3 fv = (g::point_at(*s, u, v + h) - g::point_at(*s, u, v - h)) / (2 * h);
    bad += m::approx_equal(fu, pu, 1e-6 * r + 1e-6) ? 0 : 1;
    bad += m::approx_equal(fv, pv, 1e-6 * r + 1e-6) ? 0 : 1;
    // project inverts point_at.
    const std::optional<std::array<double, 2>> back = g::project(*s, p, 1e-9);
    bad += back && !((*back)[0] < 0.0) && (*back)[0] < g::kTwoPi && angle_diff((*back)[0], u) <= 1e-10 &&
                   std::fabs((*back)[1] - v) <= 1e-10
               ? 0
               : 1;
    // A random point: the closest point is on the surface, at |signed_distance| from it.
    const Point3 x{rng.uniform() * 100, rng.uniform() * 100, rng.uniform() * 100};
    const std::optional<Point3> cp = g::closest_point(*s, x, 1e-9);
    if (cp) {
      bad += std::fabs(g::signed_distance(*s, *cp)) <= tol ? 0 : 1;
      bad += std::fabs(m::distance(x, *cp) - std::fabs(g::signed_distance(*s, x))) <= 1e-9 ? 0 : 1;
    }
  }
  CAD_CHECK(built > 900);
  CAD_CHECK(bad == 0);
}
