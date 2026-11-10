// cone_test.cpp — acceptance tests for T-050: Cone in cad/geom/cone.hpp.
//
// Trigonometry comes from the C library (D-004), so most values are checked within explicit
// tolerances; v = 0 at u = 0 is exact.
// - make_cone: radius and half-angle tests;
// - evaluation, derivatives, normal and apex on a rotated, offset cone;
// - project / closest_point / signed_distance on both nappes, the axis, the ranges;
// - random cones: surface points, normal against du x dv, partials against finite differences,
//   project inverting point_at; and for random points the closest point checked against a brute-force
//   search over the generators, and |signed_distance| equal to the distance.
#include "cad/geom/cone.hpp"
#include "cad_test.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numbers>
#include <optional>

using cad::geom::Cone;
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

// Radius 2 at the frame plane, half-angle pi/6 (sin 0.5); centred at (0, 0, 5); x_dir +Y, y_dir +Z,
// axis (normal) +X. The apex is at v = -4, height -4 cos(pi/6) = -2 sqrt(3) along +X.
Cone x_cone() { return Cone{Plane{Point3{0, 0, 5}, Vec3{0, 1, 0}, Vec3{0, 0, 1}, Vec3{1, 0, 0}}, 2.0, kPi / 6}; }

double angle_diff(double a, double b) {
  const double d = std::fmod(std::fabs(a - b), g::kTwoPi);
  return d > kPi ? g::kTwoPi - d : d;
}

// The distance from q to the cone by brute force: for each of n angles u, the distance from q to the
// full generator line at u (a line through the apex), minimised; then refined around the best u.
double brute_distance(const Cone& k, Point3 q) {
  const Point3 ap = g::apex(k);
  auto line_dist = [&](double u) {
    const Vec3 d = g::dv(k, u, 0.0);
    const Vec3 w = q - ap;
    return m::length(w - d * m::dot(w, d));
  };
  double best_u = 0.0;
  double best = std::numeric_limits<double>::infinity();
  const int n = 3600;
  for (int i = 0; i < n; ++i) {
    const double u = g::kTwoPi * i / n;
    const double dd = line_dist(u);
    if (dd < best) {
      best = dd;
      best_u = u;
    }
  }
  // Golden-section refinement on [best_u - step, best_u + step].
  double lo = best_u - g::kTwoPi / n;
  double hi = best_u + g::kTwoPi / n;
  for (int it = 0; it < 100; ++it) {
    const double m1 = lo + (hi - lo) * 0.381966;
    const double m2 = hi - (hi - lo) * 0.381966;
    if (line_dist(m1) < line_dist(m2)) hi = m2;
    else lo = m1;
  }
  return std::fmin(best, line_dist(0.5 * (lo + hi)));
}

}  // namespace

static_assert(noexcept(g::make_cone(Plane{}, 1.0, 0.5, 0.0)));
static_assert(noexcept(g::apex(Cone{})));
static_assert(noexcept(g::point_at(Cone{}, 0.0, 0.0)));
static_assert(noexcept(g::du(Cone{}, 0.0, 0.0)));
static_assert(noexcept(g::dv(Cone{}, 0.0, 0.0)));
static_assert(noexcept(g::normal_at(Cone{}, 0.0, 0.0)));
static_assert(noexcept(g::project(Cone{}, Point3{}, 0.0)));
static_assert(noexcept(g::closest_point(Cone{}, Point3{}, 0.0)));
static_assert(noexcept(g::signed_distance(Cone{}, Point3{})));

CAD_TEST(defaults_and_make_cone) {
  const Cone k;
  CAD_CHECK_EXACT(k.radius, 1.0);
  CAD_CHECK_EXACT(k.half_angle, kPi / 4);
  const Point3 p = g::point_at(k, 0.0, 0.0);
  CAD_CHECK_EXACT(p.x, 1.0);
  CAD_CHECK_EXACT(p.z, 0.0);
  CAD_CHECK(g::make_cone(Plane{}, 2.0, 0.5, 0.0).has_value());
  CAD_CHECK(g::make_cone(Plane{}, 0.0, 0.5, 0.0).has_value());   // apex at the origin
  CAD_CHECK(!g::make_cone(Plane{}, -1.0, 0.5, 0.0).has_value());
  CAD_CHECK(!g::make_cone(Plane{}, 1.0, 0.0, 0.0).has_value());  // a cylinder
  CAD_CHECK(!g::make_cone(Plane{}, 1.0, kPi / 2, 0.0).has_value());  // a plane
  CAD_CHECK(!g::make_cone(Plane{}, 1.0, 0.1, 0.1).has_value());  // strict
  CAD_CHECK(g::make_cone(Plane{}, 1.0, 0.1, 0.05).has_value());
  CAD_CHECK(!g::make_cone(Plane{}, 1.0, kPi / 2 - 0.1, 0.1).has_value());
  CAD_CHECK(g::make_cone(Plane{}, 1.0, kPi / 2 - 0.1, 0.05).has_value());
  const double nan = std::numeric_limits<double>::quiet_NaN();
  CAD_CHECK(!g::make_cone(Plane{}, nan, 0.5, 0.0).has_value());
  CAD_CHECK(!g::make_cone(Plane{}, std::numeric_limits<double>::infinity(), 0.5, 0.0).has_value());
  CAD_CHECK(!g::make_cone(Plane{}, 1.0, nan, 0.0).has_value());
  CAD_CHECK(!g::make_cone(Plane{}, 1.0, -0.5, 0.0).has_value());
}

CAD_TEST(evaluation_on_a_rotated_cone) {
  const Cone k = x_cone();
  const Point3 p = g::point_at(k, 0.0, 0.0);
  CAD_CHECK_EXACT(p.x, 0.0);
  CAD_CHECK_EXACT(p.y, 2.0);
  CAD_CHECK_EXACT(p.z, 5.0);
  // v = 2 along the generator at u = 0: radius 2 + 2 * 0.5 = 3, height 2 cos(pi/6) = sqrt(3).
  const Point3 q = g::point_at(k, 0.0, 2.0);
  CAD_CHECK_NEAR(q.x, std::sqrt(3.0), 1e-15);
  CAD_CHECK_NEAR(q.y, 3.0, 1e-15);
  CAD_CHECK_NEAR(q.z, 5.0, 1e-15);
  // The apex: v = -4, height -2 sqrt(3), on the axis.
  const Point3 ap = g::apex(k);
  CAD_CHECK_NEAR(ap.x, -2.0 * std::sqrt(3.0), 1e-14);
  CAD_CHECK_NEAR(ap.y, 0.0, 1e-15);
  CAD_CHECK_NEAR(ap.z, 5.0, 1e-15);
  CAD_CHECK(m::approx_equal(g::point_at(k, 1.3, -4.0), ap, 1e-14));
  CAD_CHECK_NEAR(m::length(g::du(k, 1.3, -4.0)), 0.0, 1e-14);
  // dv is unit; the normal at u = 0 points away from the axis and back toward the apex side.
  CAD_CHECK_NEAR(m::length(g::dv(k, 0.7, 3.0)), 1.0, 1e-15);
  const Vec3 n = g::normal_at(k, 0.0, 1.0);
  CAD_CHECK_NEAR(n.y, std::cos(kPi / 6), 1e-15);
  CAD_CHECK_NEAR(n.x, -0.5, 1e-15);
  // Past the apex (v = -6): radius -1, so the point is on the other side of the axis.
  const Point3 b = g::point_at(k, 0.0, -6.0);
  CAD_CHECK_NEAR(b.y, -1.0, 1e-14);
}

CAD_TEST(project_and_distance) {
  const Cone k = x_cone();
  // A point straight out from the generator at u = 0, v = 2 (the surface point (sqrt 3, 3, 5)),
  // distance 1 along the normal: project gives (0, 2), signed distance 1.
  const Vec3 n = g::normal_at(k, 0.0, 2.0);
  const Point3 s = g::point_at(k, 0.0, 2.0);
  const Point3 out = s + n * 1.0;
  const std::optional<std::array<double, 2>> uv = g::project(k, out, 0.0);
  CAD_CHECK(uv.has_value());
  if (uv) {
    CAD_CHECK_NEAR((*uv)[0], 0.0, 1e-15);
    CAD_CHECK_NEAR((*uv)[1], 2.0, 1e-14);
  }
  CAD_CHECK_NEAR(g::signed_distance(k, out), 1.0, 1e-14);
  CAD_CHECK_NEAR(g::signed_distance(k, s - n * 0.5), -0.5, 1e-14);
  // On the axis: project fails; the signed distance is -(distance to the surface) inside.
  CAD_CHECK(!g::project(k, Point3{1, 0, 5}, 0.0).has_value());
  CAD_CHECK(!g::closest_point(k, Point3{-9, 0, 5}, 0.0).has_value());
  CAD_CHECK_NEAR(g::signed_distance(k, Point3{0, 0, 5}), -2.0 * std::cos(kPi / 6), 1e-14);
  // Below the apex, on the other nappe: (x = -8) is 8 - 2 sqrt(3) below the apex. A point at
  // (-8, 0.1, 5) is nearer the generator at u + pi; signed distance negative (inside that nappe).
  const std::optional<std::array<double, 2>> low = g::project(k, Point3{-8, 0.1, 5}, 0.0);
  CAD_CHECK(low.has_value());
  if (low) CAD_CHECK_NEAR((*low)[0], kPi, 1e-15);
  CAD_CHECK(g::signed_distance(k, Point3{-8, 0.1, 5}) < 0.0);
  // The same below the apex at u = 3pi/2: the opposite generator is at 5pi/2, wrapped to pi/2.
  const std::optional<std::array<double, 2>> low2 = g::project(k, Point3{-8, 0, 4.9}, 0.0);
  CAD_CHECK(low2.has_value());
  if (low2) {
    CAD_CHECK_NEAR((*low2)[0], kPi / 2, 1e-15);
    CAD_CHECK((*low2)[0] < g::kTwoPi);
  }
  CAD_CHECK(g::signed_distance(k, Point3{-8, 30, 5}) > 0.0);
  // u range and wrap.
  const std::optional<std::array<double, 2>> w = g::project(Cone{}, Point3{2, -1e-300, 0}, 0.0);
  CAD_CHECK(w.has_value());
  if (w) CAD_CHECK_EXACT((*w)[0], 0.0);
  const std::optional<std::array<double, 2>> neg = g::project(Cone{}, Point3{0, -2, 0}, 0.0);
  CAD_CHECK(neg.has_value());
  if (neg) CAD_CHECK_NEAR((*neg)[0], 3 * kPi / 2, 1e-15);
  // Strict tolerance; NaN.
  CAD_CHECK(!g::project(k, Point3{0, 0.5, 5}, 0.5).has_value());
  CAD_CHECK(g::project(k, Point3{0, 0.5, 5}, 0.25).has_value());
  CAD_CHECK(!g::project(k, Point3{0, std::numeric_limits<double>::quiet_NaN(), 5}, 0.0).has_value());
}

CAD_TEST(random_cones_are_consistent) {
  Lcg rng{50};
  int bad = 0;
  int built = 0;
  for (int i = 0; i < 400; ++i) {
    const std::optional<Plane> pl = g::make_plane(
        Point3{rng.uniform() * 50, rng.uniform() * 50, rng.uniform() * 50},
        Vec3{rng.uniform(), rng.uniform(), rng.uniform()},
        Vec3{rng.uniform(), rng.uniform(), rng.uniform()}, 1e-3);
    if (!pl) continue;
    const double r = (rng.uniform() + 1.0) * 10.0;
    const double a = 0.15 + (rng.uniform() + 1.0) * 0.6;  // 0.15 .. 1.35 rad
    const std::optional<Cone> k = g::make_cone(*pl, r, a, 1e-3);
    if (!k) {
      ++bad;
      continue;
    }
    ++built;
    const double u = (rng.uniform() + 1.0) * kPi;
    const double v = rng.uniform() * 20.0;
    const Point3 p = g::point_at(*k, u, v);
    const double tol = 1e-11 * (1.0 + r + 100.0);
    bad += std::fabs(g::signed_distance(*k, p)) <= tol ? 0 : 1;
    // Normal: unit, du x dv / rr, perpendicular to both partials.
    const Vec3 n = g::normal_at(*k, u, v);
    const Vec3 pu = g::du(*k, u, v);
    const Vec3 pv = g::dv(*k, u, v);
    bad += std::fabs(m::length(n) - 1.0) <= 1e-14 ? 0 : 1;
    bad += std::fabs(m::dot(n, pu)) <= tol ? 0 : 1;
    bad += std::fabs(m::dot(n, pv)) <= 1e-14 ? 0 : 1;
    const double rr = r + v * std::sin(a);
    if (std::fabs(rr) > 1e-3) bad += m::approx_equal(m::cross(pu, pv) / rr, n, 1e-12) ? 0 : 1;
    const double h = 1e-5;
    const Vec3 fu = (g::point_at(*k, u + h, v) - g::point_at(*k, u - h, v)) / (2 * h);
    const Vec3 fv = (g::point_at(*k, u, v + h) - g::point_at(*k, u, v - h)) / (2 * h);
    bad += m::approx_equal(fu, pu, 1e-6 * (r + 20.0)) ? 0 : 1;
    bad += m::approx_equal(fv, pv, 1e-6) ? 0 : 1;
    // project inverts point_at where rr > 0 (on the generator at u).
    if (rr > 1e-3) {
      const std::optional<std::array<double, 2>> back = g::project(*k, p, 1e-9);
      bad += back && angle_diff((*back)[0], u) <= 1e-9 && std::fabs((*back)[1] - v) <= 1e-9 * (1.0 + r) ? 0 : 1;
    }
    // Random points: the closest point is on the cone, its distance equals |signed_distance| and the
    // brute-force distance to the cone.
    for (int j = 0; j < 3; ++j) {
      const Point3 x = pl->origin + Vec3{rng.uniform(), rng.uniform(), rng.uniform()} * 40.0;
      const std::optional<Point3> cp = g::closest_point(*k, x, 1e-9);
      if (!cp) continue;
      const double d = m::distance(x, *cp);
      bad += std::fabs(g::signed_distance(*k, *cp)) <= tol ? 0 : 1;
      bad += std::fabs(d - std::fabs(g::signed_distance(*k, x))) <= 1e-9 * (1.0 + d) ? 0 : 1;
      bad += std::fabs(d - brute_distance(*k, x)) <= 1e-7 * (1.0 + d) ? 0 : 1;
    }
  }
  CAD_CHECK(built > 350);
  CAD_CHECK(bad == 0);
}
