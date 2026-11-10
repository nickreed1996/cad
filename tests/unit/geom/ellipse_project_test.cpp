// ellipse_project_test.cpp — acceptance tests for T-057: project / closest_point on an Ellipse in
// cad/geom/ellipse_project.hpp.
//
// - axis cases with known answers (outside and inside on the major axis, on the minor axis, the
//   centre, the circle a == b) and which of two equally close points is returned;
// - the result is in [0, 2pi);
// - random queries on random ellipses (shapes from a circle to 1000:1): the returned point satisfies
//   the first-order condition (q - p is perpendicular to the tangent) and is no farther than the
//   best of dense samples (global, not just local);
// - the height of q above the plane does not matter;
// - detail::ellipse_root: the bisection's root makes G(s) change sign at its neighbours.
#include "cad/geom/ellipse_project.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstdint>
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

double dist(Point3 a, Point3 b) { return m::length(a - b); }

// Angle difference modulo 2 pi, in [0, pi].
double angle_gap(double s, double t) {
  double d = std::fmod(std::fabs(s - t), 2 * kPi);
  return d > kPi ? 2 * kPi - d : d;
}

}  // namespace

static_assert(noexcept(g::project(Ellipse{}, Point3{})));
static_assert(noexcept(g::closest_point(Ellipse{}, Point3{})));
static_assert(noexcept(g::detail::ellipse_root(1.0, 1.0, 1.0, 1.0)));

CAD_TEST(axis_cases) {
  const Ellipse e{Plane{}, 2.0, 1.0};  // a = 2, b = 1 in the XY plane
  // Outside on the axes.
  CAD_CHECK_NEAR(g::project(e, Point3{5, 0, 0}), 0.0, 1e-15);
  CAD_CHECK_NEAR(g::project(e, Point3{-5, 0, 0}), kPi, 1e-15);
  CAD_CHECK_NEAR(g::project(e, Point3{0, 3, 0}), kPi / 2, 1e-15);
  CAD_CHECK_NEAR(g::project(e, Point3{0, -3, 0}), 3 * kPi / 2, 1e-15);
  // Inside on the minor axis: nearest is the near vertex of the minor axis.
  CAD_CHECK_NEAR(g::project(e, Point3{0, 0.5, 0}), kPi / 2, 1e-15);
  CAD_CHECK_NEAR(g::project(e, Point3{0, -0.5, 0}), 3 * kPi / 2, 1e-15);
  // Inside on the major axis, within the evolute (|x| < (a^2 - b^2) / a = 1.5): two equally close
  // points, cos t = a x / (a^2 - b^2); the one with v >= 0 is returned.
  CAD_CHECK_NEAR(g::project(e, Point3{0.5, 0, 0}), std::acos(1.0 / 3.0), 1e-15);
  CAD_CHECK_NEAR(g::project(e, Point3{-0.5, 0, 0}), kPi - std::acos(1.0 / 3.0), 1e-15);
  // Beyond the evolute on the major axis: the vertex.
  CAD_CHECK_NEAR(g::project(e, Point3{1.75, 0, 0}), 0.0, 1e-15);
  CAD_CHECK_NEAR(g::project(e, Point3{-1.75, 0, 0}), kPi, 1e-15);
  // The centre: the minor-axis vertex with v >= 0.
  CAD_CHECK_NEAR(g::project(e, Point3{0, 0, 0}), kPi / 2, 1e-15);
  // On the ellipse: its own parameter.
  for (int k = 0; k < 16; ++k) {
    const double t = (k + 0.5) * kPi / 8;
    CAD_CHECK(angle_gap(g::project(e, g::point_at(e, t)), t) < 1e-14);
  }
  // A circle (a == b): the polar angle; the centre gives 0.
  const Ellipse c{Plane{}, 3.0, 3.0};
  CAD_CHECK_NEAR(g::project(c, Point3{1, 1, 0}), kPi / 4, 1e-15);
  CAD_CHECK_NEAR(g::project(c, Point3{-2, 0, 0}), kPi, 1e-15);
  CAD_CHECK_NEAR(g::project(c, Point3{1, 0, 0}), 0.0, 1e-15);
  CAD_CHECK_NEAR(g::project(c, Point3{0, 0, 0}), 0.0, 0.0);
  CAD_CHECK_NEAR(g::project(c, Point3{-1, -1, 0}), 5 * kPi / 4, 1e-15);
  // closest_point is point_at(project).
  const Point3 p = g::closest_point(e, Point3{5, 0, 0});
  CAD_CHECK_NEAR(p.x, 2.0, 1e-15);
  CAD_CHECK_NEAR(p.y, 0.0, 1e-15);
}

CAD_TEST(known_off_axis) {
  // Point (3, 3) and ellipse a = 2, b = 1: closest point found by the textbook quartic (Newton in
  // long double on f(t) = (a^2 - b^2) sin t cos t - a x sin t + b y cos t).
  const Ellipse e{Plane{}, 2.0, 1.0};
  long double t = 0.5L;
  for (int i = 0; i < 60; ++i) {
    const long double f = 3.0L * std::sin(t) * std::cos(t) - 6.0L * std::sin(t) + 3.0L * std::cos(t);
    const long double df = 3.0L * std::cos(2.0L * t) - 6.0L * std::cos(t) - 3.0L * std::sin(t);
    t -= f / df;
  }
  CAD_CHECK_NEAR(g::project(e, Point3{3, 3, 0}), static_cast<double>(t), 1e-14);
  // Mirror images land in the matching quadrants.
  CAD_CHECK_NEAR(g::project(e, Point3{-3, 3, 0}), kPi - static_cast<double>(t), 1e-14);
  CAD_CHECK_NEAR(g::project(e, Point3{-3, -3, 0}), kPi + static_cast<double>(t), 1e-14);
  CAD_CHECK_NEAR(g::project(e, Point3{3, -3, 0}), 2 * kPi - static_cast<double>(t), 1e-14);
}

CAD_TEST(random_queries_are_closest) {
  Lcg rng{57};
  int bad_range = 0, bad_perp = 0, bad_global = 0, bad_height = 0;
  for (int i = 0; i < 400; ++i) {
    const std::optional<Plane> pl = g::make_plane(
        Point3{rng.uniform() * 30, rng.uniform() * 30, rng.uniform() * 30},
        Vec3{rng.uniform(), rng.uniform(), rng.uniform()}, Vec3{rng.uniform(), rng.uniform(), rng.uniform()}, 1e-3);
    if (!pl) continue;
    // Shapes from circle to very eccentric.
    const int shape = i % 5;
    const double b = 0.2 + (rng.uniform() + 1.0) * 5.0;
    const double ratio = shape == 0 ? 1.0 : shape == 1 ? 1.0 + 1e-9 : shape == 2 ? 1.5 : shape == 3 ? 10.0 : 1000.0;
    const Ellipse e{*pl, b * ratio, b};
    const double a = e.major;
    // Query: inside, near, or far, plus some height.
    const double scale = (i / 5) % 3 == 0 ? 0.5 : (i / 5) % 3 == 1 ? 1.1 : 4.0;
    const double qu = rng.uniform() * a * scale;
    const double qv = rng.uniform() * a * scale;
    const double h = rng.uniform() * a;
    const Point3 foot = g::point_at(*pl, qu, qv);
    const Point3 q = foot + pl->normal * h;
    const double t = g::project(e, q);
    bad_range += t >= 0.0 && t < 2 * kPi ? 0 : 1;
    const Point3 p = g::point_at(e, t);
    // First-order condition: (foot - p) . p'(t) = 0, relative to |foot - p| |p'| + a * |p'| * 1e-?.
    const Vec3 d1 = g::derivative(e, t);
    const double r = m::dot(foot - p, d1);
    bad_perp += std::fabs(r) <= 1e-12 * a * (m::length(d1) + 1.0) * (1.0 + scale) ? 0 : 1;
    // Global: no sample is closer (samples step 2 pi / 20000 in t).
    double best = 1e300;
    const int n = 20000;
    for (int k = 0; k < n; ++k) {
      const double dk = dist(foot, g::point_at(e, 2 * kPi * k / n));
      best = dk < best ? dk : best;
    }
    bad_global += dist(foot, p) <= best + 1e-12 * a * (1.0 + scale) ? 0 : 1;
    // Height ignored: the foot gives the same angle (up to rounding of the frame projection).
    const double tf = g::project(e, foot);
    bad_height += angle_gap(tf, t) <= 1e-9 ? 0 : 1;
  }
  CAD_CHECK(bad_range == 0);
  CAD_CHECK(bad_perp == 0);
  CAD_CHECK(bad_global == 0);
  CAD_CHECK(bad_height == 0);
}

CAD_TEST(ellipse_root_brackets) {
  // For r0 = 4 (a/b = 2), z0 = 1.5, z1 = 1.2: G(s) > 0 just below the root and < 0 just above.
  const double r0 = 4.0, z0 = 1.5, z1 = 1.2;
  const double gq = z0 * z0 + z1 * z1 - 1.0;
  const double s = g::detail::ellipse_root(r0, z0, z1, gq);
  auto G = [&](double x) {
    const double p = r0 * z0 / (x + r0);
    const double q = z1 / (x + 1.0);
    return p * p + q * q - 1.0;
  };
  CAD_CHECK(s > 0.0);  // query outside: s > 0
  CAD_CHECK(G(std::nextafter(s, -1e300)) >= 0.0 || G(s) >= 0.0);
  CAD_CHECK(G(std::nextafter(s, 1e300)) <= 0.0 || G(s) <= 0.0);
  CAD_CHECK(std::fabs(G(s)) < 1e-15);
  // Inside (g < 0): root in (z1 - 1, 0).
  const double z0i = 0.3, z1i = 0.4;
  const double si = g::detail::ellipse_root(r0, z0i, z1i, z0i * z0i + z1i * z1i - 1.0);
  CAD_CHECK(si > z1i - 1.0 && si < 0.0);
  const double pi0 = r0 * z0i / (si + r0), pi1 = z1i / (si + 1.0);
  CAD_CHECK(std::fabs(pi0 * pi0 + pi1 * pi1 - 1.0) < 1e-15);
  // Far outside: still converges.
  const double sf = g::detail::ellipse_root(1e6, 1e8, 1e3, 1e16);
  const double pf0 = 1e6 * 1e8 / (sf + 1e6), pf1 = 1e3 / (sf + 1.0);
  CAD_CHECK(std::fabs(pf0 * pf0 + pf1 * pf1 - 1.0) < 1e-12);
}
