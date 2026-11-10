// torus_test.cpp — acceptance tests for T-045: Torus in cad/geom/torus.hpp.
//
// Trigonometry comes from the C library (D-004), so values that depend on sin, cos or atan2 are
// checked within explicit tolerances; (u, v) = (0, 0) and the non-trigonometric parts are checked
// exactly.
// - make_torus: the radius tests, non-finite radii;
// - evaluation and derivatives on a rotated, offset torus; the (u, v) convention;
// - project / closest_point / signed_distance: the four quarters of v, the axis and the tube's centre
//   line (both fail), the ranges, the strict tolerance, NaN;
// - random tori: points on the surface, outward unit normal perpendicular to both partials, partials
//   against finite differences, project inverting point_at, distances to random points.
#include "cad/geom/torus.hpp"
#include "cad_test.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numbers>
#include <optional>

using cad::geom::Plane;
using cad::geom::Torus;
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

// Major 5, minor 2, centred at (0, 0, 5); x_dir +Y, y_dir +Z, axis (normal) +X.
Torus x_torus() { return Torus{Plane{Point3{0, 0, 5}, Vec3{0, 1, 0}, Vec3{0, 0, 1}, Vec3{1, 0, 0}}, 5.0, 2.0}; }

double angle_diff(double a, double b) {
  const double d = std::fmod(std::fabs(a - b), g::kTwoPi);
  return d > kPi ? g::kTwoPi - d : d;
}

}  // namespace

static_assert(noexcept(g::make_torus(Plane{}, 2.0, 1.0, 0.0)));
static_assert(noexcept(g::point_at(Torus{}, 0.0, 0.0)));
static_assert(noexcept(g::du(Torus{}, 0.0, 0.0)));
static_assert(noexcept(g::dv(Torus{}, 0.0, 0.0)));
static_assert(noexcept(g::normal_at(Torus{}, 0.0, 0.0)));
static_assert(noexcept(g::project(Torus{}, Point3{}, 0.0)));
static_assert(noexcept(g::closest_point(Torus{}, Point3{}, 0.0)));
static_assert(noexcept(g::signed_distance(Torus{}, Point3{})));

CAD_TEST(defaults) {
  const Torus t;
  CAD_CHECK_EXACT(t.major, 2.0);
  CAD_CHECK_EXACT(t.minor, 1.0);
  const Point3 p = g::point_at(t, 0.0, 0.0);
  CAD_CHECK_EXACT(p.x, 3.0);
  CAD_CHECK_EXACT(p.y, 0.0);
  CAD_CHECK_EXACT(p.z, 0.0);
}

CAD_TEST(make_torus_checks_the_radii) {
  CAD_CHECK(g::make_torus(Plane{}, 5.0, 2.0, 0.0).has_value());
  CAD_CHECK(!g::make_torus(Plane{}, 5.0, 0.0, 0.0).has_value());   // no tube
  CAD_CHECK(!g::make_torus(Plane{}, 5.0, -1.0, 0.0).has_value());
  CAD_CHECK(!g::make_torus(Plane{}, 2.0, 2.0, 0.0).has_value());   // horn torus: no hole
  CAD_CHECK(!g::make_torus(Plane{}, 1.0, 2.0, 0.0).has_value());   // spindle torus
  CAD_CHECK(!g::make_torus(Plane{}, 5.0, 0.5, 0.5).has_value());   // minor == tolerance
  CAD_CHECK(g::make_torus(Plane{}, 5.0, 0.5, 0.25).has_value());
  CAD_CHECK(!g::make_torus(Plane{}, 3.0, 2.0, 1.0).has_value());   // hole 1 == tolerance
  CAD_CHECK(g::make_torus(Plane{}, 3.0, 2.0, 0.5).has_value());
  const double inf = std::numeric_limits<double>::infinity();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  CAD_CHECK(!g::make_torus(Plane{}, inf, 1.0, 0.0).has_value());
  CAD_CHECK(!g::make_torus(Plane{}, nan, 1.0, 0.0).has_value());
  CAD_CHECK(!g::make_torus(Plane{}, 5.0, nan, 0.0).has_value());
  CAD_CHECK(!g::make_torus(Plane{}, 5.0, inf, 0.0).has_value());
}

CAD_TEST(evaluation_on_a_rotated_torus) {
  const Torus t = x_torus();
  // (0, 0) is exact: centre + x_dir * (R + r).
  const Point3 p = g::point_at(t, 0.0, 0.0);
  CAD_CHECK_EXACT(p.x, 0.0);
  CAD_CHECK_EXACT(p.y, 7.0);
  CAD_CHECK_EXACT(p.z, 5.0);
  const Vec3 n0 = g::normal_at(t, 0.0, 0.0);
  CAD_CHECK_EXACT(n0.y, 1.0);
  CAD_CHECK_NEAR(n0.x, 0.0, 0.0);
  CAD_CHECK_NEAR(n0.z, 0.0, 0.0);
  const Vec3 du0 = g::du(t, 0.0, 0.0);
  CAD_CHECK_EXACT(du0.z, 7.0);  // length R + r on the outer equator
  const Vec3 dv0 = g::dv(t, 0.0, 0.0);
  CAD_CHECK_EXACT(dv0.x, 2.0);  // along the axis, length r
  // v = pi/2: on top of the tube (toward the normal, +X), at radius R from the axis.
  const Point3 top = g::point_at(t, 0.0, kPi / 2);
  CAD_CHECK_NEAR(top.x, 2.0, 1e-15);
  CAD_CHECK_NEAR(top.y, 5.0, 1e-15);
  CAD_CHECK_NEAR(top.z, 5.0, 1e-15);
  // v = pi: the inner equator, radius R - r.
  const Point3 in = g::point_at(t, 0.0, kPi);
  CAD_CHECK_NEAR(in.x, 0.0, 1e-15);
  CAD_CHECK_NEAR(in.y, 3.0, 1e-15);
  const Vec3 nin = g::normal_at(t, 0.0, kPi);
  CAD_CHECK_NEAR(nin.y, -1.0, 1e-15);  // outward from the tube: toward the axis
  CAD_CHECK_NEAR(m::length(g::du(t, 0.0, kPi)), 3.0, 1e-14);
  // u = pi/2: from x_dir (+Y) toward y_dir (+Z).
  const Point3 q = g::point_at(t, kPi / 2, 0.0);
  CAD_CHECK_NEAR(q.y, 0.0, 1e-14);
  CAD_CHECK_NEAR(q.z, 12.0, 1e-14);
}

CAD_TEST(project_and_distance) {
  const Torus t = x_torus();
  // (0, 9, 5): on the frame's x axis, 9 from the axis: d = 4, outside the tube by 2.
  const std::optional<std::array<double, 2>> out = g::project(t, Point3{0, 9, 5}, 0.0);
  CAD_CHECK(out.has_value());
  if (out) {
    CAD_CHECK_EXACT((*out)[0], 0.0);
    CAD_CHECK_EXACT((*out)[1], 0.0);
  }
  CAD_CHECK_EXACT(g::signed_distance(t, Point3{0, 9, 5}), 2.0);
  // (0, 4, 5): d = -1, inside the tube on the inner side: v = pi.
  const std::optional<std::array<double, 2>> inner = g::project(t, Point3{0, 4, 5}, 0.0);
  CAD_CHECK(inner.has_value());
  if (inner) CAD_CHECK_NEAR((*inner)[1], kPi, 1e-15);
  CAD_CHECK_EXACT(g::signed_distance(t, Point3{0, 4, 5}), -1.0);
  // (3, 5, 5): above the centre line (h = 3, d = 0): v = pi/2.
  const std::optional<std::array<double, 2>> up = g::project(t, Point3{3, 5, 5}, 0.0);
  CAD_CHECK(up.has_value());
  if (up) CAD_CHECK_NEAR((*up)[1], kPi / 2, 1e-15);
  CAD_CHECK_EXACT(g::signed_distance(t, Point3{3, 5, 5}), 1.0);
  // Below: v = 3pi/2, not -pi/2.
  const std::optional<std::array<double, 2>> down = g::project(t, Point3{-1, 5, 5}, 0.0);
  CAD_CHECK(down.has_value());
  if (down) CAD_CHECK_NEAR((*down)[1], 3 * kPi / 2, 1e-14);
  // u below the frame's x axis: (0, 0, -1) is at angle 3pi/2 (toward -y_dir = -Z).
  const std::optional<std::array<double, 2>> ul = g::project(t, Point3{0, 0, -1}, 0.0);
  CAD_CHECK(ul.has_value());
  if (ul) {
    CAD_CHECK_NEAR((*ul)[0], 3 * kPi / 2, 1e-14);
    CAD_CHECK_NEAR((*ul)[1], 0.0, 1e-15);  // rho 6 > R: outer side, h = 0
  }
  // The wrap in v: h = -1e-300 just below the outer equator rounds v up to 2pi, which is 0.
  const std::optional<std::array<double, 2>> wv = g::project(Torus{}, Point3{4, 0, -1e-300}, 0.0);
  CAD_CHECK(wv.has_value());
  if (wv) CAD_CHECK_EXACT((*wv)[1], 0.0);
  // closest_point: (3, 9, 5) is at u = 0 with d = 4 and h = 3, so 5 from the centre line point
  // (0, 5, 5); the closest point is 2 along that direction, (3, 4, 0) / 5: (1.2, 6.6, 5).
  const std::optional<Point3> cp = g::closest_point(t, Point3{3, 9, 5}, 0.0);
  CAD_CHECK(cp.has_value());
  if (cp) {
    CAD_CHECK_NEAR(cp->x, 1.2, 1e-14);
    CAD_CHECK_NEAR(cp->y, 6.6, 1e-14);
    CAD_CHECK_NEAR(cp->z, 5.0, 1e-14);
  }
  CAD_CHECK_EXACT(g::signed_distance(t, Point3{3, 9, 5}), 3.0);
}

CAD_TEST(the_axis_and_the_centre_line_fail) {
  const Torus t = x_torus();
  // On the axis (y = 0, z = 5): every u is equally close.
  CAD_CHECK(!g::project(t, Point3{7, 0, 5}, 0.0).has_value());
  CAD_CHECK(!g::closest_point(t, Point3{-3, 0, 5}, 0.0).has_value());
  CAD_CHECK_EXACT(g::signed_distance(t, Point3{0, 0, 5}), std::sqrt(25.0) - 2.0);
  // On the tube's centre line (rho = 5, h = 0): every v is equally close.
  CAD_CHECK(!g::project(t, Point3{0, 5, 5}, 0.0).has_value());
  CAD_CHECK(!g::project(t, Point3{0, 0, 0}, 0.0).has_value());  // rho 5 at u = 3pi/2
  CAD_CHECK_EXACT(g::signed_distance(t, Point3{0, 5, 5}), -2.0);
  // Strict tolerances.
  CAD_CHECK(!g::project(t, Point3{0, 0.5, 5}, 0.5).has_value());       // rho == tol
  CAD_CHECK(g::project(t, Point3{0, 0.5, 5}, 0.25).has_value());
  CAD_CHECK(!g::project(t, Point3{0, 5.5, 5}, 0.5).has_value());       // dist == tol
  CAD_CHECK(g::project(t, Point3{0, 5.5, 5}, 0.25).has_value());
  CAD_CHECK(!g::project(t, Point3{0.5, 5, 5}, 0.5).has_value());       // dist == tol, above
  const double nan = std::numeric_limits<double>::quiet_NaN();
  CAD_CHECK(!g::project(t, Point3{0, nan, 5}, 0.0).has_value());
  CAD_CHECK(!g::project(t, Point3{nan, 9, 5}, 0.0).has_value());
}

CAD_TEST(random_tori_are_consistent) {
  Lcg rng{45};
  int bad = 0;
  int built = 0;
  for (int i = 0; i < 1000; ++i) {
    const std::optional<Plane> pl = g::make_plane(
        Point3{rng.uniform() * 100, rng.uniform() * 100, rng.uniform() * 100},
        Vec3{rng.uniform(), rng.uniform(), rng.uniform()},
        Vec3{rng.uniform(), rng.uniform(), rng.uniform()}, 1e-3);
    if (!pl) continue;
    const double r = 0.5 + (rng.uniform() + 1.0) * 5.0;
    const double big = r + 0.5 + (rng.uniform() + 1.0) * 20.0;
    const std::optional<Torus> t = g::make_torus(*pl, big, r, 1e-9);
    if (!t) {
      ++bad;
      continue;
    }
    ++built;
    const double u = (rng.uniform() + 1.0) * kPi;
    const double v = (rng.uniform() + 1.0) * kPi;
    const Point3 p = g::point_at(*t, u, v);
    const double tol = 1e-12 * (1.0 + big + r + 200.0);
    bad += std::fabs(g::signed_distance(*t, p)) <= tol ? 0 : 1;
    bad += std::fabs(g::signed_distance(*pl, p) - r * std::sin(v)) <= tol ? 0 : 1;
    const Vec3 n = g::normal_at(*t, u, v);
    const Vec3 pu = g::du(*t, u, v);
    const Vec3 pv = g::dv(*t, u, v);
    bad += std::fabs(m::length(n) - 1.0) <= 1e-14 ? 0 : 1;
    bad += std::fabs(m::dot(n, pu)) <= tol ? 0 : 1;
    bad += std::fabs(m::dot(n, pv)) <= tol ? 0 : 1;
    // Outward from the tube: p minus r n is on the tube's centre line.
    const Point3 c = p - n * r;
    bad += std::fabs(g::signed_distance(*pl, c)) <= tol ? 0 : 1;
    bad += std::fabs(m::distance(c, pl->origin) - big) <= tol ? 0 : 1;
    const double h = 1e-5;
    const Vec3 fu = (g::point_at(*t, u + h, v) - g::point_at(*t, u - h, v)) / (2 * h);
    const Vec3 fv = (g::point_at(*t, u, v + h) - g::point_at(*t, u, v - h)) / (2 * h);
    bad += m::approx_equal(fu, pu, 1e-6 * (big + r) + 1e-6) ? 0 : 1;
    bad += m::approx_equal(fv, pv, 1e-6 * r + 1e-6) ? 0 : 1;
    const std::optional<std::array<double, 2>> back = g::project(*t, p, 1e-9);
    bad += back && !((*back)[0] < 0.0) && (*back)[0] < g::kTwoPi && !((*back)[1] < 0.0) &&
                   (*back)[1] < g::kTwoPi && angle_diff((*back)[0], u) <= 1e-10 &&
                   angle_diff((*back)[1], v) <= 1e-10
               ? 0
               : 1;
    const Point3 x{rng.uniform() * 100, rng.uniform() * 100, rng.uniform() * 100};
    const std::optional<Point3> cp = g::closest_point(*t, x, 1e-9);
    if (cp) {
      bad += std::fabs(g::signed_distance(*t, *cp)) <= tol ? 0 : 1;
      bad += std::fabs(m::distance(x, *cp) - std::fabs(g::signed_distance(*t, x))) <= 1e-9 ? 0 : 1;
    }
  }
  CAD_CHECK(built > 900);
  CAD_CHECK(bad == 0);
}
