// line_cone_test.cpp — acceptance tests for T-052: intersect(Line, Cone) in cad/geom/line_cone.hpp.
//
// Trigonometry (the half-angle's sine and cosine) comes from the C library (D-004), so values are
// checked within tolerances.
// - lines across one nappe, across both nappes, along the axis through the apex, parallel to a
//   generator (one crossing), missing, lying on the cone (std::nullopt), zero direction;
// - a far origin gives the same hits (the shift of D-008);
// - random lines and cones against a long double sign-change search of the cone equation along the
//   line: same count where the roots are well separated, the same values, and hit points on the cone.
#include "cad/geom/line_cone.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstdint>
#include <limits>
#include <numbers>
#include <optional>
#include <vector>

using cad::geom::Cone;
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

constexpr double kPi = std::numbers::pi;

long double ld(double x) { return static_cast<long double>(x); }

// The cone equation along the line, in long double: ca^2 rho^2 - (R ca + h sa)^2 at l(t).
long double cone_f(const Cone& k, const Line& l, long double t) {
  const long double px = ld(l.origin.x) + ld(l.dir.x) * t - ld(k.frame.origin.x);
  const long double py = ld(l.origin.y) + ld(l.dir.y) * t - ld(k.frame.origin.y);
  const long double pz = ld(l.origin.z) + ld(l.dir.z) * t - ld(k.frame.origin.z);
  const long double a = px * ld(k.frame.x_dir.x) + py * ld(k.frame.x_dir.y) + pz * ld(k.frame.x_dir.z);
  const long double b = px * ld(k.frame.y_dir.x) + py * ld(k.frame.y_dir.y) + pz * ld(k.frame.y_dir.z);
  const long double h = px * ld(k.frame.normal.x) + py * ld(k.frame.normal.y) + pz * ld(k.frame.normal.z);
  const long double sa = std::sin(static_cast<long double>(k.half_angle));
  const long double ca = std::cos(static_cast<long double>(k.half_angle));
  const long double kk = ld(k.radius) * ca + h * sa;
  return ca * ca * (a * a + b * b) - kk * kk;
}

// Sign changes of cone_f on [lo, hi] in n steps, each refined by bisection.
std::vector<long double> sign_roots(const Cone& k, const Line& l, long double lo, long double hi, int n) {
  std::vector<long double> out;
  long double prev_t = lo;
  long double prev = cone_f(k, l, lo);
  for (int i = 1; i <= n; ++i) {
    const long double t = lo + (hi - lo) * static_cast<long double>(i) / static_cast<long double>(n);
    const long double f = cone_f(k, l, t);
    if ((prev < 0) != (f < 0)) {
      long double a = prev_t;
      long double b = t;
      for (int it = 0; it < 200; ++it) {
        const long double mid = 0.5L * (a + b);
        if ((cone_f(k, l, mid) < 0) == (prev < 0)) a = mid;
        else b = mid;
      }
      out.push_back(0.5L * (a + b));
    }
    prev = f;
    prev_t = t;
  }
  return out;
}

}  // namespace

static_assert(noexcept(g::intersect(Line{}, Cone{})));

CAD_TEST(basic_cases) {
  // Cone{}: radius 1 at z = 0, half-angle pi/4, axis Z. The X-parallel line at z = 0 crosses at
  // x = -+1; at z = 2 the radius is 3; at z = -3 (below the apex at z = -1) the other nappe has
  // radius 2.
  const std::optional<LineHits> a = g::intersect(Line{Point3{-5, 0, 0}, Vec3{1, 0, 0}}, Cone{});
  CAD_CHECK(a.has_value() && a->count == 2);
  if (a) {
    CAD_CHECK_NEAR(a->t[0], 4.0, 1e-14);
    CAD_CHECK_NEAR(a->t[1], 6.0, 1e-14);
  }
  const std::optional<LineHits> b = g::intersect(Line{Point3{-5, 0, 2}, Vec3{1, 0, 0}}, Cone{});
  CAD_CHECK(b.has_value() && b->count == 2);
  if (b) {
    CAD_CHECK_NEAR(b->t[0], 2.0, 1e-14);
    CAD_CHECK_NEAR(b->t[1], 8.0, 1e-14);
  }
  const std::optional<LineHits> c = g::intersect(Line{Point3{-5, 0, -3}, Vec3{1, 0, 0}}, Cone{});
  CAD_CHECK(c.has_value() && c->count == 2);
  if (c) {
    CAD_CHECK_NEAR(c->t[0], 3.0, 1e-14);
    CAD_CHECK_NEAR(c->t[1], 7.0, 1e-14);
  }
  // Along the axis: only the apex, a double root (count 1, or 2 hits within rounding of it).
  const std::optional<LineHits> ax = g::intersect(Line{Point3{0, 0, -10}, Vec3{0, 0, 1}}, Cone{});
  CAD_CHECK(ax.has_value() && ax->count >= 1);
  if (ax) {
    CAD_CHECK_NEAR(ax->t[0], 9.0, 1e-6);
    if (ax->count == 2) CAD_CHECK_NEAR(ax->t[1], 9.0, 1e-6);
  }
  // A vertical line at radius 3 crosses both nappes: at z = 2 (radius 1 + 2) and at z = -4.
  const std::optional<LineHits> v = g::intersect(Line{Point3{3, 0, -10}, Vec3{0, 0, 1}}, Cone{});
  CAD_CHECK(v.has_value() && v->count == 2);
  if (v) {
    CAD_CHECK_NEAR(v->t[0], 6.0, 1e-13);
    CAD_CHECK_NEAR(v->t[1], 12.0, 1e-13);
  }
  // Missing: a horizontal line at z = 0 passing at distance 2 from the axis (radius there is 1).
  const std::optional<LineHits> miss = g::intersect(Line{Point3{-5, 2, 0}, Vec3{1, 0, 0}}, Cone{});
  CAD_CHECK(miss.has_value() && miss->count == 0);
  if (miss) CAD_CHECK(!(miss->t[0] < 0.0) && !(miss->t[0] > 0.0) && !(miss->t[1] < 0.0) && !(miss->t[1] > 0.0));
  // Zero direction: count 0.
  const std::optional<LineHits> z = g::intersect(Line{Point3{0, 0, 0}, Vec3{0, 0, 0}}, Cone{});
  CAD_CHECK(z.has_value() && z->count == 0);
}

CAD_TEST(parallel_to_a_generator_and_lying_on_the_cone) {
  // Radius 0 (apex at the origin), half-angle pi/4: the generator at u = 0 runs along (1, 0, 1).
  const Cone k{Plane{}, 0.0, kPi / 4};
  // A line parallel to that generator, shifted in y: one crossing (A = 0, linear), with the unused
  // entry left 0.0.
  const Line par{Point3{0, 1, -5}, Vec3{std::sqrt(0.5), 0, std::sqrt(0.5)}};
  const std::optional<LineHits> p = g::intersect(par, k);
  CAD_CHECK(p.has_value());
  if (p && p->count == 1) {
    const Point3 q = g::point_at(par, p->t[0]);
    CAD_CHECK_NEAR(g::signed_distance(k, q), 0.0, 1e-9);
    CAD_CHECK(!(p->t[1] < 0.0) && !(p->t[1] > 0.0));
  } else {
    // Rounding in sa, ca may leave a tiny A: then the second root is far away. The near one is on
    // the cone.
    CAD_CHECK(p.has_value() && p->count == 2);
    if (p) {
      const double near = std::fabs(p->t[0]) < std::fabs(p->t[1]) ? p->t[0] : p->t[1];
      CAD_CHECK_NEAR(g::signed_distance(k, g::point_at(par, near)), 0.0, 1e-9);
    }
  }
  // A line along a generator, through the apex: in exact arithmetic A = B = C = 0 (every t is a
  // root, std::nullopt). sin and cos of pi/4 are rounded, so the coefficients may not all vanish;
  // accept std::nullopt or hits that all lie on the cone.
  // Exact zero coefficients: a hand-built Cone with half-angle 0 is a cylinder (sin 0 = 0 and
  // cos 0 = 1 exactly), and a line along its surface makes A = B = C = 0: every t is a root.
  CAD_CHECK(!g::intersect(Line{Point3{2, 0, 0}, Vec3{0, 0, 1}}, Cone{Plane{}, 2.0, 0.0}).has_value());
  const Line on{Point3{0, 0, 0}, Vec3{std::sqrt(0.5), 0, std::sqrt(0.5)}};
  const std::optional<LineHits> o = g::intersect(on, k);
  if (o) {
    CAD_CHECK(o->count >= 0 && o->count <= 2);
    for (int i = 0; i < o->count; ++i) {
      const Point3 q = g::point_at(on, o->t[static_cast<std::size_t>(i)]);
      CAD_CHECK_NEAR(g::signed_distance(k, q), 0.0, 1e-9);
    }
  }
}

CAD_TEST(far_origin) {
  // The same line as in basic_cases, its origin moved far back along itself: the same crossings.
  for (const double D : {1e3, 1e5, 1e7}) {
    const std::optional<LineHits> a = g::intersect(Line{Point3{-5 - D, 0, 2}, Vec3{1, 0, 0}}, Cone{});
    CAD_CHECK(a.has_value() && a->count == 2);
    if (a) {
      CAD_CHECK_NEAR(a->t[0] - D, 2.0, 1e-15 * D * 4);
      CAD_CHECK_NEAR(a->t[1] - D, 8.0, 1e-15 * D * 4);
    }
  }
}

CAD_TEST(random_lines_against_a_sign_search) {
  Lcg rng{52};
  int bad = 0;
  int compared = 0;
  int counts[3] = {0, 0, 0};
  for (int i = 0; i < 600; ++i) {
    const std::optional<Plane> pl = g::make_plane(
        Point3{rng.uniform() * 20, rng.uniform() * 20, rng.uniform() * 20},
        Vec3{rng.uniform(), rng.uniform(), rng.uniform()},
        Vec3{rng.uniform(), rng.uniform(), rng.uniform()}, 1e-3);
    if (!pl) continue;
    const double r = (rng.uniform() + 1.0) * 5.0;
    const double a = 0.2 + (rng.uniform() + 1.0) * 0.55;  // 0.2 .. 1.3 rad
    const Cone k{*pl, r, a};
    const std::optional<Line> l = g::make_line(
        pl->origin + Vec3{rng.uniform(), rng.uniform(), rng.uniform()} * 30.0,
        Vec3{rng.uniform(), rng.uniform(), rng.uniform()}, 1e-3);
    if (!l) continue;
    const std::optional<LineHits> h = g::intersect(*l, k);
    if (!h) {
      ++bad;  // a random line never lies on the cone
      continue;
    }
    if (h->count < 0 || h->count > 2) {
      ++bad;
      continue;
    }
    ++counts[h->count];
    if (h->count == 2) bad += h->t[0] <= h->t[1] ? 0 : 1;
    for (int j = 0; j < h->count; ++j) {
      const double t = h->t[static_cast<std::size_t>(j)];
      bad += std::fabs(g::signed_distance(k, g::point_at(*l, t))) <= 1e-9 * (1.0 + std::fabs(t) + r) ? 0 : 1;
    }
    // The sign search on [-400, 400]. A line nearly parallel to a generator has a second root far
    // away, outside the search; compare the roots with |t| < 300 only, and skip a case with a root
    // near the edge of the window (300 <= |t| <= 500) on either side.
    const std::vector<long double> all = sign_roots(k, *l, -400.0L, 400.0L, 40000);
    std::vector<long double> want;
    std::vector<double> got;
    bool edge = false;
    for (const long double w : all) {
      if (std::fabs(w) < 300.0L) want.push_back(w);
      else edge = true;
    }
    for (int j = 0; j < h->count; ++j) {
      const double t = h->t[static_cast<std::size_t>(j)];
      if (std::fabs(t) < 300.0) got.push_back(t);
      else if (std::fabs(t) <= 500.0) edge = true;
    }
    const bool separated = want.size() < 2 || std::fabs(want[1] - want[0]) > 1e-3L;
    if (edge || !separated) continue;
    ++compared;
    if (got.size() != want.size()) {
      ++bad;
      continue;
    }
    for (std::size_t j = 0; j < want.size(); ++j)
      bad += std::fabs(ld(got[j]) - want[j]) <= 1e-9L * (1.0L + std::fabs(want[j])) ? 0 : 1;
  }
  CAD_CHECK(compared > 400);
  CAD_CHECK(counts[0] > 50);
  CAD_CHECK(counts[2] > 100);
  CAD_CHECK(bad == 0);
}
