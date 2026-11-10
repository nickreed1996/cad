// line_cylinder_test.cpp — acceptance tests for T-036: intersect(Line, Cylinder) in
// cad/geom/line_cylinder.hpp.
//
// No trigonometry is involved, so exact cases are checked exactly.
// - two crossings, a tangent line, a miss, crossings behind the origin, an offset rotated frame;
// - the parallel case, the strict min_sin test, NaN;
// - the small root of a nearly parallel line is accurate (the cancellation-free root formula);
// - random lines and cylinders against a long double reference: hit count, ascending order,
//   values, and hit points on the surface.
#include "cad/geom/line_cylinder.hpp"
#include "cad_test.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>

using cad::geom::Cylinder;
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

// Radius 3 around the line through (0, 0, 5) along +X; x_dir +Y, y_dir +Z.
long double ld(double x) { return static_cast<long double>(x); }

bool is_zero(double x) { return !(x < 0.0) && !(x > 0.0); }

Cylinder x_cylinder() {
  return Cylinder{Plane{Point3{0, 0, 5}, Vec3{0, 1, 0}, Vec3{0, 0, 1}, Vec3{1, 0, 0}}, 3.0};
}

}  // namespace

static_assert(noexcept(g::intersect(Line{}, Cylinder{}, 0.0)));

CAD_TEST(defaults) {
  const LineHits h;
  CAD_CHECK(h.count == 0);
  CAD_CHECK_EXACT(h.t[0], 0.0);
  CAD_CHECK_EXACT(h.t[1], 0.0);
}

CAD_TEST(two_crossings) {
  // Unit cylinder around Z; the X-parallel line through (-5, 0, 3) enters at x = -1, leaves at 1.
  const std::optional<LineHits> h = g::intersect(Line{Point3{-5, 0, 3}, Vec3{1, 0, 0}}, Cylinder{}, 0.0);
  CAD_CHECK(h.has_value());
  if (h) {
    CAD_CHECK(h->count == 2);
    CAD_CHECK_EXACT(h->t[0], 4.0);
    CAD_CHECK_EXACT(h->t[1], 6.0);
  }
  // Both crossings behind the origin.
  const std::optional<LineHits> b = g::intersect(Line{Point3{5, 0, 0}, Vec3{1, 0, 0}}, Cylinder{}, 0.0);
  CAD_CHECK(b.has_value());
  if (b) {
    CAD_CHECK(b->count == 2);
    CAD_CHECK_EXACT(b->t[0], -6.0);
    CAD_CHECK_EXACT(b->t[1], -4.0);
  }
}

CAD_TEST(tangent_and_miss) {
  // x = 1 touches the unit cylinder at (1, 0, 0): one double root, reported once.
  const std::optional<LineHits> t = g::intersect(Line{Point3{1, -5, 0}, Vec3{0, 1, 0}}, Cylinder{}, 0.0);
  CAD_CHECK(t.has_value());
  if (t) {
    CAD_CHECK(t->count == 1);
    CAD_CHECK_EXACT(t->t[0], 5.0);
    CAD_CHECK_EXACT(t->t[1], 0.0);
  }
  const std::optional<LineHits> m0 = g::intersect(Line{Point3{2, -5, 0}, Vec3{0, 1, 0}}, Cylinder{}, 0.0);
  CAD_CHECK(m0.has_value());
  if (m0) {
    CAD_CHECK(m0->count == 0);
    CAD_CHECK_EXACT(m0->t[0], 0.0);
    CAD_CHECK_EXACT(m0->t[1], 0.0);
  }
}

CAD_TEST(offset_rotated_frame) {
  // Axis through (0, 0, 5) along +X, radius 3; the Y-parallel line through (2, -10, 5) crosses the
  // cylinder at y = -3 and y = 3.
  const Line l{Point3{2, -10, 5}, Vec3{0, 1, 0}};
  const std::optional<LineHits> h = g::intersect(l, x_cylinder(), 0.0);
  CAD_CHECK(h.has_value());
  if (h) {
    CAD_CHECK(h->count == 2);
    CAD_CHECK_EXACT(h->t[0], 7.0);
    CAD_CHECK_EXACT(h->t[1], 13.0);
    const Point3 p = g::point_at(l, h->t[0]);
    CAD_CHECK_EXACT(p.y, -3.0);
  }
  // Moved along the axis (x) the answer is the same; moved off it in z it changes.
  const std::optional<LineHits> s = g::intersect(Line{Point3{-40, -10, 5}, Vec3{0, 1, 0}}, x_cylinder(), 0.0);
  CAD_CHECK(s.has_value() && s->count == 2);
  if (s) {
    CAD_CHECK_EXACT(s->t[0], 7.0);
    CAD_CHECK_EXACT(s->t[1], 13.0);
  }
  const std::optional<LineHits> z = g::intersect(Line{Point3{2, -10, 8}, Vec3{0, 1, 0}}, x_cylinder(), 0.0);
  CAD_CHECK(z.has_value() && z->count == 1);
  if (z) CAD_CHECK_EXACT(z->t[0], 10.0);
}

CAD_TEST(parallel_lines_and_the_tolerance) {
  // Parallel to the axis: outside, on the surface, inside.
  CAD_CHECK(!g::intersect(Line{Point3{3, 0, 0}, Vec3{0, 0, 1}}, Cylinder{}, 0.0).has_value());
  CAD_CHECK(!g::intersect(Line{Point3{1, 0, 0}, Vec3{0, 0, 1}}, Cylinder{}, 0.0).has_value());
  CAD_CHECK(!g::intersect(Line{Point3{0, 0.5, 0}, Vec3{0, 0, -1}}, Cylinder{}, 0.0).has_value());
  // |sin| = 0.5 exactly: strict test.
  const Line tilted{Point3{0, 0, 7}, Vec3{0, 0.5, std::sqrt(0.75)}};
  CAD_CHECK(!g::intersect(tilted, Cylinder{}, 0.5).has_value());
  const std::optional<LineHits> h = g::intersect(tilted, Cylinder{}, 0.25);
  CAD_CHECK(h.has_value());
  if (h) {
    // Through the axis: 2 along the line is 1 across it.
    CAD_CHECK(h->count == 2);
    CAD_CHECK_EXACT(h->t[0], -2.0);
    CAD_CHECK_EXACT(h->t[1], 2.0);
  }
  const double nan = std::numeric_limits<double>::quiet_NaN();
  CAD_CHECK(!g::intersect(Line{Point3{0, 0, 0}, Vec3{nan, 0, 0}}, Cylinder{}, 0.0).has_value());
}

CAD_TEST(small_root_of_a_nearly_parallel_line_is_accurate) {
  // Origin at oa = 1 + 2^-26 from the axis (oa * oa is exact, so cc is exact), direction with
  // in-plane part s. The crossings are at oa + s t = +1 and -1, so t = (1 - oa) / s and
  // (-1 - oa) / s, each a single rounding of exact numerators. The small root is where a
  // (-b + sqrt(d)) / (2a) formula cancels.
  const double oa = 1.0 + 0x1.0p-26;
  for (const double s : {3e-4, 7.1e-5, 1.3e-3, 2.9e-6}) {
    const Line l{Point3{oa, 0, 0}, Vec3{s, 0, std::sqrt(1.0 - s * s)}};
    const std::optional<LineHits> h = g::intersect(l, Cylinder{}, 0.0);
    CAD_CHECK(h.has_value());
    if (!h) continue;
    CAD_CHECK(h->count == 2);
    const double small = (1.0 - oa) / s;
    const double big = (-1.0 - oa) / s;
    CAD_CHECK_NEAR(h->t[1] / small, 1.0, 1e-13);
    CAD_CHECK_NEAR(h->t[0] / big, 1.0, 1e-13);
  }
}

CAD_TEST(random_lines_against_a_reference) {
  Lcg rng{36};
  int bad = 0;
  int compared = 0;
  int counts[3] = {0, 0, 0};
  for (int i = 0; i < 3000; ++i) {
    const std::optional<Plane> pl = g::make_plane(
        Point3{rng.uniform() * 100, rng.uniform() * 100, rng.uniform() * 100},
        Vec3{rng.uniform(), rng.uniform(), rng.uniform()},
        Vec3{rng.uniform(), rng.uniform(), rng.uniform()}, 1e-3);
    const double r = 0.5 + (rng.uniform() + 1.0) * 20.0;
    const std::optional<Line> l = g::make_line(
        Point3{rng.uniform() * 60, rng.uniform() * 60, rng.uniform() * 60},
        Vec3{rng.uniform(), rng.uniform(), rng.uniform()}, 1e-3);
    if (!pl || !l) continue;
    const Cylinder c{*pl, r};
    const std::optional<LineHits> h = g::intersect(*l, c, 1e-9);
    // Reference in long double: the in-plane origin p and direction d, |p + d t| = r.
    const std::array<double, 2> o = g::project(*pl, l->origin);
    const long double pa = ld(o[0]);
    const long double pb = ld(o[1]);
    const long double da = ld(m::dot(l->dir, pl->x_dir));
    const long double db = ld(m::dot(l->dir, pl->y_dir));
    const long double A = da * da + db * db;
    if (std::sqrt(static_cast<double>(A)) <= 1e-9) {
      bad += h ? 1 : 0;
      continue;
    }
    if (!h) {
      ++bad;
      continue;
    }
    const long double B = 2 * (pa * da + pb * db);
    const long double C = pa * pa + pb * pb - ld(r) * ld(r);
    const long double D = B * B - 4 * A * C;
    // Distance from the axis to the line, against r: decide the count where it is clear.
    const long double h2 = C + ld(r) * ld(r) - (B * B) / (4 * A);  // squared
    const long double hd = std::sqrt(std::fabs(h2));
    const bool clear = std::fabs(hd - ld(r)) > 1e-6L * ld(r) && A > 1e-4L;
    if (h->count < 0 || h->count > 2) {
      ++bad;
      continue;
    }
    ++counts[h->count];
    if (clear) bad += h->count == (hd < ld(r) ? 2 : 0) ? 0 : 1;
    if (h->count == 2) bad += h->t[0] < h->t[1] ? 0 : 1;
    for (std::size_t k = static_cast<std::size_t>(h->count); k < 2; ++k) bad += is_zero(h->t[k]) ? 0 : 1;
    if (clear && h->count == 2 && D > 0) {
      const long double sq = std::sqrt(D);
      const long double q = -0.5L * (B + (B < 0 ? -sq : sq));
      long double t0 = q / A;
      long double t1 = C / q;
      if (t1 < t0) {
        const long double tmp = t0;
        t0 = t1;
        t1 = tmp;
      }
      ++compared;
      bad += std::fabs(ld(h->t[0]) - t0) <= 1e-9L * (1 + std::fabs(t0)) ? 0 : 1;
      bad += std::fabs(ld(h->t[1]) - t1) <= 1e-9L * (1 + std::fabs(t1)) ? 0 : 1;
    }
    for (std::size_t k = 0; k < static_cast<std::size_t>(h->count); ++k) {
      const Point3 p = g::point_at(*l, h->t[k]);
      bad += std::fabs(g::signed_distance(c, p)) <= 1e-9 * (1.0 + std::fabs(h->t[k]) + 200.0) ? 0 : 1;
    }
  }
  CAD_CHECK(compared > 500);
  CAD_CHECK(counts[0] > 300);
  CAD_CHECK(counts[2] > 300);
  CAD_CHECK(bad == 0);
}
