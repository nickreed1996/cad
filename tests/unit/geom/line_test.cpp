// line_test.cpp — acceptance tests for T-033: Line and intersect(Line, Plane) in cad/geom/line.hpp.
//
// - exact cases: axis-aligned lines and planes, where every operation is exact;
// - failures: zero or non-finite direction, coincident points, parallel and in-plane lines, the
//   strict min_cos test, NaN;
// - pinned bits for a general line and plane, from an independent Python transcription of the
//   formulas in the same order (D-004);
// - random lines and planes: projection, distance and intersection consistent within explicit
//   tolerances.
#include "cad/geom/line.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>

using cad::geom::Line;
using cad::geom::Plane;
using cad::math::Point3;
using cad::math::Vec3;
namespace g = cad::geom;

namespace {

struct Lcg {
  std::uint64_t s;
  double uniform() {  // in [-1, 1)
    s = s * 6364136223846793005ULL + 1442695040888963407ULL;
    return static_cast<double>(s >> 11) * 0x1.0p-52 - 1.0;
  }
};

bool exact(Vec3 a, Vec3 b) {
  return !(a.x < b.x) && !(a.x > b.x) && !(a.y < b.y) && !(a.y > b.y) && !(a.z < b.z) &&
         !(a.z > b.z);
}
bool exact(Point3 a, Point3 b) { return exact(a - Point3{}, b - Point3{}); }

}  // namespace

static_assert(noexcept(g::make_line(Point3{}, Vec3{}, 0.0)));
static_assert(noexcept(g::line_through(Point3{}, Point3{}, 0.0)));
static_assert(noexcept(g::point_at(Line{}, 0.0)));
static_assert(noexcept(g::derivative(Line{})));
static_assert(noexcept(g::project(Line{}, Point3{})));
static_assert(noexcept(g::closest_point(Line{}, Point3{})));
static_assert(noexcept(g::distance(Line{}, Point3{})));
static_assert(noexcept(g::intersect(Line{}, Plane{}, 0.0)));

CAD_TEST(default_is_x_axis) {
  const Line l;
  CAD_CHECK(exact(l.origin, Point3{0, 0, 0}));
  CAD_CHECK(exact(l.dir, Vec3{1, 0, 0}));
  CAD_CHECK(exact(g::point_at(l, -2.5), Point3{-2.5, 0, 0}));
}

CAD_TEST(axis_aligned_line_is_exact) {
  const std::optional<Line> l = g::make_line(Point3{1, 2, 3}, Vec3{0, 5, 0}, 0.0);
  CAD_CHECK(l.has_value());
  if (!l) return;
  CAD_CHECK(exact(l->dir, Vec3{0, 1, 0}));
  CAD_CHECK(exact(g::point_at(*l, 4), Point3{1, 6, 3}));
  CAD_CHECK(exact(g::derivative(*l), Vec3{0, 1, 0}));
  CAD_CHECK_EXACT(g::project(*l, Point3{10, -3, 7}), -5.0);
  CAD_CHECK(exact(g::closest_point(*l, Point3{10, -3, 7}), Point3{1, -3, 3}));
  CAD_CHECK_EXACT(g::distance(*l, Point3{4, 9, 7}), 5.0);  // offset (3, 0, 4)
  CAD_CHECK_EXACT(g::distance(*l, Point3{1, 9, 3}), 0.0);
}

CAD_TEST(line_through_two_points) {
  const std::optional<Line> l = g::line_through(Point3{1, 1, 1}, Point3{1, 1, -3}, 0.0);
  CAD_CHECK(l.has_value());
  if (!l) return;
  CAD_CHECK(exact(l->origin, Point3{1, 1, 1}));
  CAD_CHECK(exact(l->dir, Vec3{0, 0, -1}));  // from a to b
  CAD_CHECK_EXACT(g::project(*l, Point3{1, 1, -3}), 4.0);
  CAD_CHECK(!g::line_through(Point3{2, 2, 2}, Point3{2, 2, 2}, 0.0).has_value());
  // min_length applies to |b - a| (inclusive): length exactly 4 fails at 4 and passes at 3.999.
  CAD_CHECK(!g::line_through(Point3{1, 1, 1}, Point3{1, 1, -3}, 4.0).has_value());
  CAD_CHECK(g::line_through(Point3{1, 1, 1}, Point3{1, 1, -3}, 3.999).has_value());
}

CAD_TEST(make_line_failures) {
  CAD_CHECK(!g::make_line(Point3{}, Vec3{0, 0, 0}, 0.0).has_value());
  CAD_CHECK(!g::make_line(Point3{}, Vec3{0, 0, 1e-9}, 1e-9).has_value());
  CAD_CHECK(g::make_line(Point3{}, Vec3{0, 0, 1e-9}, 0.0).has_value());
  const double inf = std::numeric_limits<double>::infinity();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  CAD_CHECK(!g::make_line(Point3{}, Vec3{inf, 0, 0}, 0.0).has_value());
  CAD_CHECK(!g::make_line(Point3{}, Vec3{0, nan, 0}, 0.0).has_value());
}

CAD_TEST(intersection_exact_cases) {
  const Plane xy;  // z = 0, normal +Z
  // Vertical line through (3, 4, 10) pointing down: crosses z = 0 at t = 10.
  const Line down{Point3{3, 4, 10}, Vec3{0, 0, -1}};
  const std::optional<double> t = g::intersect(down, xy, 0.0);
  CAD_CHECK(t.has_value());
  if (t) {
    CAD_CHECK_EXACT(*t, 10.0);
    CAD_CHECK(exact(g::point_at(down, *t), Point3{3, 4, 0}));
  }
  // Pointing up from below: t = 2 for origin z = -2.
  const std::optional<double> t2 = g::intersect(Line{Point3{0, 0, -2}, Vec3{0, 0, 1}}, xy, 0.0);
  CAD_CHECK(t2.has_value() && !(*t2 < 2.0) && !(*t2 > 2.0));
  // Crossing behind the origin gives a negative t: the line is infinite.
  const std::optional<double> t3 = g::intersect(Line{Point3{0, 0, 5}, Vec3{0, 0, 1}}, xy, 0.0);
  CAD_CHECK(t3.has_value() && !(*t3 < -5.0) && !(*t3 > -5.0));
  // A line already on the plane but not parallel: t = 0. -0.0 and 0.0 both count.
  const std::optional<double> t4 = g::intersect(Line{Point3{7, 7, 0}, Vec3{0, 0, 1}}, xy, 0.0);
  CAD_CHECK(t4.has_value() && !(*t4 < 0.0) && !(*t4 > 0.0));
  // A plane at x = 2 (normal +X) and a line along X from the origin.
  const Plane x2{Point3{2, 0, 0}, Vec3{0, 1, 0}, Vec3{0, 0, 1}, Vec3{1, 0, 0}};
  const std::optional<double> t5 = g::intersect(Line{}, x2, 0.0);
  CAD_CHECK(t5.has_value() && !(*t5 < 2.0) && !(*t5 > 2.0));
}

CAD_TEST(intersection_parallel_and_tolerance) {
  const Plane xy;
  // Parallel above the plane, and lying in it: both fail.
  CAD_CHECK(!g::intersect(Line{Point3{0, 0, 1}, Vec3{1, 0, 0}}, xy, 0.0).has_value());
  CAD_CHECK(!g::intersect(Line{Point3{0, 0, 0}, Vec3{0, 1, 0}}, xy, 0.0).has_value());
  // |cos| = 0.6 for direction (0.8, 0, 0.6): fails at min_cos 0.6 (strict), passes at 0.5.
  const Line slanted{Point3{0, 0, 3}, Vec3{0.8, 0, -0.6}};
  CAD_CHECK(!g::intersect(slanted, xy, 0.6).has_value());
  const std::optional<double> t = g::intersect(slanted, xy, 0.5);
  CAD_CHECK(t.has_value());
  if (t) CAD_CHECK_EXACT(*t, 5.0);  // -(3) / (-0.6) = 5 (rounded once: 3 / 0.6)
  // Negative cos counts by magnitude: direction (0.8, 0, 0.6) also passes at 0.5.
  CAD_CHECK(g::intersect(Line{Point3{0, 0, -3}, Vec3{0.8, 0, 0.6}}, xy, 0.5).has_value());
  // NaN in the direction makes denom NaN, which must fail.
  const double nan = std::numeric_limits<double>::quiet_NaN();
  CAD_CHECK(!g::intersect(Line{Point3{}, Vec3{0, 0, nan}}, xy, 0.0).has_value());
}

CAD_TEST(pinned_bits_general) {
  const std::optional<Line> l = g::make_line(Point3{0.5, -1.25, 2.0}, Vec3{0.6, 0.8, -0.35}, 1e-12);
  CAD_CHECK(l.has_value());
  if (!l) return;
  CAD_CHECK_EXACT(l->dir.x, 0x1.21f40a9f2d936p-1);
  CAD_CHECK_EXACT(l->dir.y, 0x1.829ab8d43cc48p-1);
  CAD_CHECK_EXACT(l->dir.z, -0x1.524761b9b52bep-2);
  const Point3 q{3.0, 1.0, -1.0};
  CAD_CHECK_EXACT(g::project(*l, q), 0x1.06c529a0414d9p+2);
  const Point3 cp = g::closest_point(*l, q);
  CAD_CHECK_EXACT(cp.x, 0x1.699f12d0ad53ep+1);
  CAD_CHECK_EXACT(cp.y, 0x1.d9a8322c78dfap+0);
  CAD_CHECK_EXACT(cp.z, 0x1.498cd419163c8p-1);
  CAD_CHECK_EXACT(g::distance(*l, q), 0x1.dbd894bc529b1p+0);
  // The general plane of T-030's pinned test.
  const std::optional<Plane> p =
      g::make_plane(Point3{1.5, -2.25, 0.75}, Vec3{0.3, -0.7, 1.1}, Vec3{1.0, 0.2, -0.4}, 1e-12);
  CAD_CHECK(p.has_value());
  if (!p) return;
  const std::optional<double> t = g::intersect(*l, *p, 0.0);
  CAD_CHECK(t.has_value());
  if (t) CAD_CHECK_EXACT(*t, 0x1.09e8b17ac3356p-1);
}

CAD_TEST(random_lines_are_consistent) {
  Lcg rng{33};
  int bad = 0;
  int crossings = 0;
  for (int i = 0; i < 2000; ++i) {
    const Point3 o{rng.uniform() * 100, rng.uniform() * 100, rng.uniform() * 100};
    const std::optional<Line> l =
        g::make_line(o, Vec3{rng.uniform(), rng.uniform(), rng.uniform()}, 1e-3);
    const std::optional<Plane> p = g::make_plane(
        Point3{rng.uniform() * 100, rng.uniform() * 100, rng.uniform() * 100},
        Vec3{rng.uniform(), rng.uniform(), rng.uniform()},
        Vec3{rng.uniform(), rng.uniform(), rng.uniform()}, 1e-3);
    if (!l || !p) continue;
    bad += std::fabs(cad::math::length(l->dir) - 1.0) <= 1e-15 * 4 ? 0 : 1;
    const double t = rng.uniform() * 50;
    // project inverts point_at; distance is 0 on the line and r for a perpendicular offset.
    bad += std::fabs(g::project(*l, g::point_at(*l, t)) - t) <= 1e-12 ? 0 : 1;
    bad += g::distance(*l, g::point_at(*l, t)) <= 1e-12 ? 0 : 1;
    // A perpendicular offset: any vector minus its component along dir.
    const Vec3 w{rng.uniform(), rng.uniform(), rng.uniform()};
    const Vec3 perp = w - l->dir * cad::math::dot(w, l->dir);
    const double plen = cad::math::length(perp);
    if (plen > 1e-3) {
      const Point3 off = g::point_at(*l, t) + perp * (3.0 / plen);
      bad += std::fabs(g::distance(*l, off) - 3.0) <= 1e-12 ? 0 : 1;
      bad += cad::math::approx_equal(g::closest_point(*l, off), g::point_at(*l, t), 1e-12) ? 0 : 1;
    }
    // Intersection: the point is on the plane.
    const std::optional<double> ti = g::intersect(*l, *p, 0.05);
    if (ti) {
      ++crossings;
      const double sd = g::signed_distance(*p, g::point_at(*l, *ti));
      // |t| can reach a few thousand when the line is nearly parallel; scale the tolerance by it.
      bad += std::fabs(sd) <= 1e-12 * (1.0 + std::fabs(*ti)) * 100.0 ? 0 : 1;
    } else {
      bad += std::fabs(cad::math::dot(l->dir, p->normal)) <= 0.05 ? 0 : 1;  // failed only if near-parallel
    }
  }
  CAD_CHECK(crossings > 1500);
  CAD_CHECK(bad == 0);
}
