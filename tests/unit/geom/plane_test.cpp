// plane_test.cpp — acceptance tests for T-030: Plane and its functions in cad/geom/plane.hpp.
//
// - exact cases: axis-aligned inputs, where every operation is exact;
// - make_plane failures: zero or tiny normal, x_hint parallel to the normal, the inclusive
//   min_length test;
// - pinned bits for a general input, computed by an independent transcription of the task's
//   formulas (Python floats, same operation order), since the order is fixed (D-004);
// - random planes: frame orthonormal and right-handed, point_at / project / signed_distance /
//   closest_point consistent, within explicit tolerances.
#include "cad/geom/plane.hpp"
#include "cad_test.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>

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

static_assert(noexcept(g::make_plane(Point3{}, Vec3{}, Vec3{}, 0.0)));
static_assert(noexcept(g::point_at(Plane{}, 0.0, 0.0)));
static_assert(noexcept(g::signed_distance(Plane{}, Point3{})));
static_assert(noexcept(g::project(Plane{}, Point3{})));
static_assert(noexcept(g::closest_point(Plane{}, Point3{})));
static_assert(noexcept(g::du(Plane{})));
static_assert(noexcept(g::dv(Plane{})));

CAD_TEST(default_is_xy_plane) {
  const Plane p;
  CAD_CHECK(exact(p.origin, Point3{0, 0, 0}));
  CAD_CHECK(exact(p.x_dir, Vec3{1, 0, 0}));
  CAD_CHECK(exact(p.y_dir, Vec3{0, 1, 0}));
  CAD_CHECK(exact(p.normal, Vec3{0, 0, 1}));
  CAD_CHECK(exact(g::point_at(p, 2.5, -3.0), Point3{2.5, -3.0, 0.0}));
  CAD_CHECK_EXACT(g::signed_distance(p, Point3{7, 8, -2}), -2.0);
}

CAD_TEST(axis_aligned_planes_are_exact) {
  // Normal +Z (not unit), x hint +X: the XY frame, at height 5.
  const std::optional<Plane> a = g::make_plane(Point3{1, 2, 5}, Vec3{0, 0, 3}, Vec3{2, 0, 0}, 0.0);
  CAD_CHECK(a.has_value());
  if (!a) return;
  CAD_CHECK(exact(a->normal, Vec3{0, 0, 1}));
  CAD_CHECK(exact(a->x_dir, Vec3{1, 0, 0}));
  CAD_CHECK(exact(a->y_dir, Vec3{0, 1, 0}));
  CAD_CHECK(exact(a->origin, Point3{1, 2, 5}));

  // Normal +X, x hint +Y: x = +Y, y = cross(+X, +Y) = +Z.
  const std::optional<Plane> b = g::make_plane(Point3{}, Vec3{4, 0, 0}, Vec3{0, 9, 0}, 0.0);
  CAD_CHECK(b.has_value());
  if (!b) return;
  CAD_CHECK(exact(b->x_dir, Vec3{0, 1, 0}));
  CAD_CHECK(exact(b->y_dir, Vec3{0, 0, 1}));
  CAD_CHECK(exact(b->normal, Vec3{1, 0, 0}));

  // The hint's component along the normal is removed: hint (3, 0, 7) with normal +Z gives x = +X.
  const std::optional<Plane> c = g::make_plane(Point3{}, Vec3{0, 0, 1}, Vec3{3, 0, 7}, 0.0);
  CAD_CHECK(c.has_value() && exact(c->x_dir, Vec3{1, 0, 0}) && exact(c->y_dir, Vec3{0, 1, 0}));

  // Normal -Z, hint +X: y = cross(-Z, +X) = -Y, a right-handed frame seen from below.
  const std::optional<Plane> d = g::make_plane(Point3{}, Vec3{0, 0, -1}, Vec3{1, 0, 0}, 0.0);
  CAD_CHECK(d.has_value() && exact(d->x_dir, Vec3{1, 0, 0}) && exact(d->y_dir, Vec3{0, -1, 0}) &&
            exact(d->normal, Vec3{0, 0, -1}));
}

CAD_TEST(evaluation_on_an_exact_plane) {
  const std::optional<Plane> b = g::make_plane(Point3{10, 20, 30}, Vec3{1, 0, 0}, Vec3{0, 1, 0}, 0.0);
  CAD_CHECK(b.has_value());
  if (!b) return;
  // x_dir = +Y, y_dir = +Z: (u, v) moves along Y and Z.
  CAD_CHECK(exact(g::point_at(*b, 2, 3), Point3{10, 22, 33}));
  CAD_CHECK(exact(g::du(*b), Vec3{0, 1, 0}));
  CAD_CHECK(exact(g::dv(*b), Vec3{0, 0, 1}));
  CAD_CHECK_EXACT(g::signed_distance(*b, Point3{14, 0, 0}), 4.0);
  CAD_CHECK_EXACT(g::signed_distance(*b, Point3{7, 0, 0}), -3.0);
  const std::array<double, 2> uv = g::project(*b, Point3{99, 25, 26});
  CAD_CHECK_EXACT(uv[0], 5.0);
  CAD_CHECK_EXACT(uv[1], -4.0);
  CAD_CHECK(exact(g::closest_point(*b, Point3{99, 25, 26}), Point3{10, 25, 26}));
}

CAD_TEST(make_plane_failures) {
  CAD_CHECK(!g::make_plane(Point3{}, Vec3{0, 0, 0}, Vec3{1, 0, 0}, 0.0).has_value());
  CAD_CHECK(!g::make_plane(Point3{}, Vec3{0, 0, 1}, Vec3{0, 0, 5}, 0.0).has_value());   // parallel
  CAD_CHECK(!g::make_plane(Point3{}, Vec3{0, 0, 1}, Vec3{0, 0, -5}, 0.0).has_value());  // antiparallel
  CAD_CHECK(!g::make_plane(Point3{}, Vec3{0, 0, 1}, Vec3{0, 0, 0}, 0.0).has_value());   // zero hint
  // min_length is inclusive (normalized rejects length <= min_length): a normal of length exactly 2
  // fails with min_length 2 and passes with 1.999 (the hint's perpendicular part, length 5, passes
  // both).
  CAD_CHECK(!g::make_plane(Point3{}, Vec3{0, 0, 2}, Vec3{5, 0, 0}, 2.0).has_value());
  CAD_CHECK(g::make_plane(Point3{}, Vec3{0, 0, 2}, Vec3{5, 0, 0}, 1.999).has_value());
  // The perpendicular part of the hint is tested too: hint (0.5, 0, 9) with normal +Z has a
  // perpendicular part of length 0.5: fails at min_length 0.5, passes at 0.25.
  CAD_CHECK(!g::make_plane(Point3{}, Vec3{0, 0, 1}, Vec3{0.5, 0, 9}, 0.5).has_value());
  CAD_CHECK(g::make_plane(Point3{}, Vec3{0, 0, 1}, Vec3{0.5, 0, 9}, 0.25).has_value());
  // Non-finite input fails (normalized rejects a non-finite length).
  CAD_CHECK(!g::make_plane(Point3{}, Vec3{0, 0, std::numeric_limits<double>::infinity()}, Vec3{1, 0, 0}, 0.0).has_value());
  CAD_CHECK(!g::make_plane(Point3{}, Vec3{0, 0, 1}, Vec3{std::numeric_limits<double>::quiet_NaN(), 0, 0}, 0.0).has_value());
}

CAD_TEST(pinned_bits_general_plane) {
  // Values from an independent Python transcription of the formulas in the task, in the same order.
  const std::optional<Plane> p =
      g::make_plane(Point3{1.5, -2.25, 0.75}, Vec3{0.3, -0.7, 1.1}, Vec3{1.0, 0.2, -0.4}, 1e-12);
  CAD_CHECK(p.has_value());
  if (!p) return;
  CAD_CHECK_EXACT(p->normal.x, 0x1.cb395ffe349b9p-3);
  CAD_CHECK_EXACT(p->normal.y, -0x1.0be177fef4057p-1);
  CAD_CHECK_EXACT(p->normal.z, 0x1.a4f497fe5ae40p-1);
  CAD_CHECK_EXACT(p->x_dir.x, 0x1.f2815eaa2e074p-1);
  CAD_CHECK_EXACT(p->x_dir.y, 0x1.58c0322ad4b29p-4);
  CAD_CHECK_EXACT(p->x_dir.z, -0x1.b2216e94bffd6p-3);
  CAD_CHECK_EXACT(p->y_dir.x, 0x1.55a9bc3c78448p-5);
  CAD_CHECK_EXACT(p->y_dir.y, 0x1.b2325f378381fp-1);
  CAD_CHECK_EXACT(p->y_dir.z, 0x1.0e7bb505348bbp-1);
  const Point3 q = g::point_at(*p, 2.0, -3.5);
  CAD_CHECK_EXACT(q.x, 0x1.a6916709c86fep+1);
  CAD_CHECK_EXACT(q.y, -0x1.43300816f2e34p+2);
  CAD_CHECK_EXACT(q.z, -0x1.85e0d86e4bf3cp+0);
  // At (3.3, -1.7) the two ways of associating the sum round differently: this pins
  // (origin + x_dir * u) + y_dir * v.
  const Point3 r = g::point_at(*p, 3.3, -1.7);
  CAD_CHECK_EXACT(r.x, 0x1.291882bfcbca1p+2);
  CAD_CHECK_EXACT(r.y, -0x1.b4fb3017f9f4dp+1);
  CAD_CHECK_EXACT(r.z, -0x1.b1faaef6c484dp-1);
  CAD_CHECK_EXACT(g::signed_distance(*p, Point3{4.0, 1.0, -2.0}), -0x1.b34e62fe4c88ep+1);
  const std::array<double, 2> uv = g::project(*p, Point3{4.0, 1.0, -2.0});
  CAD_CHECK_EXACT(uv[0], 0x1.a5321f44475e3p+1);
  CAD_CHECK_EXACT(uv[1], 0x1.68590487c6d87p+0);
}

CAD_TEST(random_planes_are_consistent) {
  Lcg rng{30};
  int bad = 0;
  int built = 0;
  for (int i = 0; i < 2000; ++i) {
    const Point3 o{rng.uniform() * 100, rng.uniform() * 100, rng.uniform() * 100};
    const Vec3 n{rng.uniform(), rng.uniform(), rng.uniform()};
    const Vec3 h{rng.uniform(), rng.uniform(), rng.uniform()};
    const std::optional<Plane> p = g::make_plane(o, n, h, 1e-3);
    if (!p) continue;
    ++built;
    const double t = 1e-15 * 8;  // a few ulps of 1
    bad += std::fabs(cad::math::length(p->x_dir) - 1.0) <= t ? 0 : 1;
    bad += std::fabs(cad::math::length(p->y_dir) - 1.0) <= t ? 0 : 1;
    bad += std::fabs(cad::math::length(p->normal) - 1.0) <= t ? 0 : 1;
    bad += std::fabs(cad::math::dot(p->x_dir, p->y_dir)) <= t ? 0 : 1;
    bad += std::fabs(cad::math::dot(p->x_dir, p->normal)) <= 1e-12 ? 0 : 1;  // xp loses digits
    bad += std::fabs(cad::math::dot(p->y_dir, p->normal)) <= 1e-12 ? 0 : 1;
    bad += cad::math::approx_equal(cad::math::cross(p->x_dir, p->y_dir), p->normal, 1e-12) ? 0 : 1;
    // The normal points the way the input normal did, and x stays on the hint's side.
    bad += cad::math::dot(p->normal, n) > 0.0 ? 0 : 1;
    bad += cad::math::dot(p->x_dir, h) > 0.0 ? 0 : 1;
    // Evaluation and projection invert each other; distance and closest point agree.
    const double u = rng.uniform() * 50;
    const double v = rng.uniform() * 50;
    const Point3 on = g::point_at(*p, u, v);
    const std::array<double, 2> uv = g::project(*p, on);
    bad += std::fabs(uv[0] - u) <= 1e-9 && std::fabs(uv[1] - v) <= 1e-9 ? 0 : 1;
    bad += std::fabs(g::signed_distance(*p, on)) <= 1e-9 ? 0 : 1;
    const Point3 off = on + p->normal * 7.0;
    bad += std::fabs(g::signed_distance(*p, off) - 7.0) <= 1e-9 ? 0 : 1;
    bad += cad::math::approx_equal(g::closest_point(*p, off), on, 1e-9) ? 0 : 1;
    bad += cad::math::approx_equal(g::du(*p), p->x_dir, 0.0) && cad::math::approx_equal(g::dv(*p), p->y_dir, 0.0) ? 0 : 1;
  }
  CAD_CHECK(built > 1900);
  CAD_CHECK(bad == 0);
}
