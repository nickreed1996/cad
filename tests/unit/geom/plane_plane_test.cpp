// plane_plane_test.cpp — acceptance tests for T-040: intersect(Plane, Plane) in
// cad/geom/plane_plane.hpp.
//
// No trigonometry is involved, so exact cases are checked exactly.
// - axis-aligned planes: the line, its direction (set by the argument order) and its origin (the
//   point closest to the first plane's origin);
// - parallel planes, the strict min_sin test, NaN;
// - random planes: the origin on both planes and closest to p.origin, the direction unit and
//   perpendicular to both normals.
#include "cad/geom/plane_plane.hpp"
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
namespace m = cad::math;

namespace {

struct Lcg {
  std::uint64_t s;
  double uniform() {  // in [-1, 1)
    s = s * 6364136223846793005ULL + 1442695040888963407ULL;
    return static_cast<double>(s >> 11) * 0x1.0p-52 - 1.0;
  }
};

// The plane x = c: normal +X, x_dir +Y, y_dir +Z.
Plane plane_x(double c) { return Plane{Point3{c, 0, 0}, Vec3{0, 1, 0}, Vec3{0, 0, 1}, Vec3{1, 0, 0}}; }

}  // namespace

static_assert(noexcept(g::intersect(Plane{}, Plane{}, 0.0)));

CAD_TEST(axis_aligned_planes) {
  // z = 0 and x = 2 meet in the line x = 2, z = 0, along cross(+Z, +X) = +Y.
  const std::optional<Line> l = g::intersect(Plane{}, plane_x(2.0), 0.0);
  CAD_CHECK(l.has_value());
  if (l) {
    CAD_CHECK_EXACT(l->origin.x, 2.0);
    CAD_CHECK_EXACT(l->origin.y, 0.0);
    CAD_CHECK_EXACT(l->origin.z, 0.0);
    CAD_CHECK_EXACT(l->dir.x, 0.0);
    CAD_CHECK_EXACT(l->dir.y, 1.0);
    CAD_CHECK_EXACT(l->dir.z, 0.0);
  }
  // Swapping the arguments reverses the direction; the origin is now the point closest to (2, 0, 0).
  const std::optional<Line> r = g::intersect(plane_x(2.0), Plane{}, 0.0);
  CAD_CHECK(r.has_value());
  if (r) {
    CAD_CHECK_EXACT(r->dir.y, -1.0);
    CAD_CHECK_EXACT(r->origin.x, 2.0);
    CAD_CHECK_EXACT(r->origin.y, 0.0);
    CAD_CHECK_EXACT(r->origin.z, 0.0);
  }
  // The origin is the point of the line closest to p.origin, not q.origin: p is z = 3 with its origin
  // at (5, 7, 3), q is x = -1 with its origin at (-1, 40, -40). The line is x = -1, z = 3, and the
  // point closest to (5, 7, 3) is (-1, 7, 3).
  const Plane p{Point3{5, 7, 3}, Vec3{1, 0, 0}, Vec3{0, 1, 0}, Vec3{0, 0, 1}};
  const Plane q{Point3{-1, 40, -40}, Vec3{0, 1, 0}, Vec3{0, 0, 1}, Vec3{1, 0, 0}};
  const std::optional<Line> c = g::intersect(p, q, 0.0);
  CAD_CHECK(c.has_value());
  if (c) {
    CAD_CHECK_EXACT(c->origin.x, -1.0);
    CAD_CHECK_EXACT(c->origin.y, 7.0);
    CAD_CHECK_EXACT(c->origin.z, 3.0);
    CAD_CHECK_EXACT(c->dir.y, 1.0);
  }
}

CAD_TEST(an_oblique_pair_with_an_exact_answer) {
  // z = 0 and the plane through (0, 0, 4) with normal (0, 0.6, 0.8) (not exact in doubles, so y is
  // checked within a tolerance; x, z and the direction come out exact).
  const Plane q{Point3{0, 0, 4}, Vec3{1, 0, 0}, Vec3{0, 0.8, -0.6}, Vec3{0, 0.6, 0.8}};
  const std::optional<Line> l = g::intersect(Plane{}, q, 0.0);
  CAD_CHECK(l.has_value());
  if (l) {
    // The line is z = 0, 0.6 y + 0.8 (z - 4) = 0, so y = 16/3; its direction is cross(+Z, n2) = -X.
    CAD_CHECK_NEAR(l->origin.y, 16.0 / 3.0, 1e-14);
    CAD_CHECK_EXACT(l->origin.x, 0.0);
    CAD_CHECK_EXACT(l->origin.z, 0.0);
    CAD_CHECK_EXACT(l->dir.x, -1.0);
    CAD_CHECK_NEAR(g::signed_distance(q, l->origin), 0.0, 1e-14);
  }
}

CAD_TEST(parallel_planes_and_the_tolerance) {
  CAD_CHECK(!g::intersect(Plane{}, Plane{}, 0.0).has_value());  // coincident
  const Plane up{Point3{0, 0, 5}, Vec3{1, 0, 0}, Vec3{0, 1, 0}, Vec3{0, 0, 1}};
  CAD_CHECK(!g::intersect(Plane{}, up, 0.0).has_value());  // parallel, apart
  const Plane flip{Point3{0, 0, 5}, Vec3{1, 0, 0}, Vec3{0, -1, 0}, Vec3{0, 0, -1}};
  CAD_CHECK(!g::intersect(Plane{}, flip, 0.0).has_value());  // opposite normals
  // |sin| = 0.5 exactly: normal (0, 0.5, sqrt(0.75)) against +Z gives cross = (-0.5, 0, 0).
  const Plane tilted{Point3{0, 0, 0}, Vec3{1, 0, 0}, Vec3{0, std::sqrt(0.75), -0.5},
                     Vec3{0, 0.5, std::sqrt(0.75)}};
  CAD_CHECK(!g::intersect(Plane{}, tilted, 0.5).has_value());
  const std::optional<Line> ok = g::intersect(Plane{}, tilted, 0.25);
  CAD_CHECK(ok.has_value());
  if (ok) {
    CAD_CHECK_EXACT(ok->dir.x, -1.0);
    CAD_CHECK_EXACT(ok->origin.x, 0.0);
    CAD_CHECK_NEAR(ok->origin.y, 0.0, 0.0);
  }
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const Plane bad{Point3{0, 0, 0}, Vec3{1, 0, 0}, Vec3{0, 1, 0}, Vec3{nan, 0, 1}};
  CAD_CHECK(!g::intersect(Plane{}, bad, 0.0).has_value());
}

CAD_TEST(random_planes_are_consistent) {
  Lcg rng{40};
  int bad = 0;
  int built = 0;
  for (int i = 0; i < 3000; ++i) {
    const std::optional<Plane> p = g::make_plane(
        Point3{rng.uniform() * 100, rng.uniform() * 100, rng.uniform() * 100},
        Vec3{rng.uniform(), rng.uniform(), rng.uniform()},
        Vec3{rng.uniform(), rng.uniform(), rng.uniform()}, 1e-3);
    const std::optional<Plane> q = g::make_plane(
        Point3{rng.uniform() * 100, rng.uniform() * 100, rng.uniform() * 100},
        Vec3{rng.uniform(), rng.uniform(), rng.uniform()},
        Vec3{rng.uniform(), rng.uniform(), rng.uniform()}, 1e-3);
    if (!p || !q) continue;
    const double sin_pq = m::length(m::cross(p->normal, q->normal));
    const std::optional<Line> l = g::intersect(*p, *q, 1e-2);
    if (!(sin_pq > 1e-2)) {
      bad += l ? 1 : 0;
      continue;
    }
    if (!l) {
      ++bad;
      continue;
    }
    ++built;
    // Accuracy degrades as 1/sin for nearly parallel planes; scale the tolerance with it.
    const double tol = 1e-12 * (1.0 + 300.0 / sin_pq);
    bad += std::fabs(g::signed_distance(*p, l->origin)) <= tol ? 0 : 1;
    bad += std::fabs(g::signed_distance(*q, l->origin)) <= tol ? 0 : 1;
    bad += std::fabs(m::length(l->dir) - 1.0) <= 1e-15 ? 0 : 1;
    bad += std::fabs(m::dot(l->dir, p->normal)) <= 1e-14 ? 0 : 1;
    bad += std::fabs(m::dot(l->dir, q->normal)) <= 1e-14 ? 0 : 1;
    // Closest to p.origin: the offset is perpendicular to the line.
    bad += std::fabs(m::dot(l->origin - p->origin, l->dir)) <= tol ? 0 : 1;
    // Same handedness as cross(p.normal, q.normal).
    bad += m::dot(l->dir, m::cross(p->normal, q->normal)) > 0.0 ? 0 : 1;
    // Points along the line stay on both planes.
    const Point3 far = g::point_at(*l, 77.0);
    bad += std::fabs(g::signed_distance(*p, far)) <= tol * 10 ? 0 : 1;
    bad += std::fabs(g::signed_distance(*q, far)) <= tol * 10 ? 0 : 1;
  }
  CAD_CHECK(built > 2500);
  CAD_CHECK(bad == 0);
}
