// line_sphere_test.cpp — acceptance tests for T-039: intersect(Line, Sphere) in
// cad/geom/line_sphere.hpp, solved from the closest approach (docs/decisions/D-008).
//
// No trigonometry is involved, so exact cases are checked exactly.
// - two crossings, behind the origin, a tangent line, a miss, an offset sphere, a non-unit direction;
// - zero and NaN directions, NaN origin and radius: count 0;
// - far origins near tangency, axis-aligned and random: against long double references;
// - random lines and spheres: count, order, values, hit points on the surface.
#include "cad/geom/line_sphere.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>

using cad::geom::Line;
using cad::geom::LineHits;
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

long double ld(double x) { return static_cast<long double>(x); }

bool is_zero(double x) { return !(x < 0.0) && !(x > 0.0); }

// The closest-approach formulas in long double from the same doubles.
struct Ref {
  bool hit = false;
  long double t0 = 0;
  long double h = 0;
};
Ref reference(const Line& l, const Sphere& s) {
  const long double wx = ld(l.origin.x) - ld(s.frame.origin.x);
  const long double wy = ld(l.origin.y) - ld(s.frame.origin.y);
  const long double wz = ld(l.origin.z) - ld(s.frame.origin.z);
  const long double dx = ld(l.dir.x);
  const long double dy = ld(l.dir.y);
  const long double dz = ld(l.dir.z);
  const long double a = dx * dx + dy * dy + dz * dz;
  Ref r;
  r.t0 = -(wx * dx + wy * dy + wz * dz) / a;
  const long double fx = wx + dx * r.t0;
  const long double fy = wy + dy * r.t0;
  const long double fz = wz + dz * r.t0;
  const long double e = ld(s.radius) * ld(s.radius) - (fx * fx + fy * fy + fz * fz);
  r.hit = e > 0.0L;
  if (r.hit) r.h = std::sqrt(e / a);
  return r;
}

}  // namespace

static_assert(noexcept(g::intersect(Line{}, Sphere{})));

CAD_TEST(exact_cases) {
  // Unit sphere at the origin; the X axis line from x = -5.
  const LineHits two = g::intersect(Line{Point3{-5, 0, 0}, Vec3{1, 0, 0}}, Sphere{});
  CAD_CHECK(two.count == 2);
  CAD_CHECK_EXACT(two.t[0], 4.0);
  CAD_CHECK_EXACT(two.t[1], 6.0);
  const LineHits behind = g::intersect(Line{Point3{5, 0, 0}, Vec3{1, 0, 0}}, Sphere{});
  CAD_CHECK(behind.count == 2);
  CAD_CHECK_EXACT(behind.t[0], -6.0);
  CAD_CHECK_EXACT(behind.t[1], -4.0);
  // y = 1 touches the sphere at (0, 1, 0).
  const LineHits tan = g::intersect(Line{Point3{-5, 1, 0}, Vec3{1, 0, 0}}, Sphere{});
  CAD_CHECK(tan.count == 1);
  CAD_CHECK_EXACT(tan.t[0], 5.0);
  CAD_CHECK_EXACT(tan.t[1], 0.0);
  const LineHits miss = g::intersect(Line{Point3{-5, 2, 0}, Vec3{1, 0, 0}}, Sphere{});
  CAD_CHECK(miss.count == 0);
  CAD_CHECK_EXACT(miss.t[0], 0.0);
  CAD_CHECK_EXACT(miss.t[1], 0.0);
  // A tangent line in z: (0, 0, 1) is on the sphere.
  const LineHits tz = g::intersect(Line{Point3{3, 0, 1}, Vec3{-1, 0, 0}}, Sphere{});
  CAD_CHECK(tz.count == 1);
  CAD_CHECK_EXACT(tz.t[0], 3.0);
}

CAD_TEST(offset_sphere_and_non_unit_direction) {
  // Radius 3 centred at (0, 0, 5), frame rotated (only the centre matters).
  const Sphere s{Plane{Point3{0, 0, 5}, Vec3{0, 1, 0}, Vec3{0, 0, 1}, Vec3{1, 0, 0}}, 3.0};
  const Line l{Point3{10, 0, 5}, Vec3{-1, 0, 0}};
  const LineHits h = g::intersect(l, s);
  CAD_CHECK(h.count == 2);
  CAD_CHECK_EXACT(h.t[0], 7.0);
  CAD_CHECK_EXACT(h.t[1], 13.0);
  const Point3 p = g::point_at(l, h.t[0]);
  CAD_CHECK_EXACT(p.x, 3.0);
  // Direction (0, 3, 4), length 5: t is in units of |dir|. Radius 5 at the origin; the line through
  // (0, -6, -8) crosses at (0, -3, -4) (t = 1) and (0, 3, 4) (t = 3).
  const LineHits n = g::intersect(Line{Point3{0, -6, -8}, Vec3{0, 3, 4}}, Sphere{Plane{}, 5.0});
  CAD_CHECK(n.count == 2);
  CAD_CHECK_EXACT(n.t[0], 1.0);
  CAD_CHECK_EXACT(n.t[1], 3.0);
}

CAD_TEST(degenerate_input_gives_no_hits) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const LineHits zero = g::intersect(Line{Point3{0, 0, 0}, Vec3{0, 0, 0}}, Sphere{});
  CAD_CHECK(zero.count == 0);
  CAD_CHECK(is_zero(zero.t[0]) && is_zero(zero.t[1]));
  CAD_CHECK(g::intersect(Line{Point3{1, 0, 0}, Vec3{0, 0, 0}}, Sphere{}).count == 0);  // on the sphere
  CAD_CHECK(g::intersect(Line{Point3{0, 0, 0}, Vec3{nan, 0, 0}}, Sphere{}).count == 0);
  CAD_CHECK(g::intersect(Line{Point3{nan, 0, 0}, Vec3{1, 0, 0}}, Sphere{}).count == 0);
  CAD_CHECK(g::intersect(Line{Point3{-5, 0, 0}, Vec3{1, 0, 0}}, Sphere{Plane{}, nan}).count == 0);
}

CAD_TEST(far_origin_near_tangent_axis_aligned) {
  // Unit sphere; the line y = h, z = 0 along +X from x = -D. Hits at t = D -+ sqrt(1 - h^2).
  int cases = 0;
  for (const double D : {1e3, 3e4, 1e5}) {
    for (const double h : {0.5, 0.999, 0.999999, 0.99999999}) {
      const LineHits r = g::intersect(Line{Point3{-D, h, 0}, Vec3{1, 0, 0}}, Sphere{});
      CAD_CHECK(r.count == 2);
      const long double half = std::sqrt(1.0L - ld(h) * ld(h));
      const long double tol = 1e-13L * ld(D);
      CAD_CHECK(std::fabs(ld(r.t[0]) - (ld(D) - half)) <= tol);
      CAD_CHECK(std::fabs(ld(r.t[1]) - (ld(D) + half)) <= tol);
      ++cases;
    }
  }
  CAD_CHECK(cases == 12);
}

CAD_TEST(far_origin_near_tangent_random) {
  Lcg rng{39};
  int bad = 0;
  int tested = 0;
  for (int i = 0; i < 2000; ++i) {
    const Point3 c{rng.uniform() * 100, rng.uniform() * 100, rng.uniform() * 100};
    const double r = 0.5 + (rng.uniform() + 1.0) * 10.0;
    const Sphere s{Plane{c, Vec3{1, 0, 0}, Vec3{0, 1, 0}, Vec3{0, 0, 1}}, r};
    // Closest approach P at distance h = r (1 - gap) from the centre along a random unit vector n;
    // the direction is a random unit vector perpendicular to n.
    const std::optional<Vec3> n = m::normalized(Vec3{rng.uniform(), rng.uniform(), rng.uniform()}, 1e-3);
    const std::optional<Vec3> q = m::normalized(Vec3{rng.uniform(), rng.uniform(), rng.uniform()}, 1e-3);
    if (!n || !q) continue;
    const std::optional<Vec3> d = m::normalized(m::cross(*n, *q), 1e-3);
    if (!d) continue;
    const double gap = std::pow(10.0, -2.0 - 6.0 * (rng.uniform() + 1.0) / 2.0);  // 1e-2 .. 1e-8
    const Point3 p = c + *n * (r * (1.0 - gap));
    const double D = r * std::pow(10.0, 3.0 + (rng.uniform() + 1.0));  // 1e3 r .. 1e5 r
    const Line l{p - *d * D, *d};
    const Ref ref = reference(l, s);
    if (!ref.hit) continue;
    ++tested;
    const LineHits hit = g::intersect(l, s);
    if (hit.count != 2) {
      ++bad;
      continue;
    }
    // Near tangency the half chord is ill-conditioned; the closest-approach form stays near
    // 1e-12 D here, a quadratic from the origin reaches 1e-8 D.
    const long double tol = 1e-11L * ld(D);
    bad += std::fabs(ld(hit.t[0]) - (ref.t0 - ref.h)) <= tol ? 0 : 1;
    bad += std::fabs(ld(hit.t[1]) - (ref.t0 + ref.h)) <= tol ? 0 : 1;
  }
  CAD_CHECK(tested > 1500);
  CAD_CHECK(bad == 0);
}

CAD_TEST(random_lines_against_a_reference) {
  Lcg rng{3939};
  int bad = 0;
  int counts[3] = {0, 0, 0};
  for (int i = 0; i < 3000; ++i) {
    const Point3 c{rng.uniform() * 50, rng.uniform() * 50, rng.uniform() * 50};
    const double r = 0.5 + (rng.uniform() + 1.0) * 20.0;
    const Sphere s{Plane{c, Vec3{1, 0, 0}, Vec3{0, 1, 0}, Vec3{0, 0, 1}}, r};
    const double len = 0.1 + (rng.uniform() + 1.0) * 5.0;  // not unit
    const Line l{Point3{rng.uniform() * 60, rng.uniform() * 60, rng.uniform() * 60},
                 Vec3{rng.uniform() * len, rng.uniform() * len, rng.uniform() * len}};
    if (!(m::length(l.dir) > 1e-3)) continue;
    const LineHits h = g::intersect(l, s);
    if (h.count < 0 || h.count > 2) {
      ++bad;
      continue;
    }
    ++counts[h.count];
    const Ref ref = reference(l, s);
    // Where the reference is clearly inside or outside, the count agrees.
    const long double fx = ld(l.origin.x) - ld(c.x) + ld(l.dir.x) * ref.t0;
    const long double fy = ld(l.origin.y) - ld(c.y) + ld(l.dir.y) * ref.t0;
    const long double fz = ld(l.origin.z) - ld(c.z) + ld(l.dir.z) * ref.t0;
    const long double dist = std::sqrt(fx * fx + fy * fy + fz * fz);
    if (std::fabs(dist - ld(r)) > 1e-6L * ld(r)) bad += h.count == (dist < ld(r) ? 2 : 0) ? 0 : 1;
    if (h.count == 2 && ref.hit) {
      const long double tol = 1e-12L * (1.0L + std::fabs(ref.t0) + ref.h);
      bad += h.t[0] < h.t[1] ? 0 : 1;
      bad += std::fabs(ld(h.t[0]) - (ref.t0 - ref.h)) <= tol * 1e3L ? 0 : 1;
      bad += std::fabs(ld(h.t[1]) - (ref.t0 + ref.h)) <= tol * 1e3L ? 0 : 1;
      for (const double t : h.t) {
        const Point3 p = g::point_at(l, t);
        bad += std::fabs(g::signed_distance(s, p)) <= 1e-9 * (1.0 + r) ? 0 : 1;
      }
    }
    if (h.count < 2) bad += is_zero(h.t[1]) ? 0 : 1;
    if (h.count == 0) bad += is_zero(h.t[0]) ? 0 : 1;
  }
  CAD_CHECK(counts[0] > 300);
  CAD_CHECK(counts[2] > 300);
  CAD_CHECK(bad == 0);
}
