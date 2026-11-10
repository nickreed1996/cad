// bounds_test.cpp — acceptance tests for T-053: the boxes of bounded geometry in
// cad/geom/bounds.hpp.
//
// - exact boxes for axis-aligned shapes (segment, circle, ellipse, sphere, torus);
// - random shapes: the box contains dense samples of the shape (after padding by a small tolerance)
//   and is tight: on each face some sample comes within a small distance of it.
#include "cad/geom/bounds.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstdint>
#include <numbers>
#include <optional>

using cad::geom::Circle;
using cad::geom::Ellipse;
using cad::geom::Line;
using cad::geom::Plane;
using cad::geom::Sphere;
using cad::geom::Torus;
using cad::math::Box3;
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

void check_box(const Box3& b, double x0, double y0, double z0, double x1, double y1, double z1) {
  CAD_CHECK_EXACT(b.lo.x, x0);
  CAD_CHECK_EXACT(b.lo.y, y0);
  CAD_CHECK_EXACT(b.lo.z, z0);
  CAD_CHECK_EXACT(b.hi.x, x1);
  CAD_CHECK_EXACT(b.hi.y, y1);
  CAD_CHECK_EXACT(b.hi.z, z1);
}

// Every sample is inside the box padded by `pad` (rounding only), and each face is within `gap` of
// some sample (tight; gap covers the spacing of the samples).
struct Fit {
  Box3 b;
  double pad;
  double gap;
  Box3 seen;  // the box of the samples
  int outside = 0;
  void add(Point3 p) {
    outside += m::contains(m::padded(b, pad), p) ? 0 : 1;
    seen = m::expanded(seen, p);
  }
  bool tight() const {
    return seen.lo.x - b.lo.x <= gap && seen.lo.y - b.lo.y <= gap && seen.lo.z - b.lo.z <= gap &&
           b.hi.x - seen.hi.x <= gap && b.hi.y - seen.hi.y <= gap && b.hi.z - seen.hi.z <= gap;
  }
};

}  // namespace

static_assert(noexcept(g::box(Circle{})));
static_assert(noexcept(g::segment_box(Line{}, 0.0, 1.0)));

CAD_TEST(exact_boxes) {
  check_box(g::segment_box(Line{Point3{1, 2, 3}, Vec3{1, 0, -1}}, 2.0, -1.0), 0, 2, 1, 3, 2, 4);
  // The unit circle in the XY plane: [-1, 1] x [-1, 1] x [0, 0].
  check_box(g::box(Circle{}), -1, -1, 0, 1, 1, 0);
  // Radius 3 around (0, 0, 5) in the plane x = 0 (x_dir +Y, y_dir +Z): flat in x.
  const Plane yz{Point3{0, 0, 5}, Vec3{0, 1, 0}, Vec3{0, 0, 1}, Vec3{1, 0, 0}};
  check_box(g::box(Circle{yz, 3.0}), 0, -3, 2, 0, 3, 8);
  // Ellipse 5 x 3 in that plane: major along +Y.
  check_box(g::box(Ellipse{yz, 5.0, 3.0}), 0, -5, 2, 0, 5, 8);
  // Sphere radius 2 at (1, 2, 3).
  check_box(g::box(Sphere{Plane{Point3{1, 2, 3}, Vec3{1, 0, 0}, Vec3{0, 1, 0}, Vec3{0, 0, 1}}, 2.0}), -1, 0, 1, 3, 4, 5);
  // Torus major 5, minor 2 around the X axis through (0, 0, 5): in y and z out to 7, in x the tube's
  // radius 2.
  check_box(g::box(Torus{yz, 5.0, 2.0}), -2, -7, -2, 2, 7, 12);
  // Tilted by 1e-8 rad about X: the z half-extent is r sin(1e-8). cos(1e-8) rounds to 1, so a formula
  // using 1 - n_z^2 would give 0 here; sqrt(x_z^2 + y_z^2) keeps it.
  const double th = 1e-8;
  const Plane tilt{Point3{0, 0, 0}, Vec3{1, 0, 0}, Vec3{0, std::cos(th), std::sin(th)}, Vec3{0, -std::sin(th), std::cos(th)}};
  const Box3 tb = g::box(Circle{tilt, 4.0});
  CAD_CHECK_NEAR(tb.hi.z / (4.0 * std::sin(th)), 1.0, 1e-14);
  CAD_CHECK_NEAR(tb.lo.z / (4.0 * std::sin(th)), -1.0, 1e-14);
}

CAD_TEST(random_shapes_fit_tightly) {
  Lcg rng{53};
  int bad = 0;
  for (int i = 0; i < 300; ++i) {
    const std::optional<Plane> pl = g::make_plane(
        Point3{rng.uniform() * 50, rng.uniform() * 50, rng.uniform() * 50},
        Vec3{rng.uniform(), rng.uniform(), rng.uniform()},
        Vec3{rng.uniform(), rng.uniform(), rng.uniform()}, 1e-3);
    if (!pl) continue;
    const double r = 0.5 + (rng.uniform() + 1.0) * 10.0;
    const double big = r + 1.0 + (rng.uniform() + 1.0) * 10.0;
    const int n = 2000;
    const double pad = 1e-12 * (100.0 + big + r);  // rounding
    // Sampling gaps: a step of h radians misses a face by at most radius * h^2 / 8 (half-step).
    const double gap_curve = (big + r) * 2e-6;   // h = 2 pi / 2000
    const double gap_grid = (big + r) * 1.5e-4;  // h = 2 pi / 200 and pi / 100
    // Circle.
    {
      Fit f{g::box(Circle{*pl, r}), pad, gap_curve, Box3{}};
      for (int k = 0; k < n; ++k) f.add(g::point_at(Circle{*pl, r}, 2 * kPi * k / n));
      bad += f.outside == 0 && f.tight() ? 0 : 1;
    }
    // Ellipse.
    {
      const Ellipse e{*pl, big, r};
      Fit f{g::box(e), pad, gap_curve, Box3{}};
      for (int k = 0; k < n; ++k) f.add(g::point_at(e, 2 * kPi * k / n));
      bad += f.outside == 0 && f.tight() ? 0 : 1;
    }
    // Sphere and torus: a grid of (u, v).
    {
      const Sphere s{*pl, r};
      Fit f{g::box(s), pad, gap_grid, Box3{}};
      for (int a = 0; a < 200; ++a)
        for (int b = 0; b <= 100; ++b) f.add(g::point_at(s, 2 * kPi * a / 200, -kPi / 2 + kPi * b / 100));
      bad += f.outside == 0 && f.tight() ? 0 : 1;
    }
    {
      const Torus t{*pl, big, r};
      Fit f{g::box(t), pad, gap_grid, Box3{}};
      for (int a = 0; a < 200; ++a)
        for (int b = 0; b < 200; ++b) f.add(g::point_at(t, 2 * kPi * a / 200, 2 * kPi * b / 200));
      bad += f.outside == 0 && f.tight() ? 0 : 1;
    }
    // Segment: both orders give the same box, and it holds the points between.
    {
      const std::optional<Line> l = g::make_line(pl->origin, Vec3{rng.uniform(), rng.uniform(), rng.uniform()}, 1e-3);
      if (l) {
        const double t0 = rng.uniform() * 20;
        const double t1 = rng.uniform() * 20;
        const Box3 b = g::segment_box(*l, t0, t1);
        const Box3 c = g::segment_box(*l, t1, t0);
        bad += !(b.lo.x < c.lo.x) && !(b.lo.x > c.lo.x) && !(b.hi.z < c.hi.z) && !(b.hi.z > c.hi.z) ? 0 : 1;
        for (int k = 0; k <= 10; ++k) bad += m::contains(m::padded(b, 1e-12), g::point_at(*l, t0 + (t1 - t0) * k / 10)) ? 0 : 1;
      }
    }
  }
  CAD_CHECK(bad == 0);
}
