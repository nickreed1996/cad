// arc_extent_test.cpp — acceptance tests for T-258: on_arc, arc_extent and arc_box
// (cad/geom/arc_extent.hpp) — how far an arc of a circle reaches along a direction, and its box.
//
// - on_arc: an angle on the arc, off it, a whole turn away, at the ends give or take kArcPad; a
//   range of a full turn or more, a backwards range and a NaN are the whole circle;
// - arc_extent on a circle in the XY plane: quarter arcs, a half arc, a range past 2 pi, a full
//   circle, a direction across the circle's plane, a direction that is not a unit vector;
// - against sampling, for tilted and flipped frames and many ranges: the extent holds every point
//   of the arc and is no wider than the points need;
// - arc_box: the three axis extents; a full circle gives box(circle).
#include "cad/geom/arc_extent.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <limits>
#include <numbers>

#include "cad/geom/bounds.hpp"
#include "cad/geom/circle.hpp"
#include "cad/geom/plane.hpp"
#include "cad/math/box3.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"

namespace g = cad::geom;
using cad::math::Point3;
using cad::math::Vec3;

namespace {

constexpr double kPi = std::numbers::pi;

bool near(double a, double b, double eps = 1e-12) { return std::fabs(a - b) <= eps; }
bool is(const g::Extent& e, double lo, double hi, double eps = 1e-12) { return near(e.lo, lo, eps) && near(e.hi, hi, eps); }

// The corner circle of a rounded plate: center (6, 6, 0), radius 6, in the XY plane.
const g::Circle kCorner{g::Plane{Point3{6.0, 6.0, 0.0}, Vec3{1.0, 0.0, 0.0}, Vec3{0.0, 1.0, 0.0}, Vec3{0.0, 0.0, 1.0}}, 6.0};
const Vec3 kX{1.0, 0.0, 0.0};
const Vec3 kY{0.0, 1.0, 0.0};
const Vec3 kZ{0.0, 0.0, 1.0};

// The extent of the arc along dir by brute force: n + 1 points.
g::Extent sampled(const g::Circle& c, double t0, double t1, Vec3 dir, int n) {
  g::Extent e{std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()};
  for (int i = 0; i <= n; ++i) {
    const double s = t0 + (t1 - t0) * static_cast<double>(i) / static_cast<double>(n);
    const Point3 p = g::point_at(c, s);
    const double f = p.x * dir.x + p.y * dir.y + p.z * dir.z;
    if (f < e.lo) e.lo = f;
    if (f > e.hi) e.hi = f;
  }
  return e;
}

}  // namespace

CAD_TEST(angles_on_an_arc) {
  CAD_CHECK(g::on_arc(0.5, 0.0, 1.0) && g::on_arc(0.0, 0.0, 1.0) && g::on_arc(1.0, 0.0, 1.0));
  CAD_CHECK(!g::on_arc(1.5, 0.0, 1.0) && !g::on_arc(-0.5, 0.0, 1.0) && !g::on_arc(4.0, 0.0, 1.0));
  // Whole turns away is the same angle.
  CAD_CHECK(g::on_arc(0.5 + 2.0 * kPi, 0.0, 1.0) && g::on_arc(0.5 - 6.0 * kPi, 0.0, 1.0));
  CAD_CHECK(!g::on_arc(1.5 + 2.0 * kPi, 0.0, 1.0) && !g::on_arc(-0.5 - 4.0 * kPi, 0.0, 1.0));
  // A range that starts anywhere: 3 pi / 2 .. 5 pi / 2 holds angle 0 and angle pi / 2, not pi.
  CAD_CHECK(g::on_arc(0.0, 1.5 * kPi, 2.5 * kPi) && g::on_arc(0.25 * kPi, 1.5 * kPi, 2.5 * kPi));
  CAD_CHECK(!g::on_arc(kPi, 1.5 * kPi, 2.5 * kPi) && !g::on_arc(0.75 * kPi, 1.5 * kPi, 2.5 * kPi));
  // The ends, give or take kArcPad: just outside either end still counts, further out does not.
  CAD_CHECK(g::kArcPad > 0.0 && g::kArcPad <= 1e-8);
  CAD_CHECK(g::on_arc(1.0 + 0.5 * g::kArcPad, 0.0, 1.0) && g::on_arc(-0.5 * g::kArcPad, 0.0, 1.0));
  CAD_CHECK(!g::on_arc(1.0 + 20.0 * g::kArcPad, 0.0, 1.0) && !g::on_arc(-20.0 * g::kArcPad, 0.0, 1.0));
  // A full turn or more is every angle; so is a range that cannot be read.
  CAD_CHECK(g::on_arc(3.0, 0.0, 2.0 * kPi) && g::on_arc(-1.0, 1.0, 1.0 + 7.0) && g::on_arc(100.0, -50.0, 50.0));
  const double nan = std::numeric_limits<double>::quiet_NaN();
  CAD_CHECK(g::on_arc(3.0, 1.0, 0.0) && g::on_arc(3.0, nan, 1.0) && g::on_arc(3.0, 0.0, nan) && g::on_arc(nan, 0.0, 1.0));
  CAD_CHECK(g::on_arc(3.0, 0.0, std::numeric_limits<double>::infinity()));
  // A range of no width is its one angle.
  CAD_CHECK(g::on_arc(1.0, 1.0, 1.0) && !g::on_arc(2.0, 1.0, 1.0));
}

CAD_TEST(extents_in_the_plane) {
  // The corner's own quarter, pi .. 3 pi / 2: from (0, 6) round to (6, 0).
  CAD_CHECK(is(g::arc_extent(kCorner, kPi, 1.5 * kPi, kX), 0.0, 6.0));
  CAD_CHECK(is(g::arc_extent(kCorner, kPi, 1.5 * kPi, kY), 0.0, 6.0));
  // The opposite quarter, 0 .. pi / 2.
  CAD_CHECK(is(g::arc_extent(kCorner, 0.0, 0.5 * kPi, kX), 6.0, 12.0));
  CAD_CHECK(is(g::arc_extent(kCorner, 0.0, 0.5 * kPi, kY), 6.0, 12.0));
  // The upper half: all of X, the upper half of Y.
  CAD_CHECK(is(g::arc_extent(kCorner, 0.0, kPi, kX), 0.0, 12.0) && is(g::arc_extent(kCorner, 0.0, kPi, kY), 6.0, 12.0));
  // A slot's end, 3 pi / 2 .. 5 pi / 2: the right half.
  CAD_CHECK(is(g::arc_extent(kCorner, 1.5 * kPi, 2.5 * kPi, kX), 6.0, 12.0));
  CAD_CHECK(is(g::arc_extent(kCorner, 1.5 * kPi, 2.5 * kPi, kY), 0.0, 12.0));
  // A short arc with no extreme inside: its two ends.
  {
    const g::Extent e = g::arc_extent(kCorner, 0.2, 0.7, kX);
    CAD_CHECK(is(e, 6.0 + 6.0 * std::cos(0.7), 6.0 + 6.0 * std::cos(0.2)));
    const g::Extent f = g::arc_extent(kCorner, 0.2, 0.7, kY);
    CAD_CHECK(is(f, 6.0 + 6.0 * std::sin(0.2), 6.0 + 6.0 * std::sin(0.7)));
  }
  // The full circle, however it is written.
  for (const double t0 : {0.0, 1.0, -3.0}) {
    CAD_CHECK(is(g::arc_extent(kCorner, t0, t0 + 2.0 * kPi, kX), 0.0, 12.0));
    CAD_CHECK(is(g::arc_extent(kCorner, t0, t0 + 9.0, kY), 0.0, 12.0));
  }
  // A range that cannot be read is the whole circle.
  CAD_CHECK(is(g::arc_extent(kCorner, 1.0, 0.5, kX), 0.0, 12.0));
  // Across the circle's plane the arc does not move.
  CAD_CHECK(is(g::arc_extent(kCorner, 0.3, 2.0, kZ), 0.0, 0.0));
  const g::Circle high{g::Plane{Point3{1.0, 2.0, 7.5}, kX, kY, kZ}, 3.0};
  CAD_CHECK(is(g::arc_extent(high, 0.3, 2.0, kZ), 7.5, 7.5));
  // The direction need not be a unit vector: the extent is the dot product with it.
  CAD_CHECK(is(g::arc_extent(kCorner, kPi, 1.5 * kPi, Vec3{2.0, 0.0, 0.0}), 0.0, 12.0));
  CAD_CHECK(is(g::arc_extent(kCorner, kPi, 1.5 * kPi, Vec3{-1.0, 0.0, 0.0}), -6.0, 0.0));
  CAD_CHECK(is(g::arc_extent(kCorner, 0.0, 0.5 * kPi, Vec3{1.0, 1.0, 0.0}), 18.0, 12.0 + 6.0 * std::sqrt(2.0), 1e-9));
}

CAD_TEST(against_sampling) {
  const double s2 = std::sqrt(0.5);
  const g::Circle circles[] = {
      kCorner,
      // flipped: the parameter runs clockwise seen from +Z
      g::Circle{g::Plane{Point3{6.0, 6.0, 0.0}, kX, Vec3{0.0, -1.0, 0.0}, Vec3{0.0, 0.0, -1.0}}, 6.0},
      // upright, in the XZ plane
      g::Circle{g::Plane{Point3{-3.0, 5.0, 2.0}, kZ, kX, kY}, 2.5},
      // tilted 45 degrees about X
      g::Circle{g::Plane{Point3{10.0, -4.0, 1.0}, kX, Vec3{0.0, s2, s2}, Vec3{0.0, -s2, s2}}, 4.0},
  };
  const Vec3 dirs[] = {kX, kY, kZ, Vec3{0.6, 0.8, 0.0}, Vec3{1.0, -2.0, 0.5}};
  const double starts[] = {0.0, 0.4, 1.9, 3.3, 5.0, -2.0, 7.5};
  const double widths[] = {0.05, 0.9, kPi / 2.0, 2.2, kPi, 4.4, 6.0};
  int cases = 0;
  for (const g::Circle& c : circles)
    for (const Vec3 d : dirs)
      for (const double t0 : starts)
        for (const double w : widths) {
          const g::Extent e = g::arc_extent(c, t0, t0 + w, d);
          const g::Extent s = sampled(c, t0, t0 + w, d, 4000);
          const double scale = c.radius * cad::math::length(d);
          // Holds every sampled point, and is no wider than they need (the samples miss an
          // extreme by at most scale * step^2 / 8).
          CAD_CHECK(e.lo <= s.lo + 1e-12 * scale && e.hi >= s.hi - 1e-12 * scale);
          CAD_CHECK(s.lo - e.lo < 1e-6 * scale + 1e-12 && e.hi - s.hi < 1e-6 * scale + 1e-12);
          ++cases;
        }
  CAD_CHECK(cases == 4 * 5 * 7 * 7);
}

CAD_TEST(boxes) {
  const cad::math::Box3 b = g::arc_box(kCorner, kPi, 1.5 * kPi);
  CAD_CHECK(near(b.lo.x, 0.0) && near(b.lo.y, 0.0) && near(b.lo.z, 0.0) && near(b.hi.x, 6.0) && near(b.hi.y, 6.0) &&
            near(b.hi.z, 0.0));
  // A full circle: the circle's own box.
  const double s2 = std::sqrt(0.5);
  const g::Circle tilted{g::Plane{Point3{10.0, -4.0, 1.0}, kX, Vec3{0.0, s2, s2}, Vec3{0.0, -s2, s2}}, 4.0};
  const cad::math::Box3 full = g::arc_box(tilted, 0.0, 2.0 * kPi);
  const cad::math::Box3 want = g::box(tilted);
  CAD_CHECK(near(full.lo.x, want.lo.x, 1e-9) && near(full.lo.y, want.lo.y, 1e-9) && near(full.lo.z, want.lo.z, 1e-9));
  CAD_CHECK(near(full.hi.x, want.hi.x, 1e-9) && near(full.hi.y, want.hi.y, 1e-9) && near(full.hi.z, want.hi.z, 1e-9));
  // An arc of it: inside the full box, and it holds the arc's two ends.
  const cad::math::Box3 part = g::arc_box(tilted, 0.3, 1.1);
  CAD_CHECK(part.lo.x >= full.lo.x - 1e-12 && part.hi.x <= full.hi.x + 1e-12 && part.hi.z <= full.hi.z + 1e-12);
  for (const double s : {0.3, 0.7, 1.1}) {
    const Point3 p = g::point_at(tilted, s);
    CAD_CHECK(p.x >= part.lo.x - 1e-12 && p.x <= part.hi.x + 1e-12 && p.y >= part.lo.y - 1e-12 && p.y <= part.hi.y + 1e-12 &&
              p.z >= part.lo.z - 1e-12 && p.z <= part.hi.z + 1e-12);
  }
  CAD_CHECK(part.hi.x - part.lo.x < full.hi.x - full.lo.x - 1.0);
}
