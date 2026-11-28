// meet2_test.cpp — acceptance tests for T-392: where a segment meets a circle and where two circles
// meet, in 2D, within a length tolerance (cad/geom/meet2.hpp: segment_circle, circle_circle; D-056).
//
// - segment_circle: two points in order along the segment, one at a tangent (within tol), the ends of
//   the segment within tol, none for a miss or a zero-length segment;
// - circle_circle: two points (left of c0->c1 first), one at an outer or inner tangent (within tol),
//   none apart or nested, `same_circle` for two circles with one center and one radius;
// - the exact formulas: chosen inputs give exact outputs bit for bit.
#include "cad/geom/meet2.hpp"
#include "cad_test.hpp"

#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>

#include "cad/math/point2.hpp"

namespace g = cad::geom;
using cad::math::Point2;

namespace {

bool same(double a, double b) { return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b); }
bool at(Point2 p, double x, double y) { return same(p.x, x) && same(p.y, y); }
bool near(Point2 p, double x, double y, double e = 1e-12) { return std::fabs(p.x - x) <= e && std::fabs(p.y - y) <= e; }

constexpr double kTol = 1e-9;

}  // namespace

CAD_TEST(segment_through_a_circle) {
  {
    const g::Meet2 m = g::segment_circle({-10.0, 0.0}, {10.0, 0.0}, {0.0, 0.0}, 5.0, kTol);
    CAD_CHECK(m.count == 2u && !m.same_circle && at(m.p[0], -5.0, 0.0) && at(m.p[1], 5.0, 0.0));
  }
  {  // The other way round: the order follows the segment.
    const g::Meet2 m = g::segment_circle({10.0, 0.0}, {-10.0, 0.0}, {0.0, 0.0}, 5.0, kTol);
    CAD_CHECK(m.count == 2u && at(m.p[0], 5.0, 0.0) && at(m.p[1], -5.0, 0.0));
  }
  {  // Off the center: the chord at y = 3 of a circle of radius 5 runs from x = -4 to 4.
    const g::Meet2 m = g::segment_circle({-8.0, 3.0}, {8.0, 3.0}, {0.0, 0.0}, 5.0, kTol);
    CAD_CHECK(m.count == 2u && at(m.p[0], -4.0, 3.0) && at(m.p[1], 4.0, 3.0));
  }
  {  // A slanted segment, a circle off the origin: points on both, in order.
    const g::Meet2 m = g::segment_circle({0.0, 0.0}, {20.0, 10.0}, {10.0, 5.0}, 3.0, kTol);
    CAD_REQUIRE(m.count == 2u);
    const double k = 3.0 / std::sqrt(500.0);
    CAD_CHECK(near(m.p[0], 10.0 - 20.0 * k, 5.0 - 10.0 * k) && near(m.p[1], 10.0 + 20.0 * k, 5.0 + 10.0 * k));
    CAD_CHECK(m.p[0].x < m.p[1].x);
  }
}

CAD_TEST(segment_ends_and_tangents) {
  {  // Starting inside: only the way out.
    const g::Meet2 m = g::segment_circle({0.0, 0.0}, {10.0, 0.0}, {0.0, 0.0}, 5.0, kTol);
    CAD_CHECK(m.count == 1u && at(m.p[0], 5.0, 0.0));
  }
  {  // Ending inside: only the way in.
    const g::Meet2 m = g::segment_circle({-10.0, 0.0}, {1.0, 0.0}, {0.0, 0.0}, 5.0, kTol);
    CAD_CHECK(m.count == 1u && near(m.p[0], -5.0, 0.0));
  }
  {  // Wholly inside, wholly outside along the line, wholly outside beside it.
    CAD_CHECK(g::segment_circle({-1.0, 0.0}, {1.0, 0.0}, {0.0, 0.0}, 5.0, kTol).count == 0u);
    CAD_CHECK(g::segment_circle({6.0, 0.0}, {9.0, 0.0}, {0.0, 0.0}, 5.0, kTol).count == 0u);
    CAD_CHECK(g::segment_circle({-9.0, 7.0}, {9.0, 7.0}, {0.0, 0.0}, 5.0, kTol).count == 0u);
  }
  {  // An end exactly on the circle counts; just past it by less than tol counts; by more does not.
    CAD_CHECK(g::segment_circle({5.0, 0.0}, {9.0, 0.0}, {0.0, 0.0}, 5.0, kTol).count == 1u);
    const g::Meet2 m = g::segment_circle({5.0 + 0.5e-9, 0.0}, {9.0, 0.0}, {0.0, 0.0}, 5.0, kTol);
    CAD_CHECK(m.count == 1u && near(m.p[0], 5.0, 0.0));
    CAD_CHECK(g::segment_circle({5.0 + 2e-9, 0.0}, {9.0, 0.0}, {0.0, 0.0}, 5.0, kTol).count == 0u);
    // The same at the far end: a segment ending within tol short of the circle still reaches it.
    const g::Meet2 f = g::segment_circle({-9.0, 0.0}, {5.0 - 0.5e-9, 0.0}, {0.0, 0.0}, 5.0, kTol);
    CAD_CHECK(f.count == 2u && near(f.p[0], -5.0, 0.0) && near(f.p[1], 5.0, 0.0));
    CAD_CHECK(g::segment_circle({-9.0, 0.0}, {5.0 - 2e-9, 0.0}, {0.0, 0.0}, 5.0, kTol).count == 1u);
  }
  {  // Tangent: one point, the foot of the perpendicular from the center.
    const g::Meet2 m = g::segment_circle({-9.0, 5.0}, {9.0, 5.0}, {0.0, 0.0}, 5.0, kTol);
    CAD_CHECK(m.count == 1u && at(m.p[0], 0.0, 5.0));
    // Within tol of tangent, from either side: still one point at the foot.
    const g::Meet2 in = g::segment_circle({-9.0, 5.0 - 0.5e-9}, {9.0, 5.0 - 0.5e-9}, {0.0, 0.0}, 5.0, kTol);
    CAD_CHECK(in.count == 1u && at(in.p[0], 0.0, 5.0 - 0.5e-9));
    const g::Meet2 out = g::segment_circle({-9.0, 5.0 + 0.5e-9}, {9.0, 5.0 + 0.5e-9}, {0.0, 0.0}, 5.0, kTol);
    CAD_CHECK(out.count == 1u && at(out.p[0], 0.0, 5.0 + 0.5e-9));
    // Farther than tol outside: none. Farther than tol inside: two.
    CAD_CHECK(g::segment_circle({-9.0, 5.0 + 2e-9}, {9.0, 5.0 + 2e-9}, {0.0, 0.0}, 5.0, kTol).count == 0u);
    CAD_CHECK(g::segment_circle({-9.0, 5.0 - 2e-9}, {9.0, 5.0 - 2e-9}, {0.0, 0.0}, 5.0, kTol).count == 2u);
    // A tangent point beyond the segment's end: none.
    CAD_CHECK(g::segment_circle({1.0, 5.0}, {9.0, 5.0}, {0.0, 0.0}, 5.0, kTol).count == 0u);
  }
  {  // A segment of zero length meets nothing, even on the circle.
    CAD_CHECK(g::segment_circle({5.0, 0.0}, {5.0, 0.0}, {0.0, 0.0}, 5.0, kTol).count == 0u);
  }
}

CAD_TEST(two_circles) {
  {  // Crossing: left of c0->c1 first.
    const g::Meet2 m = g::circle_circle({0.0, 0.0}, 5.0, {8.0, 0.0}, 5.0, kTol);
    CAD_CHECK(m.count == 2u && !m.same_circle && at(m.p[0], 4.0, 3.0) && at(m.p[1], 4.0, -3.0));
    const g::Meet2 r = g::circle_circle({8.0, 0.0}, 5.0, {0.0, 0.0}, 5.0, kTol);
    CAD_CHECK(r.count == 2u && at(r.p[0], 4.0, -3.0) && at(r.p[1], 4.0, 3.0));
  }
  {  // Different radii, centers on the y axis: r0 = 5 at the origin, r1 = 3 at (0, 4) -> (+-3, 4)?
     // a = (16 + 25 - 9) / 8 = 4, h = 3: points (-3, 4) then (3, 4).
    const g::Meet2 m = g::circle_circle({0.0, 0.0}, 5.0, {0.0, 4.0}, 3.0, kTol);
    CAD_CHECK(m.count == 2u && at(m.p[0], -3.0, 4.0) && at(m.p[1], 3.0, 4.0));
  }
  {  // Outer tangent, inner tangent: one point on the line of centers.
    const g::Meet2 o = g::circle_circle({0.0, 0.0}, 5.0, {8.0, 0.0}, 3.0, kTol);
    CAD_CHECK(o.count == 1u && at(o.p[0], 5.0, 0.0));
    const g::Meet2 i = g::circle_circle({0.0, 0.0}, 5.0, {2.0, 0.0}, 3.0, kTol);
    CAD_CHECK(i.count == 1u && at(i.p[0], 5.0, 0.0));
    // Within tol of tangent: one point.
    CAD_CHECK(g::circle_circle({0.0, 0.0}, 5.0, {8.0 + 0.5e-9, 0.0}, 3.0, kTol).count == 1u);
    CAD_CHECK(g::circle_circle({0.0, 0.0}, 5.0, {8.0 - 0.5e-9, 0.0}, 3.0, kTol).count == 1u);
    CAD_CHECK(g::circle_circle({0.0, 0.0}, 5.0, {2.0 + 0.5e-9, 0.0}, 3.0, kTol).count == 1u);
    CAD_CHECK(g::circle_circle({0.0, 0.0}, 5.0, {2.0 - 0.5e-9, 0.0}, 3.0, kTol).count == 1u);
    // Beyond tol: apart, or two points.
    CAD_CHECK(g::circle_circle({0.0, 0.0}, 5.0, {8.0 + 2e-9, 0.0}, 3.0, kTol).count == 0u);
    CAD_CHECK(g::circle_circle({0.0, 0.0}, 5.0, {8.0 - 2e-9, 0.0}, 3.0, kTol).count == 2u);
    CAD_CHECK(g::circle_circle({0.0, 0.0}, 5.0, {2.0 - 2e-9, 0.0}, 3.0, kTol).count == 0u);
  }
  {  // Apart, nested.
    CAD_CHECK(g::circle_circle({0.0, 0.0}, 5.0, {20.0, 0.0}, 3.0, kTol).count == 0u);
    CAD_CHECK(g::circle_circle({0.0, 0.0}, 5.0, {1.0, 0.0}, 1.0, kTol).count == 0u);
    CAD_CHECK(g::circle_circle({1.0, 0.0}, 1.0, {0.0, 0.0}, 5.0, kTol).count == 0u);
  }
  {  // One center: the same circle (within tol), or two that never meet.
    const g::Meet2 s = g::circle_circle({3.0, 4.0}, 5.0, {3.0, 4.0}, 5.0, kTol);
    CAD_CHECK(s.count == 0u && s.same_circle);
    const g::Meet2 s2 = g::circle_circle({3.0, 4.0}, 5.0, {3.0 + 0.5e-9, 4.0}, 5.0 + 0.5e-9, kTol);
    CAD_CHECK(s2.count == 0u && s2.same_circle);
    const g::Meet2 d = g::circle_circle({3.0, 4.0}, 5.0, {3.0, 4.0}, 6.0, kTol);
    CAD_CHECK(d.count == 0u && !d.same_circle);
  }
  {  // A default Meet2 is empty.
    const g::Meet2 e{};
    CAD_CHECK(e.count == 0u && !e.same_circle);
  }
}

CAD_TEST(the_formulas) {
  // A slanted crossing with exact values: circle at (1, 1) radius 5, chord along y = x... use the
  // segment from (-2, 5) to (4, -3) (direction (3, -4) / 5) through (1, 1): points (1 -+ 3, 1 +- 4).
  const g::Meet2 m = g::segment_circle({-2.0, 5.0}, {4.0, -3.0}, {1.0, 1.0}, 5.0, kTol);
  CAD_REQUIRE(m.count == 2u);
  CAD_CHECK(at(m.p[0], -2.0, 5.0) && at(m.p[1], 4.0, -3.0));
  // Circles: c0 (1, 2) r 10, c1 (7, 10) r 10 (D = 10, a = 5, h = sqrt(75)).
  const g::Meet2 c = g::circle_circle({1.0, 2.0}, 10.0, {7.0, 10.0}, 10.0, kTol);
  CAD_REQUIRE(c.count == 2u);
  const double h = std::sqrt(100.0 - 25.0);
  const double ux = 6.0 / 10.0;
  const double uy = 8.0 / 10.0;
  const double mx = 1.0 + 5.0 * ux;
  const double my = 2.0 + 5.0 * uy;
  CAD_CHECK(at(c.p[0], mx - h * uy, my + h * ux) && at(c.p[1], mx + h * uy, my - h * ux));
  // An input that is not finite, or a radius that is not > 0: nothing.
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  CAD_CHECK(g::segment_circle({nan, 0.0}, {1.0, 0.0}, {0.0, 0.0}, 5.0, kTol).count == 0u);
  CAD_CHECK(g::segment_circle({-9.0, 0.0}, {9.0, 0.0}, {0.0, inf}, 5.0, kTol).count == 0u);
  CAD_CHECK(g::segment_circle({-9.0, 0.0}, {9.0, 0.0}, {0.0, 0.0}, inf, kTol).count == 0u);
  CAD_CHECK(g::segment_circle({-9.0, 0.0}, {9.0, 0.0}, {0.0, 0.0}, 0.0, kTol).count == 0u);
  CAD_CHECK(g::segment_circle({-9.0, 0.0}, {9.0, 0.0}, {0.0, 0.0}, -5.0, kTol).count == 0u);
  CAD_CHECK(g::segment_circle({-9.0, 0.0}, {9.0, 0.0}, {0.0, 0.0}, 5.0, nan).count == 0u);
  const g::Meet2 cn = g::circle_circle({0.0, 0.0}, nan, {1.0, 0.0}, 5.0, kTol);
  CAD_CHECK(cn.count == 0u && !cn.same_circle);
  CAD_CHECK(g::circle_circle({0.0, nan}, 5.0, {8.0, 0.0}, 5.0, kTol).count == 0u);
  CAD_CHECK(g::circle_circle({0.0, 0.0}, 5.0, {8.0, 0.0}, inf, kTol).count == 0u);
  CAD_CHECK(g::circle_circle({0.0, 0.0}, 5.0, {5.0, 0.0}, 0.0, kTol).count == 0u);
  CAD_CHECK(g::circle_circle({0.0, 0.0}, 5.0, {5.0, 0.0}, -1.0, kTol).count == 0u);
  CAD_CHECK(g::circle_circle({5.0, 0.0}, 0.0, {0.0, 0.0}, 5.0, kTol).count == 0u);
  CAD_CHECK(g::circle_circle({0.0, 0.0}, 0.0, {0.0, 0.0}, 0.0, kTol).count == 0u &&
            !g::circle_circle({0.0, 0.0}, 0.0, {0.0, 0.0}, 0.0, kTol).same_circle);
  CAD_CHECK(g::circle_circle({0.0, 0.0}, 5.0, {8.0, 0.0}, 5.0, -1.0).count == 0u);
}
