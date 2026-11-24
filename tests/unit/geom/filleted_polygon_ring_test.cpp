// filleted_polygon_ring_test.cpp — acceptance tests for T-278: filleted_polygon_ring in
// cad/geom/filleted_polygon_ring.hpp, a polygon with EVERY corner rounded with one radius (D-020: the
// outline of an extrude or a contour, whose reflex corners are the ones a cutter cannot leave sharp).
//
// - a convex polygon: the same ring rounded_polygon_ring gives;
// - an L: five anticlockwise arcs and one CLOCKWISE arc at the reflex corner (t1 < t0), with its
//   exact points, center and angles; 2n edges, arc then side for every corner;
// - every arc, either way, is tangent to both of its sides and turns by pi minus the corner's angle;
// - a clockwise list gives the same ring; the area is the polygon's with the corners' slivers taken
//   off (convex) or added (reflex);
// - errors: polygon_ring's own first and unchanged, then bad_radius, then too_round — also when a
//   reflex corner's rounding uses up a side; a failed ring has no edges.
#include "cad/geom/filleted_polygon_ring.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <limits>
#include <numbers>
#include <span>
#include <vector>

#include "cad/geom/polygon_ring.hpp"
#include "cad/geom/ring2.hpp"
#include "cad/geom/rounded_polygon_ring.hpp"
#include "cad/math/point2.hpp"

namespace g = cad::geom;
using cad::math::Point2;
using Pts = std::vector<Point2>;

namespace {

constexpr double kPi = std::numbers::pi;
constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kNan = std::numeric_limits<double>::quiet_NaN();

g::RingResult ring_of(const Pts& p, double r) {
  return g::filleted_polygon_ring(std::span<const Point2>(p.data(), p.size()), r);
}

bool near(double a, double b, double eps = 1e-12) { return std::fabs(a - b) < eps; }
bool at(Point2 p, double x, double y) { return near(p.x, x) && near(p.y, y); }
double dist(Point2 a, Point2 b) { return std::sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y)); }

bool arc_is(const g::RingEdge& e, double sx, double sy, double cx, double cy, double r, double t0, double t1) {
  return e.arc && at(e.start, sx, sy) && at(e.center, cx, cy) && near(e.radius, r) && near(e.t0, t0) && near(e.t1, t1);
}
bool line_is(const g::RingEdge& e, double sx, double sy) { return !e.arc && at(e.start, sx, sy); }

bool same_ring(const g::Ring& a, const g::Ring& b) {
  if (a.edges.size() != b.edges.size()) return false;
  for (std::size_t k = 0; k < a.edges.size(); ++k) {
    const g::RingEdge& x = a.edges[k];
    const g::RingEdge& y = b.edges[k];
    if (x.arc != y.arc || !at(x.start, y.start.x, y.start.y)) return false;
    if (x.arc && (!at(x.center, y.center.x, y.center.y) || !near(x.radius, y.radius) || !near(x.t0, y.t0) || !near(x.t1, y.t1)))
      return false;
  }
  return true;
}

// The point of arc e at angle t.
Point2 on(const g::RingEdge& e, double t) { return {e.center.x + e.radius * std::cos(t), e.center.y + e.radius * std::sin(t)}; }

// Every arc starts at its start point, ends at the next edge's start, and is tangent to the lines
// before and after it: the radius to each end is perpendicular to that line.
bool closed_and_tangent(const g::Ring& ring) {
  const std::size_t m = ring.edges.size();
  for (std::size_t k = 0; k < m; ++k) {
    const g::RingEdge& e = ring.edges[k];
    if (!e.arc) continue;
    const g::RingEdge& before = ring.edges[(k + m - 1) % m];
    const g::RingEdge& after = ring.edges[(k + 1) % m];
    const g::RingEdge& next_arc = ring.edges[(k + 2) % m];
    if (before.arc || after.arc) return false;
    if (dist(on(e, e.t0), e.start) > 1e-9 || dist(on(e, e.t1), after.start) > 1e-9) return false;
    // before runs before.start -> e.start; after runs after.start -> next_arc.start.
    const double d1 = (e.start.x - before.start.x) * (e.start.x - e.center.x) + (e.start.y - before.start.y) * (e.start.y - e.center.y);
    const double d2 = (next_arc.start.x - after.start.x) * (after.start.x - e.center.x) +
                      (next_arc.start.y - after.start.y) * (after.start.y - e.center.y);
    if (std::fabs(d1) > 1e-9 || std::fabs(d2) > 1e-9) return false;
    if (!(e.t0 >= 0.0 && e.t0 < 2.0 * kPi)) return false;
  }
  return true;
}

const Pts kEll = {{0, 0}, {30, 0}, {30, 10}, {10, 10}, {10, 30}, {0, 30}};

}  // namespace

CAD_TEST(a_convex_polygon_is_the_rounded_one) {
  const Pts square = {{0, 0}, {20, 0}, {20, 10}, {0, 10}};
  const Pts tri = {{0, 0}, {40, 0}, {10, 30}};
  for (const Pts& p : {square, tri}) {
    const g::RingResult a = ring_of(p, 2.0);
    const g::RingResult b = g::rounded_polygon_ring(std::span<const Point2>(p.data(), p.size()), 2.0);
    CAD_REQUIRE(a.error == g::RingError::none && b.error == g::RingError::none);
    CAD_CHECK(same_ring(a.ring, b.ring));
    CAD_CHECK(a.ring.edges.size() == 2 * p.size() && closed_and_tangent(a.ring));
  }
}

CAD_TEST(an_l_has_one_clockwise_arc) {
  const g::RingResult r = ring_of(kEll, 2.0);
  CAD_REQUIRE(r.error == g::RingError::none);
  const std::vector<g::RingEdge>& e = r.ring.edges;
  CAD_REQUIRE(e.size() == 12u);
  // Corner 0 (0,0): convex, a quarter from 180 to 270 degrees about (2, 2).
  CAD_CHECK(arc_is(e[0], 0, 2, 2, 2, 2, kPi, 1.5 * kPi) && line_is(e[1], 2, 0));
  CAD_CHECK(arc_is(e[2], 28, 0, 28, 2, 2, 1.5 * kPi, 2.0 * kPi) && line_is(e[3], 30, 2));
  CAD_CHECK(arc_is(e[4], 30, 8, 28, 8, 2, 0.0, 0.5 * kPi) && line_is(e[5], 28, 10));
  // Corner 3 (10,10): reflex. The arc runs CLOCKWISE from (12, 10) to (10, 12) about (12, 12),
  // which lies in the notch, outside the material: from 270 degrees down to 180.
  CAD_CHECK(arc_is(e[6], 12, 10, 12, 12, 2, 1.5 * kPi, kPi) && line_is(e[7], 10, 12));
  CAD_CHECK(e[6].t1 < e[6].t0);
  CAD_CHECK(arc_is(e[8], 10, 28, 8, 28, 2, 0.0, 0.5 * kPi) && line_is(e[9], 8, 30));
  CAD_CHECK(arc_is(e[10], 2, 30, 2, 28, 2, 0.5 * kPi, kPi) && line_is(e[11], 0, 28));
  // Exactly one arc runs clockwise.
  std::size_t cw = 0;
  for (const g::RingEdge& x : e) cw += (x.arc && x.t1 < x.t0) ? 1u : 0u;
  CAD_CHECK(cw == 1u);
  CAD_CHECK(closed_and_tangent(r.ring));
  // The area: 500 for the L, less five convex slivers, plus the reflex one.
  const double sliver = 4.0 - kPi;   // r^2 - pi r^2 / 4
  CAD_CHECK(near(g::ring_area(r.ring), 500.0 - 5.0 * sliver + sliver, 1e-9));
  // The same list clockwise gives the same ring.
  const Pts back(kEll.rbegin(), kEll.rend());
  const g::RingResult rb = ring_of(back, 2.0);
  CAD_REQUIRE(rb.error == g::RingError::none);
  CAD_CHECK(near(g::ring_area(rb.ring), g::ring_area(r.ring), 1e-9) && rb.ring.edges.size() == 12u);
  std::size_t cwb = 0;
  for (const g::RingEdge& x : rb.ring.edges) cwb += (x.arc && x.t1 < x.t0) ? 1u : 0u;
  CAD_CHECK(cwb == 1u && closed_and_tangent(rb.ring));
}

CAD_TEST(oblique_corners) {
  // An arrow head: one reflex corner, at (20, 10), between two slanted sides.
  const Pts arrow = {{0, 0}, {20, 10}, {40, 0}, {20, 40}};
  const g::RingResult r = ring_of(arrow, 1.0);
  CAD_REQUIRE(r.error == g::RingError::none);
  CAD_REQUIRE(r.ring.edges.size() == 8u);
  CAD_CHECK(closed_and_tangent(r.ring));
  // Corner 1 (20, 10) is the reflex one: its arc is edge 2, clockwise, and its center lies in the
  // notch below the corner, outside the material: x = 20, y < 10.
  const g::RingEdge& a = r.ring.edges[2];
  CAD_CHECK(a.arc && a.t1 < a.t0 && near(a.center.x, 20.0, 1e-9) && a.center.y < 10.0);
  // Its sweep is the angle the outline turns by there: each side makes atan(1/2) with the X axis,
  // so the turn is 2 atan(1/2).
  CAD_CHECK(near(a.t0 - a.t1, 2.0 * std::atan(0.5), 1e-9));
  // The three convex arcs sweep anticlockwise, and all four sweeps (signed) add up to one full turn.
  double total = 0.0;
  for (const g::RingEdge& x : r.ring.edges)
    if (x.arc) total += x.t1 - x.t0;
  CAD_CHECK(near(total, 2.0 * kPi, 1e-9));
  for (std::size_t k : {std::size_t{0}, std::size_t{4}, std::size_t{6}}) CAD_CHECK(r.ring.edges[k].arc && r.ring.edges[k].t1 > r.ring.edges[k].t0);
  // A clockwise arc may end below 0: t0 is folded into [0, 2 pi), t1 is t0 minus the sweep.
  const Pts notch = {{0, 0}, {40, 0}, {40, 30}, {30, 30}, {30, 10}, {20, 10}, {20, 30}, {0, 30}};
  const g::RingResult q = ring_of(notch, 2.0);
  CAD_REQUIRE(q.error == g::RingError::none && q.ring.edges.size() == 16u);
  // Corner 4 (30, 10): reflex, from (30, 12) to (28, 10) about (28, 12): from 0 down to -pi/2.
  CAD_CHECK(arc_is(q.ring.edges[8], 30, 12, 28, 12, 2, 0.0, -0.5 * kPi));
  // Corner 5 (20, 10): reflex, from (22, 10) to (20, 12) about (22, 12): from 3 pi / 2 down to pi.
  CAD_CHECK(arc_is(q.ring.edges[10], 22, 10, 22, 12, 2, 1.5 * kPi, kPi));
  CAD_CHECK(closed_and_tangent(q.ring));
  CAD_CHECK(near(g::ring_area(q.ring), 1200.0 - 200.0 - 6.0 * (4.0 - kPi) + 2.0 * (4.0 - kPi), 1e-9));
}

CAD_TEST(errors) {
  using E = g::RingError;
  const auto fails = [](const Pts& p, double r, E e) {
    const g::RingResult x = ring_of(p, r);
    return x.error == e && x.ring.edges.empty();
  };
  // polygon_ring's errors come first, whatever the radius.
  CAD_CHECK(fails({{0, 0}, {10, 0}}, 1.0, E::too_few) && fails({{0, 0}, {10, 0}}, -1.0, E::too_few));
  CAD_CHECK(fails({{0, 0}, {kNan, 0}, {5, 5}}, 1.0, E::bad_point));
  CAD_CHECK(fails({{0, 0}, {10, 0}, {20, 0}, {5, 5}}, 1.0, E::degenerate));
  CAD_CHECK(fails({{0, 0}, {10, 10}, {10, 0}, {0, 10}}, 1.0, E::crossing));
  // The radius.
  CAD_CHECK(fails(kEll, 0.0, E::bad_radius) && fails(kEll, -2.0, E::bad_radius) && fails(kEll, kNan, E::bad_radius) &&
            fails(kEll, kInf, E::bad_radius));
  // too_round: the L's short ends are 10 long with a convex corner at each end: r = 5 uses them up.
  CAD_CHECK(ring_of(kEll, 4.9).error == E::none);
  CAD_CHECK(fails(kEll, 5.0, E::too_round) && fails(kEll, 50.0, E::too_round));
  // A reflex corner's rounding counts too: this notch's floor, between its two reflex corners, is
  // 10 long, and every other side is at least 30 long, so at r = 5 the floor alone runs out.
  const Pts wide = {{0, 0}, {70, 0}, {70, 40}, {40, 40}, {40, 10}, {30, 10}, {30, 40}, {0, 40}};
  CAD_CHECK(ring_of(wide, 4.9).error == E::none);
  CAD_CHECK(fails(wide, 5.0, E::too_round));
  // rounded_polygon_ring, which leaves the floor's corners sharp, takes that radius.
  CAD_CHECK(g::rounded_polygon_ring(std::span<const Point2>(wide.data(), wide.size()), 5.0).error == E::none);
}
