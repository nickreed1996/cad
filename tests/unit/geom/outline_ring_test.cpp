// outline_ring_test.cpp — acceptance tests for T-393: the ring of a closed outline of lines and arcs
// (cad/geom/outline_ring.hpp: OutlineEdge, OutlineRing, outline_ring; RingError bad_tolerance and
// bad_arc in ring2.hpp; D-056).
//
// - lines keep their start; an arc gets its radius from its start, t0 from atan2 folded into
//   [0, 2 pi), and a signed sweep: (0, 2 pi] anticlockwise, [-2 pi, 0) clockwise;
// - an anticlockwise outline is kept as given; a clockwise one is reversed as polygon_ring reverses a
//   polygon — edge 0 still starts at the first point, each arc's turn flipped — and says so;
// - what is refused, in order: a bad tolerance, too few edges, a coordinate that is not finite, an
//   edge of no length, two lines in a row that do not turn, an arc whose ends are not at one radius,
//   a zero area.
#include "cad/geom/outline_ring.hpp"
#include "cad_test.hpp"

#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numbers>
#include <vector>

#include "cad/geom/ring2.hpp"
#include "cad/math/point2.hpp"

namespace g = cad::geom;
using cad::math::Point2;
using E = g::RingError;

namespace {

constexpr double kTol = 1e-9;
constexpr double kPi = std::numbers::pi;

bool same(double a, double b) { return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b); }
bool at(Point2 p, double x, double y) { return same(p.x, x) && same(p.y, y); }
bool near(double a, double b) { return std::fabs(a - b) <= 1e-12; }

g::OutlineEdge line(double x, double y) { return g::OutlineEdge{{x, y}, false, {0.0, 0.0}, true}; }
g::OutlineEdge arc(double x, double y, double cx, double cy, bool ccw) { return g::OutlineEdge{{x, y}, true, {cx, cy}, ccw}; }

g::OutlineRing make(const std::vector<g::OutlineEdge>& e, double tol = kTol) { return g::outline_ring(e, tol); }

bool is_line(const g::RingEdge& e, double x, double y) { return !e.arc && at(e.start, x, y); }
bool is_arc(const g::RingEdge& e, double x, double y, double cx, double cy, double r, double t0, double t1) {
  return e.arc && at(e.start, x, y) && at(e.center, cx, cy) && near(e.radius, r) && near(e.t0, t0) && near(e.t1, t1);
}

bool fails(const g::OutlineRing& r, E e) { return r.error == e && r.ring.edges.empty() && !r.reversed; }

}  // namespace

CAD_TEST(a_slot) {
  // A slot 40 x 20 anticlockwise: bottom line, right half circle up, top line, left half circle down.
  const g::OutlineRing r = make({line(10, 10), arc(50, 10, 50, 20, true), line(50, 30), arc(10, 30, 10, 20, true)});
  CAD_REQUIRE(r.error == E::none && !r.reversed && r.ring.edges.size() == 4u);
  CAD_CHECK(is_line(r.ring.edges[0], 10, 10));
  CAD_CHECK(is_arc(r.ring.edges[1], 50, 10, 50, 20, 10.0, 1.5 * kPi, 2.5 * kPi));
  CAD_CHECK(is_line(r.ring.edges[2], 50, 30));
  CAD_CHECK(is_arc(r.ring.edges[3], 10, 30, 10, 20, 10.0, 0.5 * kPi, 1.5 * kPi));
  // The exact radius and angles: from the start, by atan2.
  CAD_CHECK(same(r.ring.edges[1].radius, 10.0) && same(r.ring.edges[1].t0, std::atan2(-10.0, 0.0) + 2.0 * kPi));
  CAD_CHECK(same(r.ring.edges[3].t0, std::atan2(10.0, 0.0)));
  CAD_CHECK(near(g::ring_area(r.ring), 800.0 + kPi * 100.0));
}

CAD_TEST(the_same_slot_clockwise) {
  // Written clockwise from (10, 10): up the left half circle (clockwise about (10, 20)), the top line
  // from (10, 30) to (50, 30), down the right half circle (clockwise about (50, 20)), the bottom line.
  const g::OutlineRing r = make({arc(10, 10, 10, 20, false), line(10, 30), arc(50, 30, 50, 20, false), line(50, 10)});
  CAD_REQUIRE(r.error == E::none && r.reversed && r.ring.edges.size() == 4u);
  // Reversed: edge 0 starts at the first point and is the old last edge (the bottom line) backwards...
  CAD_CHECK(is_line(r.ring.edges[0], 10, 10));
  // ... edge i starts where old edge n - 1 - i ended: (50, 10), the right arc now anticlockwise ...
  CAD_CHECK(is_arc(r.ring.edges[1], 50, 10, 50, 20, 10.0, 1.5 * kPi, 2.5 * kPi));
  CAD_CHECK(is_line(r.ring.edges[2], 50, 30));
  CAD_CHECK(is_arc(r.ring.edges[3], 10, 30, 10, 20, 10.0, 0.5 * kPi, 1.5 * kPi));
  CAD_CHECK(near(g::ring_area(r.ring), 800.0 + kPi * 100.0));
}

CAD_TEST(clockwise_arcs_kept) {
  // A square 0..20 with its top side bowed DOWN into the square by a clockwise arc (as walked
  // anticlockwise round the square): from (20, 20) to (0, 20) clockwise about (10, 30).
  const double r = std::sqrt(200.0);
  const g::OutlineRing o = make({line(0, 0), line(20, 0), arc(20, 20, 10, 30, false), line(0, 20)});
  CAD_REQUIRE(o.error == E::none && !o.reversed && o.ring.edges.size() == 4u);
  const double t0 = std::atan2(-10.0, 10.0) + 2.0 * kPi;  // 7 pi / 4
  CAD_CHECK(is_arc(o.ring.edges[2], 20, 20, 10, 30, r, t0, 1.25 * kPi));
  CAD_CHECK(o.ring.edges[2].t1 < o.ring.edges[2].t0);
  // Area: the square less the circular segment below the chord y = 20.
  CAD_CHECK(near(g::ring_area(o.ring), 400.0 - 0.5 * 200.0 * (0.5 * kPi - 1.0)));
  // The same outline clockwise: reversed, and that arc is clockwise again after the flip.
  const g::OutlineRing c = make({line(0, 0), arc(0, 20, 10, 30, true), line(20, 20), line(20, 0)});
  CAD_REQUIRE(c.error == E::none && c.reversed && c.ring.edges.size() == 4u);
  CAD_CHECK(is_line(c.ring.edges[0], 0, 0) && is_line(c.ring.edges[1], 20, 0));
  CAD_CHECK(is_arc(c.ring.edges[2], 20, 20, 10, 30, r, t0, 1.25 * kPi));
  CAD_CHECK(is_line(c.ring.edges[3], 0, 20));
}

CAD_TEST(two_edges) {
  // A D shape: the line (0, 0) -> (20, 0), then the upper half circle back about (10, 0).
  const g::OutlineRing d = make({line(0, 0), arc(20, 0, 10, 0, true)});
  CAD_REQUIRE(d.error == E::none && !d.reversed && d.ring.edges.size() == 2u);
  CAD_CHECK(is_line(d.ring.edges[0], 0, 0) && is_arc(d.ring.edges[1], 20, 0, 10, 0, 10.0, 0.0, kPi));
  CAD_CHECK(near(g::ring_area(d.ring), 50.0 * kPi));
  // A lens of two arcs.
  const g::OutlineRing l = make({arc(0, 0, 10, 10, true), arc(20, 0, 10, -10, true)});
  CAD_REQUIRE(l.error == E::none && !l.reversed && l.ring.edges.size() == 2u);
  CAD_CHECK(is_arc(l.ring.edges[0], 0, 0, 10, 10, std::sqrt(200.0), 1.25 * kPi, 1.75 * kPi));
  CAD_CHECK(is_arc(l.ring.edges[1], 20, 0, 10, -10, std::sqrt(200.0), 0.25 * kPi, 0.75 * kPi));
  // The other half of the D: the arc below, walked the other way round: clockwise, so reversed.
  const g::OutlineRing b = make({line(0, 0), arc(20, 0, 10, 0, false)});
  CAD_REQUIRE(b.error == E::none && b.reversed && b.ring.edges.size() == 2u);
  // Reversed: edge 0 from (0, 0) is the old arc backwards, now anticlockwise from pi to 2 pi.
  CAD_CHECK(is_arc(b.ring.edges[0], 0, 0, 10, 0, 10.0, kPi, 2.0 * kPi) && is_line(b.ring.edges[1], 20, 0));
  // More than half a turn: up a chord at x = 5 + h, then 3/4 of the circle about (5, 0) round the left.
  const double h = std::sqrt(50.0);
  const g::OutlineRing m = make({line(5.0 + h, -h), arc(5.0 + h, h, 5.0, 0.0, true)});
  CAD_REQUIRE(m.error == E::none && !m.reversed);
  CAD_CHECK(near(m.ring.edges[1].t0, 0.25 * kPi) && near(m.ring.edges[1].t1, 1.75 * kPi));
  // The quarter on the right instead: down the chord, then the short arc: also anticlockwise.
  const g::OutlineRing q = make({line(5.0 + h, h), arc(5.0 + h, -h, 5.0, 0.0, true)});
  CAD_REQUIRE(q.error == E::none && !q.reversed);
  CAD_CHECK(near(q.ring.edges[1].t0, 1.75 * kPi) && near(q.ring.edges[1].t1, 2.25 * kPi));
}

CAD_TEST(refusals) {
  const std::vector<g::OutlineEdge> slot = {line(10, 10), arc(50, 10, 50, 20, true), line(50, 30), arc(10, 30, 10, 20, true)};
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  // The tolerance first.
  CAD_CHECK(fails(make(slot, 0.0), E::bad_tolerance) && fails(make(slot, -1.0), E::bad_tolerance) &&
            fails(make(slot, nan), E::bad_tolerance) && fails(make(slot, inf), E::bad_tolerance));
  CAD_CHECK(fails(make({}, 0.0), E::bad_tolerance));
  // Too few: none, one, two lines.
  CAD_CHECK(fails(make({}), E::too_few) && fails(make({line(0, 0)}), E::too_few));
  CAD_CHECK(fails(make({arc(0, 0, 5, 0, true)}), E::too_few));
  CAD_CHECK(fails(make({line(0, 0), line(10, 0)}), E::too_few));
  CAD_CHECK(fails(make({line(nan, 0), line(10, 0)}), E::too_few));
  // A coordinate that is not finite: a start, or an arc's center; a line's center is not read.
  CAD_CHECK(fails(make({line(0, 0), line(10, nan), line(0, 10)}), E::bad_point));
  CAD_CHECK(fails(make({line(0, 0), arc(20, 0, inf, 0, true)}), E::bad_point));
  CAD_CHECK(make({line(0, 0), g::OutlineEdge{{10, 0}, false, {nan, nan}, true}, line(0, 10)}).error == E::none);
  // An edge of no length (within tol), a line or an arc.
  CAD_CHECK(fails(make({line(0, 0), line(10, 0), line(10, 0), line(0, 10)}), E::degenerate));
  CAD_CHECK(fails(make({line(0, 0), line(10, 0), line(10, 0.5e-9), line(0, 10)}), E::degenerate));
  CAD_CHECK(fails(make({line(0, 0), arc(20, 0, 10, 0, true), line(0, 0)}), E::degenerate));
  // Two lines in a row that do not turn: straight on, or back.
  CAD_CHECK(fails(make({line(0, 0), line(10, 0), line(20, 0), line(0, 10)}), E::degenerate));
  CAD_CHECK(fails(make({line(0, 0), line(10, 0), line(5, 0), line(0, 10)}), E::degenerate));
  // ... but a line straight into an arc is fine (that is a tangent).
  CAD_CHECK(make({line(0, 0), arc(20, 0, 20, 10, true), line(20, 20)}).error == E::none);
  // An arc whose ends are not at one radius, beyond tol; within tol is fine; a radius not > tol.
  CAD_CHECK(fails(make({line(-1, 0), arc(20, 0, 10, 0, true)}), E::bad_arc));
  {  // Within tol is fine, and the radius is the start's, bit for bit (the end is 0.5e-9 nearer).
    const g::OutlineRing w = make({line(0.5e-9, 0), arc(20, 0, 10, 0, true)});
    CAD_CHECK(w.error == E::none && w.ring.edges.size() == 2u && same(w.ring.edges[1].radius, 10.0));
  }
  // A radius not > tol, with the ends at one radius within tol and apart by more than tol.
  CAD_CHECK(fails(make({line(0, 0), arc(20, 0, 20, 0.5e-9, true), line(20, 1.6e-9)}), E::bad_arc));
  CAD_CHECK(fails(make({line(2e-9, 0), arc(20, 0, 10, 0, true)}), E::bad_arc));
  CAD_CHECK(fails(make({line(0, 0), arc(20, 0, 20, 0.5e-9, true), line(20, 20)}), E::bad_arc));
  // An area that is not finite (it overflows).
  CAD_CHECK(fails(make({line(0, 0), line(1e200, 0), line(0, 1e200)}), E::degenerate));
  // The checks in order: a zero edge before a straight corner before a bad arc.
  CAD_CHECK(fails(make({line(0, 0), line(10, 0), line(20, 0), line(20, 0), arc(30, 5, 0, 0, true)}), E::degenerate));
  CAD_CHECK(fails(make({line(-1, 0), arc(20, 0, 10, 0, true), line(-1, 0)}), E::degenerate));
  CAD_CHECK(fails(make({line(0, 0), line(10, 0), line(20, 0), arc(30, 30, 0, 0, true)}), E::degenerate));
  // The values are appended to RingError.
  CAD_CHECK(static_cast<int>(E::crossing) == 8 && static_cast<int>(E::bad_tolerance) == 9 &&
            static_cast<int>(E::bad_arc) == 10);
}
