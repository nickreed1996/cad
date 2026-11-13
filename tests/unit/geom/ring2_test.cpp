// ring2_test.cpp — acceptance tests for T-129: rings of lines and arcs in cad/geom/ring2.hpp.
//
// - the bracket's cable_slot profile (40 x 12 at (50, 30), corner radius 3): the eight edges exactly,
//   area 480 - (4 - pi) * 9, box (30, 24)-(70, 36);
// - a circle (a tapped M5 hole's 4.2 mm drill): one closed arc, area pi r^2;
// - errors in order, the too_round boundary, overflow;
// - ring_area and ring_box on hand-made rings: arcs crossing the axis angles (including 2 pi).
#include "cad/geom/ring2.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <limits>
#include <numbers>

namespace g = cad::geom;
using cad::math::Point2;
using cad::math::Vec2;

namespace {

constexpr double kPi = std::numbers::pi;
constexpr double kQ = kPi / 2.0;
constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kNan = std::numeric_limits<double>::quiet_NaN();

bool near(double a, double b, double tol = 1e-12) { return std::fabs(a - b) <= tol; }
// Exact comparison without -Wfloat-equal: neither is less than the other.
bool same(double a, double b) { return !(a < b) && !(b < a); }
bool at(Point2 p, double x, double y) { return same(p.x, x) && same(p.y, y); }

bool line_is(const g::RingEdge& e, double x, double y) { return !e.arc && at(e.start, x, y); }
bool arc_is(const g::RingEdge& e, double x, double y, double cx, double cy, double r, double t0, double t1) {
  return e.arc && at(e.start, x, y) && at(e.center, cx, cy) && same(e.radius, r) && same(e.t0, t0) &&
         same(e.t1, t1);
}

g::RingEdge line(double x, double y) {
  g::RingEdge e;
  e.start = Point2{x, y};
  return e;
}
g::RingEdge arc(double x, double y, double cx, double cy, double r, double t0, double t1) {
  g::RingEdge e;
  e.arc = true;
  e.start = Point2{x, y};
  e.center = Point2{cx, cy};
  e.radius = r;
  e.t0 = t0;
  e.t1 = t1;
  return e;
}

}  // namespace

CAD_TEST(bracket_slot) {
  const g::RingResult r = g::rounded_rect_ring(Point2{50.0, 30.0}, Vec2{40.0, 12.0}, 3.0);
  CAD_REQUIRE(r.error == g::RingError::none && r.ring.edges.size() == 8u);
  const auto& e = r.ring.edges;
  CAD_CHECK(line_is(e[0], 33.0, 24.0));
  CAD_CHECK(arc_is(e[1], 67.0, 24.0, 67.0, 27.0, 3.0, 3.0 * kQ, 4.0 * kQ));
  CAD_CHECK(line_is(e[2], 70.0, 27.0));
  CAD_CHECK(arc_is(e[3], 70.0, 33.0, 67.0, 33.0, 3.0, 0.0, kQ));
  CAD_CHECK(line_is(e[4], 67.0, 36.0));
  CAD_CHECK(arc_is(e[5], 33.0, 36.0, 33.0, 33.0, 3.0, kQ, 2.0 * kQ));
  CAD_CHECK(line_is(e[6], 30.0, 33.0));
  CAD_CHECK(arc_is(e[7], 30.0, 27.0, 33.0, 27.0, 3.0, 2.0 * kQ, 3.0 * kQ));
  CAD_CHECK(same(g::kQuarterTurn, kQ));
  CAD_CHECK(near(g::ring_area(r.ring), 480.0 - (4.0 - kPi) * 9.0));
  const g::Box2 b = g::ring_box(r.ring);
  CAD_CHECK(at(b.lo, 30.0, 24.0) && at(b.hi, 70.0, 36.0));
  // Off-centre and not square: the same layout.
  const g::RingResult s = g::rounded_rect_ring(Point2{-5.0, 2.0}, Vec2{4.0, 10.0}, 0.5);
  CAD_REQUIRE(s.error == g::RingError::none && s.ring.edges.size() == 8u);
  CAD_CHECK(line_is(s.ring.edges[0], -6.5, -3.0));
  CAD_CHECK(arc_is(s.ring.edges[1], -3.5, -3.0, -3.5, -2.5, 0.5, 3.0 * kQ, 4.0 * kQ));
  CAD_CHECK(line_is(s.ring.edges[2], -3.0, -2.5));
  CAD_CHECK(arc_is(s.ring.edges[3], -3.0, 6.5, -3.5, 6.5, 0.5, 0.0, kQ));
  CAD_CHECK(line_is(s.ring.edges[4], -3.5, 7.0));
  CAD_CHECK(arc_is(s.ring.edges[5], -6.5, 7.0, -6.5, 6.5, 0.5, kQ, 2.0 * kQ));
  CAD_CHECK(line_is(s.ring.edges[6], -7.0, 6.5));
  CAD_CHECK(arc_is(s.ring.edges[7], -7.0, -2.5, -6.5, -2.5, 0.5, 2.0 * kQ, 3.0 * kQ));
  CAD_CHECK(near(g::ring_area(s.ring), 40.0 - (4.0 - kPi) * 0.25));
  const g::Box2 sb = g::ring_box(s.ring);
  CAD_CHECK(at(sb.lo, -7.0, -3.0) && at(sb.hi, -3.0, 7.0));
}

CAD_TEST(circle) {
  const g::RingResult r = g::circle_ring(Point2{10.0, 50.0}, 2.1);
  CAD_REQUIRE(r.error == g::RingError::none && r.ring.edges.size() == 1u);
  CAD_CHECK(arc_is(r.ring.edges[0], 10.0 + 2.1, 50.0, 10.0, 50.0, 2.1, 0.0, 4.0 * kQ));
  CAD_CHECK(same(r.ring.edges[0].t1, 2.0 * kPi));
  CAD_CHECK(near(g::ring_area(r.ring), kPi * 2.1 * 2.1));
  const g::Box2 b = g::ring_box(r.ring);
  CAD_CHECK(at(b.lo, 10.0 - 2.1, 50.0 - 2.1) && at(b.hi, 10.0 + 2.1, 50.0 + 2.1));
}

CAD_TEST(errors) {
  using E = g::RingError;
  // Order: center, then size, then radius, then too_round.
  CAD_CHECK(g::rounded_rect_ring(Point2{kNan, 0.0}, Vec2{-1.0, 1.0}, -1.0).error == E::bad_center);
  CAD_CHECK(g::rounded_rect_ring(Point2{0.0, kInf}, Vec2{1.0, 1.0}, 0.1).error == E::bad_center);
  CAD_CHECK(g::rounded_rect_ring(Point2{0.0, 0.0}, Vec2{0.0, 1.0}, -1.0).error == E::bad_size);
  CAD_CHECK(g::rounded_rect_ring(Point2{0.0, 0.0}, Vec2{1.0, -0.0}, 0.1).error == E::bad_size);
  CAD_CHECK(g::rounded_rect_ring(Point2{0.0, 0.0}, Vec2{kInf, 1.0}, 0.1).error == E::bad_size);
  CAD_CHECK(g::rounded_rect_ring(Point2{0.0, 0.0}, Vec2{1.0, kNan}, 0.1).error == E::bad_size);
  // Finite inputs whose corners overflow.
  CAD_CHECK(g::rounded_rect_ring(Point2{1.5e308, 0.0}, Vec2{1.0e308, 1.0}, 0.1).error == E::bad_size);
  CAD_CHECK(g::rounded_rect_ring(Point2{0.0, -1.5e308}, Vec2{1.0, 1.0e308}, kNan).error == E::bad_size);
  CAD_CHECK(g::rounded_rect_ring(Point2{0.0, 0.0}, Vec2{1.0, 1.0}, 0.0).error == E::bad_radius);
  CAD_CHECK(g::rounded_rect_ring(Point2{0.0, 0.0}, Vec2{1.0, 1.0}, -0.0).error == E::bad_radius);
  CAD_CHECK(g::rounded_rect_ring(Point2{0.0, 0.0}, Vec2{1.0, 1.0}, kNan).error == E::bad_radius);
  CAD_CHECK(g::rounded_rect_ring(Point2{0.0, 0.0}, Vec2{1.0, 1.0}, kInf).error == E::bad_radius);
  // too_round: the straight parts must keep a positive length (a full-round slot end is refused).
  CAD_CHECK(g::rounded_rect_ring(Point2{0.0, 0.0}, Vec2{6.0, 10.0}, 3.0).error == E::too_round);
  CAD_CHECK(g::rounded_rect_ring(Point2{0.0, 0.0}, Vec2{10.0, 6.0}, 3.0).error == E::too_round);
  CAD_CHECK(g::rounded_rect_ring(Point2{0.0, 0.0}, Vec2{10.0, 6.0}, 4.0).error == E::too_round);
  CAD_CHECK(g::rounded_rect_ring(Point2{0.0, 0.0}, Vec2{6.001, 6.001}, 3.0).error == E::none);
  // Rounding: 2r < w as real numbers, but x0 + r and x1 - r are the same double.
  CAD_CHECK(g::rounded_rect_ring(Point2{1.0e16, 0.0}, Vec2{4.0, 10.0}, 1.5).error == E::too_round);
  CAD_CHECK(g::rounded_rect_ring(Point2{0.0, 0.0}, Vec2{4.0, 10.0}, 1.5).error == E::none);
  // A failed result has no edges.
  CAD_CHECK(g::rounded_rect_ring(Point2{0.0, 0.0}, Vec2{6.0, 10.0}, 3.0).ring.edges.empty());
  // circle_ring.
  CAD_CHECK(g::circle_ring(Point2{kNan, 0.0}, -1.0).error == E::bad_center);
  CAD_CHECK(g::circle_ring(Point2{0.0, -kInf}, 1.0).error == E::bad_center);
  CAD_CHECK(g::circle_ring(Point2{0.0, 0.0}, 0.0).error == E::bad_radius);
  CAD_CHECK(g::circle_ring(Point2{0.0, 0.0}, -2.0).error == E::bad_radius);
  CAD_CHECK(g::circle_ring(Point2{0.0, 0.0}, kInf).error == E::bad_radius);
  CAD_CHECK(g::circle_ring(Point2{1.7e308, 0.0}, 1.0e308).error == E::bad_radius);
  CAD_CHECK(g::circle_ring(Point2{1.7e308, 0.0}, 1.0e308).ring.edges.empty());
  CAD_CHECK(g::circle_ring(Point2{-1.7e308, 0.0}, 1.0e308).error == E::none);
}

CAD_TEST(hand_made) {
  // An arc from 0.25 to 2.0 rad, closed by a line: the box takes in the top of the circle (pi / 2).
  const double c0 = std::cos(0.25), s0 = std::sin(0.25), c1 = std::cos(2.0), s1 = std::sin(2.0);
  g::Ring a;
  a.edges = {arc(c0, s0, 0.0, 0.0, 1.0, 0.25, 2.0), line(c1, s1)};
  const g::Box2 ab = g::ring_box(a);
  CAD_CHECK(at(ab.lo, c1, s0) && at(ab.hi, c0, 1.0));
  // Area: the shoelace part of two points is 0; the segment is (th - sin th) / 2.
  CAD_CHECK(near(g::ring_area(a), 0.5 * (1.75 - std::sin(1.75))));
  // An arc from 5 to 7 rad crosses 2 pi: the box takes in (r, 0) from the centre, found with k = 4.
  const double c5 = std::cos(5.0), s5 = std::sin(5.0), c7 = std::cos(7.0), s7 = std::sin(7.0);
  g::Ring w;
  w.edges = {arc(3.0 + 2.0 * c5, 4.0 + 2.0 * s5, 3.0, 4.0, 2.0, 5.0, 7.0), line(3.0 + 2.0 * c7, 4.0 + 2.0 * s7)};
  const g::Box2 wb = g::ring_box(w);
  CAD_CHECK(at(wb.lo, 3.0 + 2.0 * c5, 4.0 + 2.0 * s5) && at(wb.hi, 5.0, 4.0 + 2.0 * s7));
  CAD_CHECK(near(g::ring_area(w), 0.5 * 4.0 * (2.0 - std::sin(2.0))));
  // An arc of more than a half turn (4 rad from 1.0): three axis points, and the area is still right.
  g::Ring big;
  big.edges = {arc(std::cos(1.0), std::sin(1.0), 0.0, 0.0, 1.0, 1.0, 5.0), line(std::cos(5.0), std::sin(5.0))};
  const g::Box2 bb = g::ring_box(big);
  CAD_CHECK(at(bb.lo, -1.0, -1.0) && at(bb.hi, std::cos(1.0), 1.0));
  CAD_CHECK(near(g::ring_area(big), 0.5 * (4.0 - std::sin(4.0))));
  // A polygon of lines only, far from the origin: the shoelace sum is taken about the first point.
  g::Ring p;
  p.edges = {line(1.0e9, 1.0e9), line(1.0e9 + 3.0, 1.0e9), line(1.0e9 + 3.0, 1.0e9 + 2.0),
             line(1.0e9 + 1.0, 1.0e9 + 2.0)};
  CAD_CHECK(same(g::ring_area(p), 5.0));
  const g::Box2 pb = g::ring_box(p);
  CAD_CHECK(at(pb.lo, 1.0e9, 1.0e9) && at(pb.hi, 1.0e9 + 3.0, 1.0e9 + 2.0));
  // Clockwise lines give a negative area.
  g::Ring cw;
  cw.edges = {line(0.0, 0.0), line(0.0, 2.0), line(2.0, 2.0), line(2.0, 0.0)};
  CAD_CHECK(same(g::ring_area(cw), -4.0));
  // An arc whose end angles are axis angles: both count (t0 <= a <= t1). The stored points here lie
  // inside the circle, so only the axis points (centre + (r, 0), centre + (0, r)) reach x = 1 and y = 1.
  g::Ring q;
  q.edges = {arc(0.5, 0.0, 0.0, 0.0, 1.0, 0.0, kQ), line(0.0, 0.5), line(0.0, 0.0)};
  const g::Box2 qb = g::ring_box(q);
  CAD_CHECK(at(qb.lo, 0.0, 0.0) && at(qb.hi, 1.0, 1.0));
  // Empty ring.
  CAD_CHECK(same(g::ring_area(g::Ring{}), 0.0));
  const g::Box2 eb = g::ring_box(g::Ring{});
  CAD_CHECK(at(eb.lo, 0.0, 0.0) && at(eb.hi, 0.0, 0.0));
}
