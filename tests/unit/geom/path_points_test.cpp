// path_points_test.cpp — acceptance tests for T-403: path_points places count instances at equal
// lengths along an open chain or a closed loop of lines and arcs (cad/geom/path_points.hpp; D-057).
//
// - lines: one line, an L (a place on the corner), a closed square (corners, then midpoints);
// - arcs: a half circle both ways, an arc across the atan2 cut, an arc of three quarters, a D shape
//   closed (a place in the middle of the arc), a line then an arc open;
// - the ends are the stored points bit for bit; `end` is not read when closed;
// - errors in order: bad_tolerance, empty, bad_count, bad_point, then per edge degenerate and bad_arc.
#include "cad/geom/path_points.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#include "cad/geom/outline_ring.hpp"
#include "cad/math/point2.hpp"

namespace g = cad::geom;
using cad::math::Point2;
using E = g::PathError;

namespace {

constexpr double kTol = 1e-9;
constexpr double kPi = 3.14159265358979323846;
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

g::OutlineEdge line(double x, double y) { return g::OutlineEdge{{x, y}, false, {0.0, 0.0}, true}; }
g::OutlineEdge arc(double x, double y, double cx, double cy, bool ccw) { return g::OutlineEdge{{x, y}, true, {cx, cy}, ccw}; }

g::PathPoints run(const std::vector<g::OutlineEdge>& e, Point2 end, bool closed, std::uint32_t count, double tol = kTol) {
  return g::path_points(e, end, closed, count, tol);
}

bool near(Point2 p, double x, double y) { return std::fabs(p.x - x) < 1e-9 && std::fabs(p.y - y) < 1e-9; }

bool places(const g::PathPoints& r, const std::vector<Point2>& want) {
  if (r.error != E::none || r.points.size() != want.size()) return false;
  for (std::size_t i = 0; i < want.size(); ++i)
    if (!near(r.points[i], want[i].x, want[i].y)) return false;
  return true;
}

bool refused(const g::PathPoints& r, E e) { return r.error == e && r.points.empty() && r.length == 0.0; }

}  // namespace

CAD_TEST(lines) {
  // One line, open, three places: the ends and the middle.
  const g::PathPoints one = run({line(0, 0)}, Point2{10, 0}, false, 3);
  CAD_CHECK(places(one, {{0, 0}, {5, 0}, {10, 0}}));
  CAD_CHECK(std::fabs(one.length - 10.0) < 1e-12);
  // An L of two lines, five places 5 apart: one on the corner.
  const g::PathPoints ell = run({line(0, 0), line(10, 0)}, Point2{10, 10}, false, 5);
  CAD_CHECK(places(ell, {{0, 0}, {5, 0}, {10, 0}, {10, 5}, {10, 10}}));
  CAD_CHECK(std::fabs(ell.length - 20.0) < 1e-12);
  // Unequal edges: 30 then 10, four places 40 / 3 apart.
  CAD_CHECK(places(run({line(0, 0), line(30, 0)}, Point2{30, 10}, false, 4),
                   {{0, 0}, {40.0 / 3.0, 0}, {80.0 / 3.0, 0}, {30, 10}}));
  // A closed square 10 x 10: four places on the corners, eight with the midpoints. The last edge runs
  // back to the first point, and the last place is not the first point again.
  const std::vector<g::OutlineEdge> sq = {line(0, 0), line(10, 0), line(10, 10), line(0, 10)};
  const g::PathPoints four = run(sq, Point2{kNaN, kNaN}, true, 4);
  CAD_CHECK(places(four, {{0, 0}, {10, 0}, {10, 10}, {0, 10}}));
  CAD_CHECK(std::fabs(four.length - 40.0) < 1e-12);
  CAD_CHECK(places(run(sq, Point2{0, 0}, true, 8), {{0, 0}, {5, 0}, {10, 0}, {10, 5}, {10, 10}, {5, 10}, {0, 10}, {0, 5}}));
  // Two places on a closed loop: the start and halfway round.
  CAD_CHECK(places(run(sq, Point2{0, 0}, true, 2), {{0, 0}, {10, 10}}));
}

CAD_TEST(arcs) {
  // A half circle of radius 10 from (10, 0) to (-10, 0): anticlockwise over the top, clockwise under.
  const g::PathPoints top = run({arc(10, 0, 0, 0, true)}, Point2{-10, 0}, false, 3);
  CAD_CHECK(places(top, {{10, 0}, {0, 10}, {-10, 0}}));
  CAD_CHECK(std::fabs(top.length - 10.0 * kPi) < 1e-12);
  CAD_CHECK(places(run({arc(10, 0, 0, 0, false)}, Point2{-10, 0}, false, 3), {{10, 0}, {0, -10}, {-10, 0}}));
  // Across atan2's cut: from (0, 10) to (0, -10) anticlockwise passes (-10, 0); clockwise (10, 0).
  CAD_CHECK(places(run({arc(0, 10, 0, 0, true)}, Point2{0, -10}, false, 3), {{0, 10}, {-10, 0}, {0, -10}}));
  CAD_CHECK(places(run({arc(0, 10, 0, 0, false)}, Point2{0, -10}, false, 3), {{0, 10}, {10, 0}, {0, -10}}));
  // Three quarters of a circle about (5, 5): from (15, 5) anticlockwise to (5, -5), length 15 pi.
  const g::PathPoints big = run({arc(15, 5, 5, 5, true)}, Point2{5, -5}, false, 4);
  CAD_CHECK(places(big, {{15, 5}, {5, 15}, {-5, 5}, {5, -5}}));
  CAD_CHECK(std::fabs(big.length - 15.0 * kPi) < 1e-12);
  // A closed D: the line from (-10, 0) to (10, 0), then the arc back over the top. L = 20 + 10 pi;
  // halfway round is on the arc at length L / 2 - 20 from (10, 0), an angle of (L / 2 - 20) / 10.
  const std::vector<g::OutlineEdge> d = {line(-10, 0), arc(10, 0, 0, 0, true)};
  const double L = 20.0 + 10.0 * kPi;
  const double ang = (L / 2.0 - 20.0) / 10.0;
  const g::PathPoints dd = run(d, Point2{0, 0}, true, 2);
  CAD_CHECK(places(dd, {{-10, 0}, {10.0 * std::cos(ang), 10.0 * std::sin(ang)}}));
  CAD_CHECK(std::fabs(dd.length - L) < 1e-12);
  // Open: a line 10 long, then a quarter circle of radius 10 (length 5 pi), three places.
  const double L2 = 10.0 + 5.0 * kPi;
  const double a2 = (L2 / 2.0 - 10.0) / 10.0;  // the middle place is on the arc
  CAD_CHECK(places(run({line(0, 0), arc(10, 0, 10, 10, true)}, Point2{20, 10}, false, 3),
                   {{0, 0}, {10.0 + 10.0 * std::sin(a2), 10.0 - 10.0 * std::cos(a2)}, {20, 10}}));
  // Clockwise in a closed loop: the same D walked the other way, the line from (10, 0) to (-10, 0)
  // and the arc clockwise from angle pi back over the top. L / 4 is on the line; L / 2 and 3 L / 4 on
  // the arc at angle pi - (s - 20) / 10.
  const g::PathPoints cw = run({line(10, 0), arc(-10, 0, 0, 0, false)}, Point2{0, 0}, true, 4);
  const double b2 = kPi - (L / 2.0 - 20.0) / 10.0;
  const double b3 = kPi - (3.0 * L / 4.0 - 20.0) / 10.0;
  CAD_CHECK(places(cw, {{10, 0}, {10.0 - L / 4.0, 0}, {10.0 * std::cos(b2), 10.0 * std::sin(b2)},
                        {10.0 * std::cos(b3), 10.0 * std::sin(b3)}}));
  CAD_CHECK(std::fabs(cw.length - L) < 1e-12);
}

CAD_TEST(ends_exact) {
  // The start of an open chain and its end are the stored points bit for bit, however the lengths
  // round; so is a closed loop's first place. The end is 1e-12 off the arc's circle (within tol), so a
  // place recomputed from the length would not be it.
  const Point2 end{1.0, 0.4 + 1e-12};
  const g::PathPoints r = run({line(0.7, 0.1), arc(1.3, 0.1, 1.0, 0.1, true)}, end, false, 7);
  CAD_REQUIRE(r.error == E::none && r.points.size() == 7u);
  CAD_CHECK(r.points[0].x == 0.7 && r.points[0].y == 0.1);
  CAD_CHECK(r.points[6].x == end.x && r.points[6].y == end.y);
  const g::PathPoints c = run({line(0.7, 0.1), line(1.3, 0.1), line(1.0, 0.9)}, Point2{kNaN, 0}, true, 5);
  CAD_REQUIRE(c.error == E::none && c.points.size() == 5u);
  CAD_CHECK(c.points[0].x == 0.7 && c.points[0].y == 0.1);
}

CAD_TEST(errors) {
  const std::vector<g::OutlineEdge> ok = {line(0, 0)};
  CAD_CHECK(refused(run(ok, Point2{10, 0}, false, 3, 0.0), E::bad_tolerance));
  CAD_CHECK(refused(run(ok, Point2{10, 0}, false, 3, -1.0), E::bad_tolerance));
  CAD_CHECK(refused(run(ok, Point2{10, 0}, false, 3, kNaN), E::bad_tolerance));
  CAD_CHECK(refused(run({}, Point2{10, 0}, false, 3), E::empty));
  CAD_CHECK(refused(run({}, Point2{10, 0}, false, 1), E::empty));  // empty before the count
  CAD_CHECK(refused(run(ok, Point2{10, 0}, false, 1), E::bad_count));
  CAD_CHECK(refused(run(ok, Point2{10, 0}, false, 0), E::bad_count));
  CAD_CHECK(refused(run(ok, Point2{kNaN, 0}, false, 1), E::bad_count));  // the count before the points
  // bad_point: a start, an arc's center, the end of an open chain. A line's center is not read.
  CAD_CHECK(refused(run({line(0, kNaN), line(10, 0)}, Point2{10, 10}, false, 3), E::bad_point));
  CAD_CHECK(refused(run({arc(10, 0, kNaN, 0, true)}, Point2{-10, 0}, false, 3), E::bad_point));
  CAD_CHECK(refused(run(ok, Point2{10, kNaN}, false, 3), E::bad_point));
  CAD_CHECK(run({g::OutlineEdge{{0, 0}, false, {kNaN, kNaN}, true}}, Point2{10, 0}, false, 3).error == E::none);
  // bad_point before degenerate and bad_arc on an earlier edge.
  CAD_CHECK(refused(run({line(0, 0), line(0, 0), arc(10, 0, 3, 0, true)}, Point2{kNaN, 1}, false, 3), E::bad_point));
  // degenerate: an edge no longer than tol; on a closed loop also the closing edge.
  CAD_CHECK(refused(run({line(0, 0), line(0, 0)}, Point2{10, 0}, false, 3), E::degenerate));
  CAD_CHECK(refused(run(ok, Point2{0, 0.5e-9}, false, 3), E::degenerate));
  CAD_CHECK(refused(run({line(0, 0), line(10, 0), line(0, 1e-10)}, Point2{0, 0}, true, 3), E::degenerate));
  CAD_CHECK(run(ok, Point2{0, 2e-9}, false, 3).error == E::none);
  CAD_CHECK(refused(run(ok, Point2{0, 0.5}, false, 3, 0.5), E::degenerate));  // exactly tol apart
  // bad_arc: ends not at one radius, a radius not above tol.
  CAD_CHECK(refused(run({arc(10, 0, 0, 0, true)}, Point2{-11, 0}, false, 3), E::bad_arc));
  CAD_CHECK(refused(run({arc(0.8e-10, 0, 0, 0, true)}, Point2{-0.8e-10, 0}, false, 3, 1e-10), E::bad_arc));
  CAD_CHECK(run({arc(10, 0, 0, 0, true)}, Point2{-10 - 0.5e-9, 0}, false, 3).error == E::none);
  // Edges in order: a bad arc on edge 0 before a degenerate edge 1, and the other way round.
  CAD_CHECK(refused(run({arc(10, 0, 0, 0, true), line(-11, 0), line(-11, 0)}, Point2{0, 5}, false, 3), E::bad_arc));
  CAD_CHECK(refused(run({line(20, 0), line(20, 0), arc(10, 0, 0, 0, true)}, Point2{-11, 0}, false, 3), E::degenerate));
}
