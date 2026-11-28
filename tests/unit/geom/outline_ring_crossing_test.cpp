// outline_ring_crossing_test.cpp — acceptance tests for T-394: outline_ring refuses an outline whose
// edges meet anywhere but at the vertex two neighbours share (cad/geom/outline_ring.hpp; D-056 point 3).
//
// - not refused: a slot (lines tangent to arcs at their shared ends), a D shape, a lens, a full circle
//   in two arcs, a line straight into an arc at an angle;
// - refused as crossing: a line through a far arc, an arc through a far line, two arcs through each
//   other, a line touching an arc that is not its neighbour, a line through the far end of its
//   neighbour arc, two arcs of one circle over each other, two lines crossing;
// - the order: crossing after bad_arc and before the area.
#include "cad/geom/outline_ring.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <vector>

#include "cad/geom/ring2.hpp"

namespace g = cad::geom;
using E = g::RingError;

namespace {

constexpr double kTol = 1e-9;

g::OutlineEdge line(double x, double y) { return g::OutlineEdge{{x, y}, false, {0.0, 0.0}, true}; }
g::OutlineEdge arc(double x, double y, double cx, double cy, bool ccw) { return g::OutlineEdge{{x, y}, true, {cx, cy}, ccw}; }

E err(const std::vector<g::OutlineEdge>& e) { return g::outline_ring(e, kTol).error; }

bool crossing(const std::vector<g::OutlineEdge>& e) {
  const g::OutlineRing r = g::outline_ring(e, kTol);
  return r.error == E::crossing && r.ring.edges.empty() && !r.reversed;
}

}  // namespace

CAD_TEST(meeting_only_at_shared_vertices) {
  // A slot: each line tangent to the arcs at its ends.
  CAD_CHECK(err({line(10, 10), arc(50, 10, 50, 20, true), line(50, 30), arc(10, 30, 10, 20, true)}) == E::none);
  // The same slot clockwise (reversed, still no crossing).
  CAD_CHECK(err({arc(10, 10, 10, 20, false), line(10, 30), arc(50, 30, 50, 20, false), line(50, 10)}) == E::none);
  // A D shape, a lens, a full circle in two arcs.
  CAD_CHECK(err({line(0, 0), arc(20, 0, 10, 0, true)}) == E::none);
  CAD_CHECK(err({arc(0, 0, 10, 10, true), arc(20, 0, 10, -10, true)}) == E::none);
  CAD_CHECK(err({arc(0, 0, 10, 0, true), arc(20, 0, 10, 0, true)}) == E::none);
  // A line meeting an arc at an angle: the line's other meeting point with the circle is off the arc.
  // (The arc about (10, 5) from (20, 10) to (0, 10); its circle also passes through (20, 0) and (0, 0),
  // the far ends of the two side lines, which are not on the arc.)
  CAD_CHECK(err({line(0, 0), line(20, 0), arc(20, 10, 10, 5, true), line(0, 10)}) == E::none);
  // Two arcs meeting at a corner at an angle (their circles cross again, off both arcs).
  CAD_CHECK(err({line(0, 0), arc(20, 0, 20, 10, true), arc(20, 20, 10, 20, true), line(0, 20)}) == E::none);
  // A square with its top bowed down by a clockwise arc that stays inside.
  CAD_CHECK(err({line(0, 0), line(20, 0), arc(20, 20, 10, 30, false), line(0, 20)}) == E::none);
  // The big part of a circle under a chord: the arc meets the chord only at its ends.
  CAD_CHECK(err({line(0, 0), arc(20, 0, 10, -5, false)}) == E::none);
}

CAD_TEST(crossings) {
  // A narrow rectangle 5 x 20 whose right side bows left, clockwise about (5, 10) with radius 10: it
  // reaches x = -5 and cuts the left side (x = 0) at y = 10 -+ sqrt(75). Its neighbours, the bottom and
  // top lines, are tangent to it at the shared vertices only.
  CAD_CHECK(crossing({line(0, 0), arc(5, 0, 5, 10, false), line(5, 20), line(0, 20)}));
  // Two arcs through each other: a band 20 wide whose bottom bows up (clockwise about (10, -5), top at
  // y = 6.18) and whose top bows down (clockwise about (10, 15), bottom at y = 3.82).
  CAD_CHECK(crossing({arc(0, 0, 10, -5, false), line(20, 0), arc(20, 10, 10, 15, false), line(0, 10)}));
  // The same band with shallower bows does not cross.
  CAD_CHECK(err({arc(0, 0, 10, -20, false), line(20, 0), arc(20, 10, 10, 30, false), line(0, 10)}) == E::none);
  // An arc that swings back through its neighbour line: a b along y = 0, then clockwise about (15, 3)
  // from b = (20, 0) down and round, meeting y = 0 again at (10, 0), up to c = (15, 3 + sqrt(34)).
  CAD_CHECK(crossing({line(0, 0), arc(20, 0, 15, 3, false), line(15, 3.0 + std::sqrt(34.0))}));
  // A line touching an arc that is not its neighbour, at a point that is no vertex: the half circle
  // about (40, 10) bulging right to (50, 10), and the line x = 50 from (50, 20) to (50, -10).
  CAD_CHECK(crossing({line(0, 0), arc(40, 0, 40, 10, true), line(40, 20), line(50, 20), line(50, -10)}));
  // Two arcs of one circle over each other: the lower half there and back.
  CAD_CHECK(crossing({arc(0, 0, 10, 0, true), arc(20, 0, 10, 0, false)}));
  // Two lines crossing: a bow tie (0, 0) -> (20, 20) -> (20, 0) -> (0, 20) closed by a half circle.
  CAD_CHECK(crossing({line(0, 0), line(20, 20), line(20, 0), arc(0, 20, 0, 10, true)}));
  // Not a crossing: a circle with two flats — two arcs of one circle that are not neighbours and do
  // not overlap.
  CAD_CHECK(err({arc(-6, 8, 0, 0, true), line(-6, -8), arc(6, -8, 0, 0, true), line(6, 8)}) == E::none);
  // The same, written clockwise: each line meets the circle at both its ends, one of them the far end
  // of the arc before or after it, which is not on that arc.
  CAD_CHECK(err({arc(6, 8, 0, 0, false), line(6, -8), arc(-6, -8, 0, 0, false), line(-6, 8)}) == E::none);
  // Two neighbour arcs whose circles meet again at a point on the first arc only: the top dips
  // clockwise about (10, 20) through (10, 10); the right side bulges about (20, 10), whose circle
  // passes (10, 10) too, off that arc.
  CAD_CHECK(err({arc(20, 20, 10, 20, false), line(0, 20), line(0, 0), arc(20, 0, 20, 10, true)}) == E::none);
}

CAD_TEST(the_order) {
  // A bad arc is reported before a crossing.
  CAD_CHECK(err({line(0, 0), arc(5, 0, 5, 10, false), line(5, 21), line(0, 20)}) == E::bad_arc);
  // Crossing is reported, not degenerate, for the overlapping halves (whose area is about zero).
  CAD_CHECK(err({arc(0, 0, 10, 0, true), arc(20, 0, 10, 0, false)}) == E::crossing);
}
