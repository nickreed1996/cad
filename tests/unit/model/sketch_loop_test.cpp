// sketch_loop_test.cpp — acceptance tests for T-377: the lines of a sketch as one closed loop
// (cad/model/sketch_loop.hpp: sketch_loop; D-050 "its lines must form one closed loop",
// docs/algorithms/sketch.md).
//
// - a loop written in order, written in any order and with lines written either way round: the
//   points in walking order from the first line, and the line of each edge;
// - points no line uses are ignored;
// - what is refused, and what it names: no lines, a point used by one line, a point used by more
//   than two, more than one loop, fewer than three points.
#include "cad/model/sketch_loop.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <utility>
#include <vector>

#include "cad/model/sketch_points.hpp"

namespace m = cad::model;
using E = m::SketchLoopError;
using Ix = std::vector<std::size_t>;

namespace {

// Lines from pairs of point indices.
std::vector<m::SketchLine> lines(const std::vector<std::pair<std::size_t, std::size_t>>& pq) {
  std::vector<m::SketchLine> out;
  for (const auto& e : pq) {
    m::SketchLine ln;
    ln.p = e.first;
    ln.q = e.second;
    out.push_back(ln);
  }
  return out;
}

m::SketchLoop loop(std::size_t n, const std::vector<std::pair<std::size_t, std::size_t>>& pq) {
  return m::sketch_loop(n, lines(pq));
}

bool is(const m::SketchLoop& r, const Ix& points, const Ix& edges) {
  return r.error == E::none && r.points == points && r.edges == edges && r.at == 0u;
}

bool fails(const m::SketchLoop& r, E e, std::size_t at) {
  return r.error == e && r.at == at && r.points.empty() && r.edges.empty();
}

}  // namespace

CAD_TEST(loops) {
  // A rectangle written in order: a b, b c, c d, d a.
  CAD_CHECK(is(loop(4, {{0, 1}, {1, 2}, {2, 3}, {3, 0}}), {0, 1, 2, 3}, {0, 1, 2, 3}));
  // A triangle.
  CAD_CHECK(is(loop(3, {{0, 1}, {1, 2}, {2, 0}}), {0, 1, 2}, {0, 1, 2}));
  // The walk starts with the first line, from its first point to its second: here from 2 to 0.
  CAD_CHECK(is(loop(3, {{2, 0}, {0, 1}, {1, 2}}), {2, 0, 1}, {0, 1, 2}));
  // Lines written the other way round are walked against their direction.
  CAD_CHECK(is(loop(4, {{0, 1}, {2, 1}, {2, 3}, {0, 3}}), {0, 1, 2, 3}, {0, 1, 2, 3}));
  CAD_CHECK(is(loop(3, {{1, 0}, {1, 2}, {0, 2}}), {1, 0, 2}, {0, 2, 1}));
  // Lines written in any order: edge k of the loop is the line edges[k].
  CAD_CHECK(is(loop(4, {{0, 1}, {2, 3}, {3, 0}, {1, 2}}), {0, 1, 2, 3}, {0, 3, 1, 2}));
  CAD_CHECK(is(loop(5, {{3, 4}, {0, 1}, {4, 0}, {2, 3}, {1, 2}}), {3, 4, 0, 1, 2}, {0, 2, 1, 4, 3}));
  // Point numbers need not be in loop order.
  CAD_CHECK(is(loop(4, {{2, 0}, {0, 3}, {3, 1}, {1, 2}}), {2, 0, 3, 1}, {0, 1, 2, 3}));
  // Points that no line uses are not part of the outline: 0, 3 and 6 here.
  CAD_CHECK(is(loop(7, {{1, 2}, {2, 4}, {4, 5}, {5, 1}}), {1, 2, 4, 5}, {0, 1, 2, 3}));
}

CAD_TEST(refused) {
  // No lines at all, with or without points.
  CAD_CHECK(fails(loop(0, {}), E::empty, 0) && fails(loop(4, {}), E::empty, 0));
  // Open: a point used by one line. The lowest such point is named.
  CAD_CHECK(fails(loop(2, {{0, 1}}), E::open, 0));
  CAD_CHECK(fails(loop(4, {{0, 1}, {1, 2}, {2, 3}}), E::open, 0));
  CAD_CHECK(fails(loop(4, {{1, 2}, {2, 3}, {3, 0}}), E::open, 0));
  CAD_CHECK(fails(loop(5, {{1, 2}, {2, 3}, {3, 4}}), E::open, 1));
  CAD_CHECK(fails(loop(5, {{0, 1}, {1, 2}, {2, 0}, {3, 4}}), E::open, 3));
  // Branching: a point used by more than two lines.
  CAD_CHECK(fails(loop(5, {{0, 1}, {1, 2}, {2, 0}, {2, 3}, {3, 4}, {4, 2}}), E::branching, 2));
  CAD_CHECK(fails(loop(2, {{0, 1}, {1, 0}, {0, 1}, {1, 0}}), E::branching, 0));
  // Whichever comes first by point number is reported: point 1 is open, point 2 branches.
  CAD_CHECK(fails(loop(5, {{1, 2}, {2, 3}, {3, 4}, {4, 2}}), E::open, 1));
  CAD_CHECK(fails(loop(5, {{0, 1}, {1, 2}, {2, 0}, {0, 3}, {3, 4}}), E::branching, 0));
  // A line written three times makes its points branch.
  CAD_CHECK(fails(loop(3, {{0, 1}, {1, 2}, {2, 0}, {0, 1}, {1, 0}}), E::branching, 0));
  // Two loops: the lowest line that is not in the first line's loop is named.
  CAD_CHECK(fails(loop(6, {{0, 1}, {1, 2}, {2, 0}, {3, 4}, {4, 5}, {5, 3}}), E::split, 3));
  CAD_CHECK(fails(loop(6, {{0, 1}, {3, 4}, {1, 2}, {4, 5}, {2, 0}, {5, 3}}), E::split, 1));
  CAD_CHECK(fails(loop(7, {{4, 5}, {5, 6}, {0, 1}, {6, 4}, {1, 2}, {2, 3}, {3, 0}}), E::split, 2));
  // Fewer than three points: the same line there and back.
  CAD_CHECK(fails(loop(2, {{0, 1}, {1, 0}}), E::too_few, 0));
  CAD_CHECK(fails(loop(3, {{2, 1}, {2, 1}}), E::too_few, 0));
  // ... and when there is also a second loop, that is said first.
  CAD_CHECK(fails(loop(5, {{0, 1}, {1, 0}, {2, 3}, {3, 4}, {4, 2}}), E::split, 2));
}
