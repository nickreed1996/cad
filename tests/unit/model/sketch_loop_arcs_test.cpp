// sketch_loop_arcs_test.cpp — acceptance tests for T-389: sketch_loop with arcs among the elements
// (cad/model/sketch_loop.hpp; D-055 point 8).
//
// - an arc takes part in the loop by its two ends, like a line; its center is a point no element ends
//   on and is ignored;
// - a loop of two points is enough when one of its two elements is an arc (a D shape, a lens); two
//   lines there and back are still too_few;
// - the other refusals are as before, with arcs counted by their ends.
#include "cad/model/sketch_loop.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <vector>

#include "cad/model/sketch_points.hpp"

namespace m = cad::model;
using E = m::SketchLoopError;
using Ix = std::vector<std::size_t>;

namespace {

struct El {
  std::size_t p;
  std::size_t q;
  bool arc;
  std::size_t c;
};

std::vector<m::SketchLine> elements(const std::vector<El>& es) {
  std::vector<m::SketchLine> out;
  for (const El& e : es) {
    m::SketchLine ln;
    ln.p = e.p;
    ln.q = e.q;
    ln.arc = e.arc;
    ln.c = e.c;
    out.push_back(ln);
  }
  return out;
}

m::SketchLoop loop(std::size_t n, const std::vector<El>& es) { return m::sketch_loop(n, elements(es)); }

bool is(const m::SketchLoop& r, const Ix& points, const Ix& edges) {
  return r.error == E::none && r.points == points && r.edges == edges && r.at == 0u;
}

bool fails(const m::SketchLoop& r, E e, std::size_t at) {
  return r.error == e && r.at == at && r.points.empty() && r.edges.empty();
}

constexpr bool L = false;
constexpr bool A = true;

}  // namespace

CAD_TEST(arcs_in_a_loop) {
  // A slot: a b (line), b c about m (arc), c d (line), d a about n (arc); m = 4 and n = 5 are centers.
  CAD_CHECK(is(loop(6, {{0, 1, L, 0}, {1, 2, A, 4}, {2, 3, L, 0}, {3, 0, A, 5}}), {0, 1, 2, 3}, {0, 1, 2, 3}));
  // Written in another order and either way round: as for lines.
  CAD_CHECK(is(loop(6, {{3, 0, A, 5}, {2, 1, A, 4}, {0, 1, L, 0}, {3, 2, L, 0}}), {3, 0, 1, 2}, {0, 2, 1, 3}));
  // A center that is also a point of the loop does not count as an end of its arc: m is point 2 here,
  // a corner of the triangle a b m, and the arc a b about m closes nothing by its center.
  CAD_CHECK(is(loop(3, {{0, 1, A, 2}, {1, 2, L, 0}, {2, 0, L, 0}}), {0, 1, 2}, {0, 1, 2}));
  // The center of a lone arc is still not an end: a b about c alone is open at a.
  CAD_CHECK(fails(loop(3, {{0, 1, A, 2}}), E::open, 0));
}

CAD_TEST(two_points) {
  // A D shape: a line and an arc between the same two points, either order and either way round.
  CAD_CHECK(is(loop(3, {{0, 1, L, 0}, {1, 0, A, 2}}), {0, 1}, {0, 1}));
  CAD_CHECK(is(loop(3, {{1, 0, A, 2}, {0, 1, L, 0}}), {1, 0}, {0, 1}));
  CAD_CHECK(is(loop(3, {{0, 1, L, 0}, {0, 1, A, 2}}), {0, 1}, {0, 1}));
  // A lens: two arcs.
  CAD_CHECK(is(loop(4, {{0, 1, A, 2}, {1, 0, A, 3}}), {0, 1}, {0, 1}));
  // Two lines there and back are still too few, with or without centers lying about.
  CAD_CHECK(fails(loop(3, {{0, 1, L, 0}, {1, 0, L, 0}}), E::too_few, 0));
  CAD_CHECK(fails(loop(3, {{0, 1, L, 2}, {1, 0, L, 2}}), E::too_few, 0));
  // A line's center field means nothing: only the arc flag makes an arc.
  CAD_CHECK(fails(loop(4, {{2, 1, L, 3}, {2, 1, L, 0}}), E::too_few, 0));
}

CAD_TEST(refusals_count_ends) {
  // An arc's end on one element only: open, at that point.
  CAD_CHECK(fails(loop(5, {{0, 1, L, 0}, {1, 2, A, 4}, {2, 3, L, 0}}), E::open, 0));
  // Three elements at a point.
  CAD_CHECK(fails(loop(4, {{0, 1, L, 0}, {1, 0, A, 3}, {0, 2, L, 0}, {2, 0, A, 3}, {1, 2, L, 0}}), E::branching, 0));
  // Two loops: a D shape and a triangle.
  CAD_CHECK(fails(loop(6, {{0, 1, L, 0}, {1, 0, A, 5}, {2, 3, L, 0}, {3, 4, L, 0}, {4, 2, L, 0}}), E::split, 2));
  // A lens and a D shape apart: split, not too_few.
  CAD_CHECK(fails(loop(6, {{0, 1, A, 4}, {1, 0, A, 5}, {2, 3, L, 0}, {3, 2, A, 4}}), E::split, 2));
  // No elements.
  CAD_CHECK(fails(loop(3, {}), E::empty, 0));
}
