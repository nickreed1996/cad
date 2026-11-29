// sketch_path_test.cpp — acceptance tests for T-404: sketch_path takes a sketch's elements as one open
// chain or one closed loop (cad/model/sketch_path.hpp; D-057 point 2).
//
// - open: one line, one line written backwards, one arc (its center ignored), a chain written out of
//   order, a chain whose first element is in its middle, a construction point;
// - closed: the same answer as sketch_loop, closed true;
// - errors: empty, branching (the first point by index), split (two lines, a chain and a loop, two
//   loops), too_few (two lines between two points); never open; empty results on every error.
#include "cad/model/sketch_path.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <vector>

#include "cad/model/sketch_loop.hpp"
#include "cad/model/sketch_points.hpp"

namespace m = cad::model;
using E = m::SketchLoopError;
using V = std::vector<std::size_t>;

namespace {

m::SketchLine ln(std::size_t p, std::size_t q) {
  m::SketchLine l;
  l.p = p;
  l.q = q;
  return l;
}

m::SketchLine arc(std::size_t p, std::size_t q, std::size_t c) {
  m::SketchLine l = ln(p, q);
  l.arc = true;
  l.c = c;
  return l;
}

m::SketchPath run(std::size_t n, const std::vector<m::SketchLine>& lines) { return m::sketch_path(n, lines); }

bool open_path(const m::SketchPath& r, const V& pts, const V& eds) {
  return r.error == E::none && !r.closed && r.points == pts && r.edges == eds && r.at == 0u;
}

bool refused(const m::SketchPath& r, E e, std::size_t at) {
  return r.error == e && r.at == at && !r.closed && r.points.empty() && r.edges.empty();
}

}  // namespace

CAD_TEST(open_chains) {
  CAD_CHECK(open_path(run(2, {ln(0, 1)}), {0, 1}, {0}));
  // Written backwards: the chain still starts at its lower-numbered end.
  CAD_CHECK(open_path(run(2, {ln(1, 0)}), {0, 1}, {0}));
  // One arc a b about m: the center has no element end and is ignored.
  CAD_CHECK(open_path(run(3, {arc(0, 1, 2)}), {0, 1}, {0}));
  CAD_CHECK(open_path(run(3, {arc(1, 0, 2)}), {0, 1}, {0}));
  // a b c d with `line c d`, `line a b`, `line b c`: walked a b c d.
  CAD_CHECK(open_path(run(4, {ln(2, 3), ln(0, 1), ln(1, 2)}), {0, 1, 2, 3}, {1, 2, 0}));
  // The chain b c a: its ends are b (1) and a (0); it starts at a and runs a c b.
  CAD_CHECK(open_path(run(3, {ln(1, 2), ln(2, 0)}), {0, 2, 1}, {1, 0}));
  // The first element in the middle of the chain d a b c: `line a b`, `line b c`, `line d a` with d = 3.
  CAD_CHECK(open_path(run(4, {ln(0, 1), ln(1, 2), ln(3, 0)}), {2, 1, 0, 3}, {1, 0, 2}));
  // A construction point (4) and an arc in the chain.
  CAD_CHECK(open_path(run(5, {ln(0, 1), arc(1, 2, 3)}), {0, 1, 2}, {0, 1}));
}

CAD_TEST(closed_loops) {
  // The square of sketch_loop's header: a b c d, `line a b`, `line c d`, `line d a`, `line b c`.
  const std::vector<m::SketchLine> sq = {ln(0, 1), ln(2, 3), ln(3, 0), ln(1, 2)};
  const m::SketchPath r = run(4, sq);
  const m::SketchLoop lp = m::sketch_loop(4, sq);
  CAD_CHECK(r.error == E::none && r.closed && r.points == lp.points && r.edges == lp.edges && r.at == 0u);
  CAD_CHECK(r.points == V({0, 1, 2, 3}) && r.edges == V({0, 3, 1, 2}));
  // A D: a line and an arc between the same two points, with the center as a third point.
  const m::SketchPath d = run(3, {ln(0, 1), arc(1, 0, 2)});
  CAD_CHECK(d.error == E::none && d.closed && d.points == V({0, 1}) && d.edges == V({0, 1}));
}

CAD_TEST(errors) {
  CAD_CHECK(refused(run(3, {}), E::empty, 0));
  // A T: b is on three lines.
  CAD_CHECK(refused(run(4, {ln(0, 1), ln(1, 2), ln(1, 3)}), E::branching, 1));
  // Two points on three lines: the lower index is reported, and branching comes before an open end.
  CAD_CHECK(refused(run(6, {ln(0, 4), ln(4, 1), ln(4, 2), ln(5, 3), ln(5, 2), ln(5, 0)}), E::branching, 4));
  // Two separate lines: the walk from a covers the first; the second is split.
  CAD_CHECK(refused(run(4, {ln(2, 3), ln(0, 1)}), E::split, 0));
  // A chain a b and a triangle c d e: split at the triangle's lowest element.
  CAD_CHECK(refused(run(5, {ln(2, 3), ln(0, 1), ln(3, 4), ln(4, 2)}), E::split, 0));
  CAD_CHECK(refused(run(5, {ln(0, 1), ln(2, 3), ln(3, 4), ln(4, 2)}), E::split, 1));
  // Two triangles, no ends: sketch_loop's split.
  CAD_CHECK(refused(run(6, {ln(0, 1), ln(1, 2), ln(2, 0), ln(3, 4), ln(4, 5), ln(5, 3)}), E::split, 3));
  // Two lines between the same two points: sketch_loop's too_few.
  CAD_CHECK(refused(run(2, {ln(0, 1), ln(1, 0)}), E::too_few, 0));
}
