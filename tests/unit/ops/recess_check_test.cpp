// recess_check_test.cpp — acceptance tests for T-132: check_recess in cad/ops/recess_check.hpp.
//
// - bracket: the cable_slot and the four mount holes on the top face pass, each checked against the
//   body with the earlier recesses already cut (add_recess, T-131); a hole in the slot floor passes;
// - crosses_edge: a slot over the block's edge, a hole touching the slot's edge box (the tolerance
//   boundary on both sides), a hole near a corner arc, a hole inside a hole's box (conservative);
// - outside_face: off the part, inside the slot's opening;
// - too_close: deeper than the part, into a recess cut from below;
// - argument errors in order, small edges;
// - the detail helpers: edge boxes in the plane frame, loop polygons, face boxes.
#include "cad/ops/recess_check.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#include "cad/geom/ring2.hpp"
#include "cad/ops/prism.hpp"
#include "cad/ops/recess.hpp"

namespace t = cad::topo;
namespace g = cad::geom;
namespace ops = cad::ops;
using cad::math::Point2;
using cad::math::Point3;
using cad::math::Vec2;
using cad::math::Vec3;
using E = ops::PlacementError;

namespace {

const double kTol = 1e-6;
const t::FaceId kTop = t::make_handle<t::FaceTag>(0);

bool same(double a, double b) { return !(a < b) && !(b < a); }
bool at(Point2 p, double x, double y) { return same(p.x, x) && same(p.y, y); }

t::Body block() {
  return ops::make_prism({Point3{0.0, 0.0, 0.0}, Point3{100.0, 0.0, 0.0}, Point3{100.0, 60.0, 0.0}, Point3{0.0, 60.0, 0.0}},
                         Vec3{0.0, 0.0, 20.0}, kTol)
      .body;
}
g::Ring slot(double x = 50.0, double y = 30.0) { return g::rounded_rect_ring(Point2{x, y}, Vec2{40.0, 12.0}, 3.0).ring; }
g::Ring hole(double x, double y, double r = 2.1) { return g::circle_ring(Point2{x, y}, r).ring; }

bool is(const ops::PlacementCheck& c, E e, std::uint32_t index = 0) { return c.error == e && c.index == index; }

}  // namespace

CAD_TEST(bracket) {
  t::Body b = block();
  CAD_CHECK(is(ops::check_recess(b, kTop, slot(), 8.0, kTol), E::none));
  const ops::RecessBuild s = ops::add_recess(b, kTop, slot(), 8.0);
  CAD_REQUIRE(s.error == ops::RecessError::none);
  for (const Point2 p : {Point2{10.0, 10.0}, Point2{90.0, 10.0}, Point2{10.0, 50.0}, Point2{90.0, 50.0}}) {
    CAD_CHECK(is(ops::check_recess(b, kTop, hole(p.x, p.y), 10.0, kTol), E::none));
    CAD_REQUIRE(ops::add_recess(b, kTop, hole(p.x, p.y), 10.0).error == ops::RecessError::none);
  }
  // A hole in the slot floor (z = 12), whose outer loop has arcs; and the same hole again on the top
  // face, which is now inside the slot's hole loop.
  CAD_CHECK(is(ops::check_recess(b, s.topo.floor, hole(60.0, 30.0), 3.0, kTol), E::none));
  CAD_CHECK(is(ops::check_recess(b, kTop, hole(60.0, 30.0), 3.0, kTol), E::outside_face, s.topo.top_loop.index));
  // Between two holes and the slot, away from everything: still fine.
  CAD_CHECK(is(ops::check_recess(b, kTop, hole(20.0, 10.0, 1.0), 5.0, kTol), E::none));
}

CAD_TEST(crosses_edge) {
  t::Body b = block();
  // Over the block's left edge (x = 0): the first edge of the outer loop whose box meets the ring's.
  const t::LoopId outer = t::at(b, kTop).first_loop;
  std::uint32_t left = 0;
  {
    const t::CoedgeId first = t::at(b, outer).first;
    t::CoedgeId c = first;
    do {
      const t::Edge& e = t::at(b, t::at(b, c).edge);
      if (t::at(b, e.v0).point.x < 1.0 && t::at(b, e.v1).point.x < 1.0) left = t::at(b, c).edge.index;
      c = t::at(b, c).next;
    } while (c != first);
  }
  CAD_CHECK(is(ops::check_recess(b, kTop, slot(15.0, 30.0), 8.0, kTol), E::crosses_edge, left));
  const ops::RecessBuild s = ops::add_recess(b, kTop, slot(), 8.0);
  CAD_REQUIRE(s.error == ops::RecessError::none);
  // The slot's bottom line runs at y = 24 (x 33 .. 67). A hole below it, its box's top 2 tol, then
  // 0.5 tol, under that line.
  const std::uint32_t bottom_line = s.topo.top_edges[0].index;
  CAD_CHECK(is(ops::check_recess(b, kTop, hole(50.0, 24.0 - 2.1 - 2.0 * kTol), 5.0, kTol), E::none));
  CAD_CHECK(is(ops::check_recess(b, kTop, hole(50.0, 24.0 - 2.1 - 0.5 * kTol), 5.0, kTol), E::crosses_edge, bottom_line));
  // Near the +X-Y corner: the arc's box is the box of the quarter itself, (67 .. 70, 24 .. 27)
  // (T-259; it used to be the whole circle's). A small hole in the gap between the quarter and the
  // corner of its box (on the face, 3.5 from the arc's centre) is refused; the slot loop lists that
  // arc (ring edge 1) before the bottom line (ring edge 0), and the bottom line's box is not met
  // anyway.
  CAD_CHECK(is(ops::check_recess(b, kTop, hole(69.5, 24.5, 0.2), 5.0, kTol), E::crosses_edge, s.topo.top_edges[1].index));
  // Right of the circle's box: 2 tol clear passes, 0.5 tol clear is within the padding.
  CAD_CHECK(is(ops::check_recess(b, kTop, hole(70.2 + 2.0 * kTol, 25.0, 0.2), 5.0, kTol), E::none));
  CAD_CHECK(is(ops::check_recess(b, kTop, hole(70.2 + 0.5 * kTol, 25.0, 0.2), 5.0, kTol), E::crosses_edge,
               s.topo.top_edges[1].index));
  // A hole, then a smaller one inside its box: refused, conservatively.
  const ops::RecessBuild h = ops::add_recess(b, kTop, hole(10.0, 10.0), 10.0);
  CAD_REQUIRE(h.error == ops::RecessError::none);
  CAD_CHECK(is(ops::check_recess(b, kTop, hole(10.0, 10.0, 1.0), 5.0, kTol), E::crosses_edge, h.topo.top_edges[0].index));
  // In the hole's floor: inside the floor's rim (T-262 judges a disc by its circle). The hole's
  // own wall stands on that rim and rises from it, so since T-298 it is skipped and the recess passes.
  CAD_CHECK(ops::check_recess(b, h.topo.floor, hole(10.0, 10.0, 1.0), 5.0, kTol).error == E::none);
}

CAD_TEST(outside_face) {
  t::Body b = block();
  const t::LoopId outer = t::at(b, kTop).first_loop;
  CAD_CHECK(is(ops::check_recess(b, kTop, hole(150.0, 30.0), 5.0, kTol), E::outside_face, outer.index));
  CAD_CHECK(is(ops::check_recess(b, kTop, hole(50.0, -30.0), 5.0, kTol), E::outside_face, outer.index));
  // The first loop that fails is reported: a ring inside the second of two hole loops.
  const ops::RecessBuild s = ops::add_recess(b, kTop, slot(), 8.0);
  const ops::RecessBuild h = ops::add_recess(b, kTop, g::rounded_rect_ring(Point2{15.0, 45.0}, Vec2{20.0, 20.0}, 2.0).ring, 4.0);
  CAD_REQUIRE(s.error == ops::RecessError::none && h.error == ops::RecessError::none);
  CAD_CHECK(is(ops::check_recess(b, kTop, hole(15.0, 45.0), 2.0, kTol), E::outside_face, h.topo.top_loop.index));
  CAD_CHECK(is(ops::check_recess(b, kTop, hole(40.0, 30.0), 2.0, kTol), E::outside_face, s.topo.top_loop.index));
}

CAD_TEST(too_close) {
  t::Body b = block();
  // Deeper than the part: the bottom (face 1) is within the recess box.
  CAD_CHECK(is(ops::check_recess(b, kTop, hole(10.0, 30.0), 25.0, kTol), E::too_close, 1u));
  CAD_CHECK(is(ops::check_recess(b, kTop, hole(10.0, 30.0), 20.0 - 2.0 * kTol, kTol), E::none));
  CAD_CHECK(is(ops::check_recess(b, kTop, hole(10.0, 30.0), 20.0 - 0.5 * kTol, kTol), E::too_close, 1u));
  // A pocket cut from below up to z = 10, then a hole from the top: 9 deep is clear, 12 deep is not.
  const t::FaceId bottom = t::make_handle<t::FaceTag>(1);
  const g::Plane p = b.planes[t::at(b, bottom).surface.index];
  const std::array<double, 2> c = g::project(p, Point3{50.0, 30.0, 0.0});
  const ops::RecessBuild under = ops::add_recess(b, bottom, g::rounded_rect_ring(Point2{c[0], c[1]}, Vec2{20.0, 20.0}, 2.0).ring, 10.0);
  CAD_REQUIRE(under.error == ops::RecessError::none);
  CAD_CHECK(is(ops::check_recess(b, kTop, hole(50.0, 30.0), 9.0, kTol), E::none));
  // The lowest-index face whose box meets the recess box: the floor of the pocket from below.
  CAD_CHECK(is(ops::check_recess(b, kTop, hole(50.0, 30.0), 12.0, kTol), E::too_close, under.topo.floor.index));
  // Deeper still: both the bottom (face 1) and that floor meet the box; the lowest index is reported.
  CAD_CHECK(is(ops::check_recess(b, kTop, hole(50.0, 30.0), 25.0, kTol), E::too_close, 1u));
  // Its walls reach z = 10 too: from a hole at the pocket's edge, the wall comes first in face order
  // only if it is the lowest index meeting the box, which the floor (made first) always beats.
  CAD_CHECK(under.topo.floor.index < under.topo.walls[0].index);
}

CAD_TEST(too_close_padding) {
  // Dead faces are skipped: with the bottom killed, a hole deeper than the part passes.
  t::Body dead = block();
  dead.faces[1].alive = false;
  CAD_CHECK(is(ops::check_recess(dead, kTop, hole(10.0, 30.0), 25.0, kTol), E::none));
  // The box reaches tol above the face too: move the bottom's four vertices (z = 0) to just above the
  // top (check_recess only reads, so the body need not be valid).
  for (const double above : {1.5 * kTol, 0.5 * kTol}) {
    t::Body b = block();
    for (t::Vertex& v : b.vertices)
      if (v.point.z < 1.0) v.point.z = 20.0 + above;
    const ops::PlacementCheck c = ops::check_recess(b, kTop, hole(10.0, 30.0), 5.0, kTol);
    CAD_CHECK(above > kTol ? is(c, E::none) : is(c, E::too_close, 1u));
  }
}

CAD_TEST(argument_errors) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  t::Body b = block();
  // Order: face, planar, reversed, tolerance, depth, ring.
  CAD_CHECK(is(ops::check_recess(b, t::make_handle<t::FaceTag>(6), g::Ring{}, nan, nan), E::bad_face));
  CAD_CHECK(is(ops::check_recess(b, t::FaceId{}, slot(), 8.0, kTol), E::bad_face));
  t::Body dead = block();
  dead.faces[0].alive = false;
  CAD_CHECK(is(ops::check_recess(dead, kTop, slot(), 8.0, kTol), E::bad_face));
  t::Body cyl = block();
  const ops::RecessBuild h = ops::add_recess(cyl, kTop, hole(10.0, 10.0), 5.0);
  CAD_REQUIRE(h.error == ops::RecessError::none);
  CAD_CHECK(is(ops::check_recess(cyl, h.topo.walls[0], g::Ring{}, nan, nan), E::not_planar));
  t::Body far = block();
  far.faces[0].surface.index = 50;
  CAD_CHECK(is(ops::check_recess(far, kTop, slot(), 8.0, kTol), E::not_planar));
  t::Body rev = block();
  rev.faces[0].reversed = true;
  CAD_CHECK(is(ops::check_recess(rev, kTop, g::Ring{}, nan, nan), E::reversed_face));
  for (const double tol : {0.0, -1e-6, nan, std::numeric_limits<double>::infinity()})
    CAD_CHECK(is(ops::check_recess(b, kTop, g::Ring{}, nan, tol), E::bad_tolerance));
  for (const double d : {0.0, -1.0, nan, std::numeric_limits<double>::infinity()})
    CAD_CHECK(is(ops::check_recess(b, kTop, g::Ring{}, d, kTol), E::bad_depth));
  CAD_CHECK(is(ops::check_recess(b, kTop, g::Ring{}, 5.0, kTol), E::bad_ring));
  g::Ring line1;
  line1.edges.push_back(g::RingEdge{});
  CAD_CHECK(is(ops::check_recess(b, kTop, line1, 5.0, kTol), E::bad_ring));
  // Small edges: the radius of a circle; the straight parts of a rounded rectangle (edge 0 is the bottom
  // line, edge 2 the right one); a radius at the tolerance itself.
  CAD_CHECK(is(ops::check_recess(b, kTop, hole(50.0, 30.0, 1e-6), 5.0, kTol), E::small_edge, 0u));
  CAD_CHECK(is(ops::check_recess(b, kTop, hole(50.0, 30.0, 2e-6), 5.0, kTol), E::none));
  CAD_CHECK(is(ops::check_recess(b, kTop, g::rounded_rect_ring(Point2{50.0, 30.0}, Vec2{6.0 + 0.5e-6, 10.0}, 3.0).ring, 5.0,
                                 kTol),
               E::small_edge, 0u));
  CAD_CHECK(is(ops::check_recess(b, kTop, g::rounded_rect_ring(Point2{50.0, 30.0}, Vec2{10.0, 6.0 + 0.5e-6}, 3.0).ring, 5.0,
                                 kTol),
               E::small_edge, 2u));
  CAD_CHECK(is(ops::check_recess(b, kTop, g::rounded_rect_ring(Point2{50.0, 30.0}, Vec2{10.0, 10.0}, 0.5e-6).ring, 5.0, kTol),
               E::small_edge, 1u));
  CAD_CHECK(is(ops::check_recess(b, kTop, g::rounded_rect_ring(Point2{50.0, 30.0}, Vec2{6.0 + 4e-6, 6.0 + 4e-6}, 3.0).ring,
                                 5.0, kTol),
               E::none));
}

CAD_TEST(helpers) {
  t::Body b = block();
  const ops::RecessBuild s = ops::add_recess(b, kTop, slot(), 8.0);
  CAD_REQUIRE(s.error == ops::RecessError::none);
  const g::Plane& p = b.planes[t::at(b, kTop).surface.index];
  // A line's box: its two ends; an arc's: the box of the arc itself (T-259).
  const g::Box2 lb = ops::detail::edge_box_uv(b, p, s.topo.top_edges[0]);
  CAD_CHECK(at(lb.lo, 33.0, 24.0) && at(lb.hi, 67.0, 24.0));
  const g::Box2 ab = ops::detail::edge_box_uv(b, p, s.topo.top_edges[7]);
  CAD_CHECK(std::fabs(ab.lo.x - 30.0) < 1e-9 && std::fabs(ab.lo.y - 24.0) < 1e-9 && std::fabs(ab.hi.x - 33.0) < 1e-9 &&
            std::fabs(ab.hi.y - 27.0) < 1e-9);
  // Loop polygons: the start vertices of the coedges, from first, in the plane frame.
  const std::vector<Point2> hp = ops::detail::loop_polygon(b, p, s.topo.top_loop);
  CAD_REQUIRE(hp.size() == 8u);
  CAD_CHECK(at(hp[0], 33.0, 24.0) && at(hp[1], 30.0, 27.0) && at(hp[7], 67.0, 24.0));
  const g::Plane& fp = b.planes[t::at(b, s.topo.floor).surface.index];
  const std::vector<Point2> fl = ops::detail::loop_polygon(b, fp, t::at(b, s.topo.floor).first_loop);
  CAD_REQUIRE(fl.size() == 8u);
  CAD_CHECK(at(fl[0], 30.0, 27.0) && at(fl[1], 33.0, 24.0));
  // Face boxes: lines by their ends, circle edges by the box of their arc.
  const cad::math::Box3 fb = ops::detail::face_box(b, s.topo.walls[1]);
  CAD_CHECK(std::fabs(fb.lo.x - 67.0) < 1e-9 && std::fabs(fb.lo.y - 24.0) < 1e-9 && same(fb.lo.z, 12.0) &&
            std::fabs(fb.hi.x - 70.0) < 1e-9 && std::fabs(fb.hi.y - 27.0) < 1e-9 && same(fb.hi.z, 20.0));
  const cad::math::Box3 tb = ops::detail::face_box(b, kTop);
  CAD_CHECK(same(tb.lo.x, 0.0) && same(tb.hi.x, 100.0) && same(tb.lo.z, 20.0) && same(tb.hi.z, 20.0));
  // overlap2: closed boxes, touching counts.
  g::Box2 a;
  a.lo = Point2{0.0, 0.0};
  a.hi = Point2{1.0, 1.0};
  g::Box2 c;
  c.lo = Point2{1.0, 1.0};
  c.hi = Point2{2.0, 2.0};
  CAD_CHECK(ops::detail::overlap2(a, c) && ops::detail::overlap2(c, a));
  c.lo.x = std::nextafter(1.0, 2.0);
  CAD_CHECK(!ops::detail::overlap2(a, c) && !ops::detail::overlap2(c, a));
  c.lo = Point2{-5.0, std::nextafter(1.0, 2.0)};
  CAD_CHECK(!ops::detail::overlap2(a, c) && !ops::detail::overlap2(c, a));
}
