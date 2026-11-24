// recess_arc_box_test.cpp — acceptance tests for T-259: check_recess bounds a circle edge by the
// box of the arc it covers, not of its whole circle (cad/ops/recess_check.hpp, arc_extent of
// T-258), so a recess near a rounded outer corner of a plate is no longer refused.
//
// The plate: 100 x 60 x 20 with corner radius 6 (make_ring_prism), its top face 0. The corner at
// the origin is the quarter arc about (6, 6), whose own box is (0 .. 6, 0 .. 6); its whole circle's
// box was (0 .. 12, 0 .. 12).
//
// - holes that are clear of the arc's box pass, on the tolerance boundary too; holes that meet it
//   are still refused, whether they are off the plate or merely in the box (conservative);
// - condition 3 uses the arc too: a deep hole beside the corner's cylinder face passes;
// - a full circle is still its whole circle: a hole in another hole's box is refused as before;
// - the helpers: edge_box_uv and face_box for an arc, a line and a full circle;
// - a plate on another plane, whose frame origin is not the world origin;
// - through build_part: a rounded plate with a hole near each corner builds.
#include "cad/ops/recess_check.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include "cad/geom/plane.hpp"
#include "cad/geom/ring2.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/math/box3.hpp"
#include "cad/math/point2.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec2.hpp"
#include "cad/math/vec3.hpp"
#include "cad/model/build.hpp"
#include "cad/ops/recess.hpp"
#include "cad/ops/ring_prism.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/validate.hpp"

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

bool near(double a, double b) { return std::fabs(a - b) < 1e-9; }
bool at(Point2 p, double x, double y) { return near(p.x, x) && near(p.y, y); }
bool at(Point3 p, double x, double y, double z) { return near(p.x, x) && near(p.y, y) && near(p.z, z); }

// The plate on `base`: ring edges 0 .. 7 are line, corner, line, corner, ..., edge 7 the corner at
// the ring's origin. Edge 16 + k is the top edge over ring edge k; face 2 + k the side over it.
t::Body plate(const g::Plane& base = g::Plane{}) {
  const g::RingResult rr = g::rounded_rect_ring(Point2{50.0, 30.0}, Vec2{100.0, 60.0}, 6.0);
  if (rr.error != g::RingError::none) return {};
  ops::RingPrismBuild p = ops::make_ring_prism(rr.ring, base, 20.0, kTol);
  return p.error == ops::RingPrismError::none ? std::move(p.body) : t::Body{};
}

g::Ring hole(double x, double y, double r = 2.5) { return g::circle_ring(Point2{x, y}, r).ring; }

// The edge the check blames is a circle edge about (cx, cy) in the top plane.
bool blames_arc(const t::Body& b, const ops::PlacementCheck& c, double cx, double cy) {
  if (c.error != E::crosses_edge || c.index >= b.edges.size()) return false;
  const t::Edge& e = b.edges[c.index];
  if (e.curve.kind != t::CurveKind::circle) return false;
  const Point3 o = b.circles[e.curve.index].frame.origin;
  return near(o.x, cx) && near(o.y, cy);
}

}  // namespace

CAD_TEST(holes_near_a_rounded_corner) {
  const t::Body b = plate();
  CAD_REQUIRE(b.faces.size() == 10u && b.edges.size() == 24u);
  // Clear of the arc's own box (0 .. 6, 0 .. 6): these were refused when the box was the circle's.
  CAD_CHECK(ops::check_recess(b, kTop, hole(10.0, 10.0), 5.0, kTol).error == E::none);
  CAD_CHECK(ops::check_recess(b, kTop, hole(9.0, 3.0), 5.0, kTol).error == E::none);
  CAD_CHECK(ops::check_recess(b, kTop, hole(3.0, 9.0), 5.0, kTol).error == E::none);
  // The same at the three other corners.
  CAD_CHECK(ops::check_recess(b, kTop, hole(90.0, 10.0), 5.0, kTol).error == E::none);
  CAD_CHECK(ops::check_recess(b, kTop, hole(90.0, 50.0), 5.0, kTol).error == E::none);
  CAD_CHECK(ops::check_recess(b, kTop, hole(10.0, 50.0), 5.0, kTol).error == E::none);
  // The tolerance boundary against the arc's box, whose right side is u = 6: the hole's box 2 tol
  // clear of it passes, 0.5 tol clear is within the padding.
  CAD_CHECK(ops::check_recess(b, kTop, hole(8.5 + 2.0 * kTol, 4.0), 5.0, kTol).error == E::none);
  CAD_CHECK(blames_arc(b, ops::check_recess(b, kTop, hole(8.5 + 0.5 * kTol, 4.0), 5.0, kTol), 6.0, 6.0));
  // Meeting the arc's box is still refused: off the plate beyond the arc, and — conservative — on
  // the plate but inside the box.
  CAD_CHECK(blames_arc(b, ops::check_recess(b, kTop, hole(2.0, 2.0, 1.0), 5.0, kTol), 6.0, 6.0));
  CAD_CHECK(blames_arc(b, ops::check_recess(b, kTop, hole(4.5, 4.5, 0.5), 5.0, kTol), 6.0, 6.0));
  CAD_CHECK(blames_arc(b, ops::check_recess(b, kTop, hole(96.0, 56.0, 0.5), 5.0, kTol), 94.0, 54.0));
  // A hole over a straight side is refused as before, and one off the plate entirely too.
  CAD_CHECK(ops::check_recess(b, kTop, hole(50.0, 1.0), 5.0, kTol).error == E::crosses_edge);
  CAD_CHECK(ops::check_recess(b, kTop, hole(150.0, 30.0), 5.0, kTol).error == E::outside_face);
}

CAD_TEST(the_depth_beside_a_corner) {
  const t::Body b = plate();
  CAD_REQUIRE(b.faces.size() == 10u);
  // Condition 3 compares the recess box with every other face's box. The corner's cylinder face is
  // boxed by its arcs, (0 .. 6, 0 .. 6, 0 .. 20), so a deep hole at (10, 10) is clear of it.
  CAD_CHECK(ops::check_recess(b, kTop, hole(10.0, 10.0), 19.0, kTol).error == E::none);
  // Through the bottom: still too close to the bottom face (face 1).
  CAD_CHECK(ops::check_recess(b, kTop, hole(10.0, 10.0), 20.0, kTol).error == E::too_close);
  CAD_CHECK(ops::check_recess(b, kTop, hole(10.0, 10.0), 25.0, kTol).error == E::too_close);
}

CAD_TEST(a_full_circle_is_still_its_whole_circle) {
  t::Body b = plate();
  CAD_REQUIRE(b.faces.size() == 10u);
  CAD_REQUIRE(ops::check_recess(b, kTop, hole(50.0, 30.0, 5.0), 8.0, kTol).error == E::none);
  const ops::RecessBuild first = ops::add_recess(b, kTop, hole(50.0, 30.0, 5.0), 8.0);
  CAD_REQUIRE(first.error == ops::RecessError::none);
  // 5.5 from the first hole's centre: outside the hole, inside its box (45 .. 55, 25 .. 35).
  const ops::PlacementCheck c = ops::check_recess(b, kTop, hole(53.9, 33.9, 0.3), 5.0, kTol);
  CAD_CHECK(blames_arc(b, c, 50.0, 30.0));
  CAD_CHECK(ops::check_recess(b, kTop, hole(60.0, 30.0, 2.0), 5.0, kTol).error == E::none);
  // The hole's top edge is one closed circle: its box is the whole circle's.
  const g::Plane& p = b.planes[t::at(b, kTop).surface.index];
  const g::Box2 hb = ops::detail::edge_box_uv(b, p, first.topo.top_edges[0]);
  CAD_CHECK(at(hb.lo, 45.0, 25.0) && at(hb.hi, 55.0, 35.0));
  // Its wall, a whole cylinder: (45 .. 55, 25 .. 35, 12 .. 20).
  const cad::math::Box3 wb = ops::detail::face_box(b, first.topo.walls[0]);
  CAD_CHECK(at(wb.lo, 45.0, 25.0, 12.0) && at(wb.hi, 55.0, 35.0, 20.0));
}

CAD_TEST(helpers) {
  const t::Body b = plate();
  CAD_REQUIRE(b.faces.size() == 10u && b.edges.size() == 24u);
  const g::Plane& p = b.planes[t::at(b, kTop).surface.index];
  // The top edge over ring edge 7, the corner at the origin: the quarter's own box.
  const t::EdgeId corner = t::make_handle<t::EdgeTag>(23);
  CAD_REQUIRE(t::at(b, corner).curve.kind == t::CurveKind::circle);
  const g::Box2 ab = ops::detail::edge_box_uv(b, p, corner);
  CAD_CHECK(at(ab.lo, 0.0, 0.0) && at(ab.hi, 6.0, 6.0));
  // The corner at (100, 0), ring edge 1.
  const g::Box2 bb = ops::detail::edge_box_uv(b, p, t::make_handle<t::EdgeTag>(17));
  CAD_CHECK(at(bb.lo, 94.0, 0.0) && at(bb.hi, 100.0, 6.0));
  // A line is its two ends, as before: the bottom side, ring edge 0.
  const g::Box2 lb = ops::detail::edge_box_uv(b, p, t::make_handle<t::EdgeTag>(16));
  CAD_CHECK(at(lb.lo, 6.0, 0.0) && at(lb.hi, 94.0, 0.0));
  // Face boxes: the corner's cylinder face (face 2 + 7) by its two arcs and its two verticals.
  const cad::math::Box3 cb = ops::detail::face_box(b, t::make_handle<t::FaceTag>(9));
  CAD_CHECK(at(cb.lo, 0.0, 0.0, 0.0) && at(cb.hi, 6.0, 6.0, 20.0));
  // The top face: the whole outline.
  const cad::math::Box3 tb = ops::detail::face_box(b, kTop);
  CAD_CHECK(at(tb.lo, 0.0, 0.0, 20.0) && at(tb.hi, 100.0, 60.0, 20.0));
}

CAD_TEST(on_another_plane) {
  // The plate on a plane facing +X whose frame origin is far from the world origin: the ring's
  // u runs along world Y from y = 100 and its v along world Z from z = -40.
  const g::Plane base{Point3{5.0, 100.0, -40.0}, Vec3{0.0, 1.0, 0.0}, Vec3{0.0, 0.0, 1.0}, Vec3{1.0, 0.0, 0.0}};
  const t::Body b = plate(base);
  CAD_REQUIRE(b.faces.size() == 10u);
  const g::Plane& p = b.planes[t::at(b, kTop).surface.index];
  // The boxes are in the face plane's own (u, v).
  const g::Box2 ab = ops::detail::edge_box_uv(b, p, t::make_handle<t::EdgeTag>(23));
  CAD_CHECK(at(ab.lo, 0.0, 0.0) && at(ab.hi, 6.0, 6.0));
  const cad::math::Box3 cb = ops::detail::face_box(b, t::make_handle<t::FaceTag>(9));
  CAD_CHECK(at(cb.lo, 5.0, 100.0, -40.0) && at(cb.hi, 25.0, 106.0, -34.0));
  CAD_CHECK(ops::check_recess(b, kTop, hole(10.0, 10.0), 5.0, kTol).error == E::none);
  CAD_CHECK(ops::check_recess(b, kTop, hole(90.0, 50.0), 19.0, kTol).error == E::none);
  CAD_CHECK(ops::check_recess(b, kTop, hole(4.5, 4.5, 0.5), 5.0, kTol).error == E::crosses_edge);
}

CAD_TEST(through_the_build) {
  cad::lang::SyntaxTree tree;
  std::vector<cad::lang::Diagnostic> d;
  const std::string src =
      "part \"plate\" {\n  units mm\n  setup top { access +Z }\n"
      "  op extrude \"body\" {\n    profile rect(center: (50, 30), size: (100, 60))\n    height 20\n    corner_radius 6\n  }\n"
      "  op hole \"m[1..4]\" {\n    setup top\n    type drilled\n    diameter 5\n    depth 10\n"
      "    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))\n  }\n}\n";
  CAD_REQUIRE(cad::lang::parse_file(cad::lang::tokenize(src), tree, d));
  const cad::model::BuildResult r = cad::model::build_part(tree, tree.root, kTol);
  CAD_REQUIRE(r.error == cad::model::BuildError::none);
  // 10 faces of the plate and 2 per hole.
  CAD_CHECK(r.state.names.size() == 18u && r.state.names[10] == "m[1].bore");
  CAD_CHECK(t::check_topology(r.state.body).empty());
}
