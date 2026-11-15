// dxf_face_test.cpp — acceptance tests for T-192: dxf_face in cad/io/dxf_face.hpp, the 2D profile of
// one planar face as DXF entities (docs/algorithms/dxf.md, "Which faces", "2D coordinates",
// "Entities, in order").
//
// - the SPEC §0 bracket: the axis, the level and the exact entities of cable_slot.floor (lines and
//   CCW arcs that join up), top_face.floor (outer loop, four hole circles, the slot opening), a hole
//   floor (one circle), faces along X and Y (the (y, z) and (z, x) mappings), stock.bottom drawn
//   as seen from +Z; cylinders refused;
// - a hand-made body: a circle whose normal is −k (the arc's angles swapped so it still runs CCW), an
//   ellipse edge refused with no entities, a plane whose normal is not exactly along an axis refused,
//   a face on a cone refused, a loop of one isolated vertex skipped.
#include "cad/io/dxf_face.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <string>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/build.hpp"
#include "cad/topo/body.hpp"

namespace io = cad::io;
namespace topo = cad::topo;
namespace geom = cad::geom;

namespace {

const char* kBracket =
    "part \"bracket\" {\n  units mm\n  material \"6061-T6\"\n  process mill_3axis { stock block(100, 60, 20) }\n"
    "  setup top { access +Z }\n  op face_mill \"top_face\" {\n    setup top\n    depth 1\n  }\n"
    "  op pocket \"cable_slot\" {\n    setup top\n    profile rect(center: (50, 30), size: (40, 12))\n"
    "    depth 8\n    corner_radius 3\n  }\n"
    "  op hole \"mount[1..4]\" {\n    setup top\n    type tapped \"M5x0.8\"\n    depth 10\n"
    "    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))\n  }\n}\n";

cad::model::BuildResult build_bracket() {
  const std::vector<cad::lang::Token> tokens = cad::lang::tokenize(kBracket);
  cad::lang::SyntaxTree tree;
  std::vector<cad::lang::Diagnostic> diags;
  CAD_CHECK(cad::lang::parse_file(tokens, tree, diags));
  return cad::model::build_part(tree, tree.root, 1e-6);
}

std::size_t face_named(const cad::model::BuildResult& b, const std::string& name) {
  for (std::size_t i = 0; i < b.state.names.size(); ++i) {
    if (b.state.body.faces[i].alive && b.state.names[i] == name) return i;
  }
  return b.state.names.size();
}

bool same(double a, double b) { return !(a < b) && !(a > b); }

bool is_line(const io::DxfEntity& e, double x0, double y0, double x1, double y1) {
  return e.kind == io::DxfKind::line && same(e.x0, x0) && same(e.y0, y0) && same(e.x1, x1) &&
         same(e.y1, y1);
}

bool is_arc(const io::DxfEntity& e, double cx, double cy, double r, double a0, double a1) {
  return e.kind == io::DxfKind::arc && same(e.x0, cx) && same(e.y0, cy) && same(e.radius, r) &&
         same(e.start_deg, a0) && same(e.end_deg, a1);
}

bool is_circle(const io::DxfEntity& e, double cx, double cy, double r) {
  return e.kind == io::DxfKind::circle && same(e.x0, cx) && same(e.y0, cy) && same(e.radius, r);
}

// A body of one face on surface s, whose single loop chains the given edges forward (coedge i uses
// edge i, not reversed). Vertices are added by the caller through the edges' v0 and v1.
struct OneFace {
  topo::Body body;
  topo::FaceId face;
};

topo::VertexId vertex(topo::Body& b, double x, double y, double z) {
  topo::Vertex v;
  v.point = cad::math::Point3{x, y, z};
  return topo::add(b, v);
}

void close_loop(topo::Body& b, topo::FaceId f, const std::vector<topo::EdgeId>& edges) {
  topo::Loop lp;
  lp.face = f;
  const topo::LoopId l = topo::add(b, lp);
  std::vector<topo::CoedgeId> cs;
  for (const topo::EdgeId e : edges) {
    topo::Coedge c;
    c.edge = e;
    c.loop = l;
    cs.push_back(topo::add(b, c));
  }
  if (cs.empty()) return;
  for (std::size_t i = 0; i < cs.size(); ++i) {
    topo::at(b, cs[i]).next = cs[(i + 1) % cs.size()];
    topo::at(b, cs[i]).prev = cs[(i + cs.size() - 1) % cs.size()];
  }
  topo::at(b, l).first = cs[0];
  topo::at(b, f).first_loop = l;
}

topo::EdgeId edge(topo::Body& b, topo::CurveRef curve, topo::VertexId v0, topo::VertexId v1, double t0,
                  double t1) {
  topo::Edge e;
  e.curve = curve;
  e.v0 = v0;
  e.v1 = v1;
  e.t0 = t0;
  e.t1 = t1;
  return topo::add(b, e);
}

topo::FaceId plane_face(topo::Body& b, geom::Vec3 normal, geom::Vec3 x, geom::Vec3 y) {
  topo::Face f;
  f.surface = topo::add_surface(b, geom::Plane{cad::math::Point3{0.0, 0.0, 5.0}, x, y, normal});
  return topo::add(b, f);
}

}  // namespace

CAD_TEST(bracket_slot_floor) {
  const cad::model::BuildResult b = build_bracket();
  CAD_REQUIRE(b.error == cad::model::BuildError::none);
  const std::size_t f = face_named(b, "cable_slot.floor");
  CAD_REQUIRE(f < b.state.names.size());
  const io::DxfFace d = io::dxf_face(b.state.body, f);
  CAD_CHECK(d.error == io::DxfFaceError::none);
  CAD_CHECK(d.axis == 2);
  CAD_CHECK(same(d.level, 11.0));
  CAD_REQUIRE(d.entities.size() == 8);
  CAD_CHECK(is_arc(d.entities[0], 33, 27, 3, 180, 270));
  CAD_CHECK(is_line(d.entities[1], 33, 24, 67, 24));
  CAD_CHECK(is_arc(d.entities[2], 67, 27, 3, 270, 0));
  CAD_CHECK(is_line(d.entities[3], 70, 27, 70, 33));
  CAD_CHECK(is_arc(d.entities[4], 67, 33, 3, 0, 90));
  CAD_CHECK(is_line(d.entities[5], 67, 36, 33, 36));
  CAD_CHECK(is_arc(d.entities[6], 33, 33, 3, 90, 180));
  CAD_CHECK(is_line(d.entities[7], 30, 33, 30, 27));
}

CAD_TEST(bracket_top_face) {
  const cad::model::BuildResult b = build_bracket();
  CAD_REQUIRE(b.error == cad::model::BuildError::none);
  const io::DxfFace d = io::dxf_face(b.state.body, face_named(b, "top_face.floor"));
  CAD_CHECK(d.error == io::DxfFaceError::none);
  CAD_CHECK(d.axis == 2 && same(d.level, 19.0));
  CAD_REQUIRE(d.entities.size() == 16);
  CAD_CHECK(is_line(d.entities[0], 0, 60, 0, 0));
  CAD_CHECK(is_line(d.entities[1], 0, 0, 100, 0));
  CAD_CHECK(is_line(d.entities[2], 100, 0, 100, 60));
  CAD_CHECK(is_line(d.entities[3], 100, 60, 0, 60));
  CAD_CHECK(is_circle(d.entities[4], 90, 50, 2.1));
  CAD_CHECK(is_circle(d.entities[5], 10, 50, 2.1));
  CAD_CHECK(is_circle(d.entities[6], 90, 10, 2.1));
  CAD_CHECK(is_circle(d.entities[7], 10, 10, 2.1));
  CAD_CHECK(is_arc(d.entities[8], 33, 27, 3, 180, 270));
  CAD_CHECK(is_line(d.entities[9], 30, 27, 30, 33));
  CAD_CHECK(is_arc(d.entities[10], 33, 33, 3, 90, 180));
  CAD_CHECK(is_line(d.entities[11], 33, 36, 67, 36));
  CAD_CHECK(is_arc(d.entities[12], 67, 33, 3, 0, 90));
  CAD_CHECK(is_line(d.entities[13], 70, 33, 70, 27));
  CAD_CHECK(is_arc(d.entities[14], 67, 27, 3, 270, 0));
  CAD_CHECK(is_line(d.entities[15], 67, 24, 33, 24));
}

CAD_TEST(bracket_other_faces) {
  const cad::model::BuildResult b = build_bracket();
  CAD_REQUIRE(b.error == cad::model::BuildError::none);
  const topo::Body& body = b.state.body;

  const io::DxfFace hole = io::dxf_face(body, face_named(b, "mount[3].floor"));
  CAD_CHECK(hole.error == io::DxfFaceError::none && hole.axis == 2 && same(hole.level, 9.0));
  CAD_CHECK(hole.entities.size() == 1 && is_circle(hole.entities[0], 10, 50, 2.1));

  // −Z face: still drawn in (x, y) as seen from +Z.
  const io::DxfFace bottom = io::dxf_face(body, face_named(b, "stock.bottom"));
  CAD_CHECK(bottom.error == io::DxfFaceError::none && bottom.axis == 2 && same(bottom.level, 0.0));
  CAD_REQUIRE(bottom.entities.size() == 4);
  CAD_CHECK(is_line(bottom.entities[0], 0, 0, 0, 60));
  CAD_CHECK(is_line(bottom.entities[1], 0, 60, 100, 60));
  CAD_CHECK(is_line(bottom.entities[2], 100, 60, 100, 0));
  CAD_CHECK(is_line(bottom.entities[3], 100, 0, 0, 0));

  // Normal along X: (y, z).
  const io::DxfFace side = io::dxf_face(body, face_named(b, "stock.side[+X]"));
  CAD_CHECK(side.error == io::DxfFaceError::none && side.axis == 0 && same(side.level, 100.0));
  CAD_REQUIRE(side.entities.size() == 4);
  CAD_CHECK(is_line(side.entities[0], 0, 19, 0, 0));
  CAD_CHECK(is_line(side.entities[1], 0, 0, 60, 0));
  const io::DxfFace wall = io::dxf_face(body, face_named(b, "cable_slot.wall[+X]"));
  CAD_CHECK(wall.error == io::DxfFaceError::none && wall.axis == 0 && same(wall.level, 70.0));
  CAD_CHECK(wall.entities.size() == 4 && is_line(wall.entities[0], 33, 11, 27, 11));

  // Normal along Y: (z, x).
  const io::DxfFace yside = io::dxf_face(body, face_named(b, "stock.side[-Y]"));
  CAD_CHECK(yside.error == io::DxfFaceError::none && yside.axis == 1 && same(yside.level, 0.0));
  CAD_REQUIRE(yside.entities.size() == 4);
  CAD_CHECK(is_line(yside.entities[0], 19, 0, 0, 0));
  CAD_CHECK(is_line(yside.entities[1], 0, 0, 0, 100));
  const io::DxfFace ywall = io::dxf_face(body, face_named(b, "cable_slot.wall[+Y]"));
  CAD_CHECK(ywall.error == io::DxfFaceError::none && ywall.axis == 1 && same(ywall.level, 36.0));
  CAD_CHECK(ywall.entities.size() == 4 && is_line(ywall.entities[1], 11, 67, 19, 67));

  // Cylinders.
  const io::DxfFace corner = io::dxf_face(body, face_named(b, "cable_slot.corner[+X+Y]"));
  CAD_CHECK(corner.error == io::DxfFaceError::surface && corner.entities.empty());
  CAD_CHECK(io::dxf_face(body, face_named(b, "mount[2].bore")).error == io::DxfFaceError::surface);
}

CAD_TEST(hand_made_bodies) {
  const double pi = 3.14159265358979323846;
  // Face on z = 5 (normal +Z): a half circle on a circle whose normal is −Z, from (1, 0) through
  // (0, −1) to (−1, 0), closed by a line back to (1, 0). As a CCW DXF arc: 180 → 0.
  {
    topo::Body b;
    const topo::FaceId f = plane_face(b, {0, 0, 1}, {1, 0, 0}, {0, 1, 0});
    const topo::VertexId v0 = vertex(b, 1, 0, 5);
    const topo::VertexId v1 = vertex(b, -1, 0, 5);
    const topo::CurveRef c = topo::add_curve(
        b, geom::Circle{geom::Plane{cad::math::Point3{0, 0, 5}, {1, 0, 0}, {0, -1, 0}, {0, 0, -1}}, 1.0});
    const topo::CurveRef l = topo::add_curve(b, geom::Line{cad::math::Point3{-1, 0, 5}, {1, 0, 0}});
    const topo::EdgeId arc = edge(b, c, v0, v1, 0.0, pi);
    const topo::EdgeId back = edge(b, l, v1, v0, 0.0, 2.0);
    close_loop(b, f, {arc, back});
    // A loop with no coedges (an isolated vertex), chained first, is skipped.
    topo::Loop iso;
    iso.face = f;
    iso.vertex = vertex(b, 0, 0, 5);
    iso.next = topo::at(b, f).first_loop;
    const topo::LoopId il = topo::add(b, iso);
    topo::at(b, f).first_loop = il;
    const io::DxfFace d = io::dxf_face(b, f.index);
    CAD_CHECK(d.error == io::DxfFaceError::none && d.axis == 2 && same(d.level, 5.0));
    CAD_REQUIRE(d.entities.size() == 2);
    CAD_CHECK(is_arc(d.entities[0], 0, 0, 1, 180, 0));
    CAD_CHECK(is_line(d.entities[1], -1, 0, 1, 0));

    // The arc used reversed by the loop: the DXF arc does not change.
    topo::at(b, topo::at(b, iso.next).first).reversed = true;
    const io::DxfFace r = io::dxf_face(b, f.index);
    CAD_CHECK(r.entities.size() == 2 && is_arc(r.entities[0], 0, 0, 1, 180, 0));
  }
  // The same half circle on a circle whose normal is +Z (from (1, 0) through (0, 1) to (−1, 0)): 0 → 180.
  {
    topo::Body b;
    const topo::FaceId f = plane_face(b, {0, 0, -1}, {1, 0, 0}, {0, -1, 0});
    const topo::VertexId v0 = vertex(b, 1, 0, 5);
    const topo::VertexId v1 = vertex(b, -1, 0, 5);
    const topo::CurveRef c = topo::add_curve(
        b, geom::Circle{geom::Plane{cad::math::Point3{0, 0, 5}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, 1.0});
    const topo::CurveRef l = topo::add_curve(b, geom::Line{cad::math::Point3{-1, 0, 5}, {1, 0, 0}});
    close_loop(b, f, {edge(b, c, v0, v1, 0.0, pi), edge(b, l, v1, v0, 0.0, 2.0)});
    const io::DxfFace d = io::dxf_face(b, f.index);
    CAD_CHECK(d.error == io::DxfFaceError::none && d.axis == 2);
    CAD_CHECK(d.entities.size() == 2 && is_arc(d.entities[0], 0, 0, 1, 0, 180));
  }
  // An ellipse edge after a line: refused, no entities.
  {
    topo::Body b;
    const topo::FaceId f = plane_face(b, {0, 0, 1}, {1, 0, 0}, {0, 1, 0});
    const topo::VertexId v0 = vertex(b, 2, 0, 5);
    const topo::VertexId v1 = vertex(b, -2, 0, 5);
    const topo::CurveRef l = topo::add_curve(b, geom::Line{cad::math::Point3{-2, 0, 5}, {1, 0, 0}});
    const topo::CurveRef e = topo::add_curve(
        b, geom::Ellipse{geom::Plane{cad::math::Point3{0, 0, 5}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, 2.0, 1.0});
    close_loop(b, f, {edge(b, l, v1, v0, 0.0, 4.0), edge(b, e, v0, v1, 0.0, pi)});
    const io::DxfFace d = io::dxf_face(b, f.index);
    CAD_CHECK(d.error == io::DxfFaceError::curve && d.entities.empty());
  }
  // A normal not exactly along an axis, and a face on a cone: refused.
  {
    topo::Body b;
    const topo::FaceId f = plane_face(b, {0, 1e-300, 1}, {1, 0, 0}, {0, 1, 0});
    const topo::VertexId v0 = vertex(b, 0, 0, 5);
    const topo::VertexId v1 = vertex(b, 1, 0, 5);
    const topo::CurveRef l = topo::add_curve(b, geom::Line{cad::math::Point3{0, 0, 5}, {1, 0, 0}});
    close_loop(b, f, {edge(b, l, v0, v1, 0.0, 1.0), edge(b, l, v1, v0, 0.0, 1.0)});
    const io::DxfFace d = io::dxf_face(b, f.index);
    CAD_CHECK(d.error == io::DxfFaceError::surface && d.entities.empty());
    const topo::FaceId g = plane_face(b, {1, 1, 0}, {0, 0, 1}, {0, 1, 0});
    CAD_CHECK(io::dxf_face(b, g.index).error == io::DxfFaceError::surface);
    topo::Face cone;
    cone.surface = topo::add_surface(b, geom::Cone{});
    const topo::FaceId h = topo::add(b, cone);
    CAD_CHECK(io::dxf_face(b, h.index).error == io::DxfFaceError::surface);
  }
}
