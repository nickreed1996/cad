// export_dxf_test.cpp — acceptance tests for T-193: dxf_export in cad/cli/export_dxf.hpp, the DXF bytes
// of one named face of a built part, or why there are none (docs/algorithms/dxf.md, "cad export").
//
// - the SPEC §0 bracket: cable_slot.floor, a hole floor, faces along X and Y — ok, the file is
//   dxf_text of dxf_face's entities with the comment "cad export: face NAME of PART, AXIS = LEVEL";
// - refusals, each with an empty text: no face with the name (exact match), a cylinder, an ellipse
//   edge (hand-made body), a dead face's name;
// - the same input gives the same bytes.
#include "cad/cli/export_dxf.hpp"
#include "cad_test.hpp"

#include <string>
#include <vector>

#include "cad/io/dxf.hpp"
#include "cad/io/dxf_face.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/build.hpp"
#include "cad/topo/body.hpp"

namespace cli = cad::cli;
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

std::size_t index_of(const std::vector<std::string>& names, const std::string& n) {
  for (std::size_t i = 0; i < names.size(); ++i) {
    if (names[i] == n) return i;
  }
  return names.size();
}

std::size_t count(const std::string& s, const std::string& what) {
  std::size_t c = 0;
  for (std::size_t p = s.find(what); p != std::string::npos; p = s.find(what, p + 1)) ++c;
  return c;
}

}  // namespace

CAD_TEST(faces_of_the_bracket) {
  const cad::model::BuildResult b = build_bracket();
  CAD_REQUIRE(b.error == cad::model::BuildError::none);
  const topo::Body& body = b.state.body;
  const std::vector<std::string>& names = b.state.names;

  const cli::DxfExport slot = cli::dxf_export(body, names, "cable_slot.floor", "bracket");
  CAD_CHECK(slot.ok && slot.error.empty());
  const io::DxfFace d = io::dxf_face(body, index_of(names, "cable_slot.floor"));
  CAD_CHECK(slot.text == io::dxf_text(d.entities, "cad export: face cable_slot.floor of bracket, z = 11"));
  CAD_CHECK(slot.text.rfind("999\ncad export: face cable_slot.floor of bracket, z = 11\n  0\nSECTION\n", 0) == 0);
  CAD_CHECK(count(slot.text, "\nARC\n") == 4 && count(slot.text, "\nLINE\n") == 4);
  CAD_CHECK(cli::dxf_export(body, names, "cable_slot.floor", "bracket").text == slot.text);

  const cli::DxfExport hole = cli::dxf_export(body, names, "mount[4].floor", "p");
  CAD_CHECK(hole.ok);
  CAD_CHECK(hole.text.rfind("999\ncad export: face mount[4].floor of p, z = 9\n", 0) == 0);
  CAD_CHECK(count(hole.text, "\nCIRCLE\n") == 1 && hole.text.find("\n 10\n90\n 20\n50\n") != std::string::npos);

  const cli::DxfExport side = cli::dxf_export(body, names, "stock.side[+X]", "bracket");
  CAD_CHECK(side.ok && side.text.rfind("999\ncad export: face stock.side[+X] of bracket, x = 100\n", 0) == 0);
  const cli::DxfExport yside = cli::dxf_export(body, names, "cable_slot.wall[+Y]", "bracket");
  CAD_CHECK(yside.ok && yside.text.rfind("999\ncad export: face cable_slot.wall[+Y] of bracket, y = 36\n", 0) == 0);
  const cli::DxfExport bottom = cli::dxf_export(body, names, "stock.bottom", "bracket");
  CAD_CHECK(bottom.ok && bottom.text.rfind("999\ncad export: face stock.bottom of bracket, z = 0\n", 0) == 0);
}

CAD_TEST(refusals) {
  const cad::model::BuildResult b = build_bracket();
  CAD_REQUIRE(b.error == cad::model::BuildError::none);
  const topo::Body& body = b.state.body;
  const std::vector<std::string>& names = b.state.names;

  cli::DxfExport r = cli::dxf_export(body, names, "nope", "bracket");
  CAD_CHECK(!r.ok && r.error == "no face named 'nope'" && r.text.empty());
  r = cli::dxf_export(body, names, "cable_slot", "bracket");  // a name is matched whole
  CAD_CHECK(!r.ok && r.error == "no face named 'cable_slot'");
  r = cli::dxf_export(body, names, "mount[1].bore", "bracket");
  CAD_CHECK(!r.ok && r.error == "face mount[1].bore is not a plane perpendicular to X, Y or Z" && r.text.empty());
  r = cli::dxf_export(body, names, "cable_slot.corner[-X+Y]", "bracket");
  CAD_CHECK(!r.ok && r.error == "face cable_slot.corner[-X+Y] is not a plane perpendicular to X, Y or Z");

  // A dead face keeps its name but is not exported.
  topo::Body dead = body;
  const std::size_t f = index_of(names, "cable_slot.floor");
  dead.faces[f].alive = false;
  r = cli::dxf_export(dead, names, "cable_slot.floor", "bracket");
  CAD_CHECK(!r.ok && r.error == "no face named 'cable_slot.floor'");

  // A plane face whose loop has an ellipse edge.
  topo::Body e;
  topo::Face face;
  face.surface = topo::add_surface(
      e, geom::Plane{cad::math::Point3{0, 0, 5}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}});
  const topo::FaceId fid = topo::add(e, face);
  topo::Vertex v;
  v.point = cad::math::Point3{2, 0, 5};
  const topo::VertexId v0 = topo::add(e, v);
  topo::Edge ed;
  ed.curve = topo::add_curve(
      e, geom::Ellipse{geom::Plane{cad::math::Point3{0, 0, 5}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, 2.0, 1.0});
  ed.v0 = v0;
  ed.v1 = v0;
  ed.t1 = 6.283185307179586;
  const topo::EdgeId eid = topo::add(e, ed);
  topo::Loop lp;
  lp.face = fid;
  const topo::LoopId lid = topo::add(e, lp);
  topo::Coedge c;
  c.edge = eid;
  c.loop = lid;
  const topo::CoedgeId cid = topo::add(e, c);
  topo::at(e, cid).next = cid;
  topo::at(e, cid).prev = cid;
  topo::at(e, lid).first = cid;
  topo::at(e, fid).first_loop = lid;
  const std::vector<std::string> enames{"oval.floor"};
  r = cli::dxf_export(e, enames, "oval.floor", "p");
  CAD_CHECK(!r.ok && r.error == "face oval.floor has an edge that is not a line or circle" && r.text.empty());
}
