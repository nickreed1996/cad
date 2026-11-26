// edge_break_straight_test.cpp — acceptance tests for T-323: `op edge_break` on a straight edge between
// two plane faces (cad/model/run_edge_break.hpp, cad/model/build_report.hpp; D-027, D-030).
//
// - the long edge of a plate: a new last face named <op>.chamfer, a valid body with the exact volume;
//   either order of the two faces; a setup that looks at either of the two faces;
// - several edges one after the other, a round rim among them, and an edge of an earlier chamfer;
// - a prism whose sides are not square to each other;
// - the wrong side, at the setup statement; a hole in the way, at the edge statement;
// - what the cut refuses, at the statement that is wrong: the size, or the edge;
// - a refusal leaves the part as it was; the two new error values and their names.
#include "cad/model/run_edge_break.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <cmath>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/expr_format.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/build.hpp"
#include "cad/model/build_report.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"
#include "cad/topo/volume.hpp"

namespace l = cad::lang;
namespace m = cad::model;
namespace t = cad::topo;
using E = m::EdgeBreakError;

namespace {

struct Built {
  l::SyntaxTree tree;
  m::BuildResult r;
  bool parsed = false;
};

Built build(const std::string& src) {
  Built b;
  std::vector<l::Diagnostic> d;
  b.parsed = l::parse_file(l::tokenize(src), b.tree, d) && !b.tree.statements.empty();
  if (b.parsed) b.r = m::build_part(b.tree, b.tree.root, 1e-6);
  return b;
}

bool ok(const Built& b) {
  return b.parsed && b.r.error == m::BuildError::none && b.r.state.names.size() == b.r.state.body.faces.size() &&
         t::check_topology(b.r.state.body).empty() && t::check_geometry(b.r.state.body).empty();
}

// Op number `op` failed with RunError::op and this word, at a statement with this keyword.
bool refused(const Built& b, std::size_t op, E e, std::string_view keyword) {
  return b.parsed && b.r.error == m::BuildError::op && b.r.op == op && b.r.run.error == m::RunError::op &&
         b.r.run.op_error == static_cast<std::uint8_t>(e) && b.tree.statements[b.r.run.stmt].keyword == keyword;
}

double volume(const Built& b) {
  const std::optional<double> v = t::polyhedron_volume(b.r.state.body);
  return v ? *v : -1.0;
}
bool near(double a, double b) { return std::fabs(a - b) <= 1e-6; }

std::size_t live_faces(const Built& b) {
  std::size_t n = 0;
  for (const t::Face& f : b.r.state.body.faces) n += f.alive ? 1u : 0u;
  return n;
}

// A block 100 x 60 x 20 with four setups; `rest` follows.
std::string block(std::string_view rest) {
  return "part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n"
         "  setup top { access +Z }\n  setup under { access -Z }\n  setup front { access -Y }\n  setup right { access +X }\n" +
         std::string(rest) + "}\n";
}

// One edge_break: setup, edge, size.
std::string eb(std::string_view name, std::string_view setup, std::string_view edge, std::string_view size) {
  return "  op edge_break \"" + std::string(name) + "\" {\n    setup " + std::string(setup) + "\n    edge " +
         std::string(edge) + "\n    size " + std::string(size) + "\n  }\n";
}

// A hole `diameter` across, 10 deep, in the top at (30, y).
std::string hole(std::string_view diameter, std::string_view y) {
  return "  op hole \"m\" {\n    setup top\n    type drilled\n    diameter " + std::string(diameter) +
         "\n    depth 10\n    pattern grid(origin: (30, " + std::string(y) + "), pitch: (1, 1), count: (1, 1))\n  }\n";
}

const char* const kPocket =
    "  op pocket \"pk\" {\n    setup top\n    profile rect(center: (50, 30), size: (40, 20))\n    corner_radius 3\n    depth 5\n  }\n";

}  // namespace

CAD_TEST(the_long_edge_of_a_block) {
  {
    const Built b = build(block(eb("c", "top", "stock.top & stock.side[-Y]", "2")));
    CAD_REQUIRE(ok(b));
    CAD_CHECK(b.r.state.names.size() == 7u && b.r.state.names.back() == "c.chamfer" && live_faces(b) == 7u);
    CAD_CHECK(b.r.state.names[0] == "stock.top" || b.r.state.names[1] == "stock.top");   // the old names stay
    CAD_CHECK(near(volume(b), 120000.0 - 0.5 * 2.0 * 2.0 * 100.0));
    const t::Face& f = b.r.state.body.faces.back();
    CAD_REQUIRE(f.surface.kind == t::SurfaceKind::plane);
    const cad::math::Vec3 n = b.r.state.body.planes[f.surface.index].normal;
    CAD_CHECK(!f.reversed && near(n.x, 0.0) && near(n.y, -std::sqrt(0.5)) && near(n.z, std::sqrt(0.5)));
  }
  {  // the two faces the other way round; the size with a unit
    const Built b = build(block(eb("c", "top", "stock.side[-Y] & stock.top", "0.2cm")));
    CAD_REQUIRE(ok(b));
    CAD_CHECK(b.r.state.names.back() == "c.chamfer" && near(volume(b), 120000.0 - 200.0));
  }
  {  // a setup that looks at the other of the two faces
    const Built b = build(block(eb("c", "front", "stock.top & stock.side[-Y]", "2")));
    CAD_REQUIRE(ok(b));
    CAD_CHECK(b.r.state.names.back() == "c.chamfer" && near(volume(b), 120000.0 - 200.0));
  }
  {  // an upright edge, from the front or from the right; a size given by a parameter
    const Built b = build(block("  param s = 3\n" + eb("c", "front", "stock.side[-Y] & stock.side[+X]", "s")));
    CAD_REQUIRE(ok(b));
    CAD_CHECK(near(volume(b), 120000.0 - 0.5 * 9.0 * 20.0));
    const Built c = build(block(eb("c", "right", "stock.side[-Y] & stock.side[+X]", "3")));
    CAD_REQUIRE(ok(c));
    CAD_CHECK(near(volume(c), 120000.0 - 0.5 * 9.0 * 20.0));
  }
}

CAD_TEST(several_edges) {
  {  // two long edges of the top, then an upright edge that ends on the first chamfer
    const Built b = build(block(eb("c1", "top", "stock.top & stock.side[-Y]", "2") +
                                eb("c2", "top", "stock.top & stock.side[+Y]", "2") +
                                eb("c3", "front", "stock.side[-Y] & stock.side[+X]", "1")));
    CAD_REQUIRE(ok(b));
    CAD_CHECK(b.r.state.names.size() == 9u && b.r.state.names[6] == "c1.chamfer" && b.r.state.names[7] == "c2.chamfer" &&
              b.r.state.names[8] == "c3.chamfer");
    // c3 runs from z = 0 up to the first chamfer, whose plane is z = 18 + y: the triangle x' + y < 1
    // under it has the volume 1/2 * (18 + 1/3).
    CAD_CHECK(near(volume(b), 120000.0 - 400.0 - 0.5 * (18.0 + 1.0 / 3.0)));
  }
  {  // a straight edge and a round rim in one part, in either order
    const Built b = build(block(hole("10", "30") + eb("c", "top", "stock.top & stock.side[-Y]", "2") +
                                eb("d", "top", "m.bore & stock.top", "0.5")));
    CAD_REQUIRE(ok(b));
    CAD_CHECK(b.r.state.names.size() == 10u && b.r.state.names[8] == "c.chamfer" && b.r.state.names[9] == "m.bore");
    const Built c = build(block(hole("10", "30") + eb("d", "top", "m.bore & stock.top", "0.5") +
                                eb("c", "top", "stock.top & stock.side[-Y]", "2")));
    CAD_REQUIRE(ok(c));
    CAD_CHECK(c.r.state.names.size() == 10u && c.r.state.names[8] == "m.bore" && c.r.state.names[9] == "c.chamfer");
  }
  {  // an edge of an earlier chamfer is an edge like any other: a name & a name
    const Built b = build(block(eb("c1", "top", "stock.top & stock.side[-Y]", "4") +
                                eb("c2", "top", "c1.chamfer & stock.top", "1")));
    CAD_REQUIRE(ok(b));
    CAD_CHECK(b.r.state.names.size() == 8u && b.r.state.names[7] == "c2.chamfer" && volume(b) < 120000.0 - 800.0);
    // ... but no setup of the four looks at a face of the edge between the chamfer and the front.
    const Built c = build(block(eb("c1", "top", "stock.top & stock.side[-Y]", "4") +
                                eb("c2", "top", "c1.chamfer & stock.side[-Y]", "1")));
    CAD_CHECK(refused(c, 1, E::wrong_side, "setup"));
  }
}

CAD_TEST(sides_not_square_to_each_other) {
  // A right triangle (legs 40 along X and 30 along Y), 50 tall. side[1] is the leg along X (facing
  // -Y), side[2] the slanted side, side[3] the leg along Y (facing -X).
  const std::string tri =
      "part \"t\" {\n  units mm\n  op extrude \"body\" {\n    profile polygon((0, 0), (40, 0), (0, 30))\n    height 50\n  }\n"
      "  setup front { access -Y }\n  setup left { access -X }\n  setup top { access +Z }\n";
  {  // the sharp corner at (40, 0): the faces meet at the angle whose sine is 0.6
    const Built b = build(tri + eb("c", "front", "body.side[1] & body.side[2]", "2") + "}\n");
    CAD_REQUIRE(ok(b));
    CAD_CHECK(b.r.state.names.size() == 6u && b.r.state.names.back() == "c.chamfer");
    CAD_CHECK(near(volume(b), 30000.0 - 0.5 * 4.0 * 0.6 * 50.0));
  }
  {  // the right angle, from either side
    const Built b = build(tri + eb("c", "left", "body.side[1] & body.side[3]", "3") + "}\n");
    CAD_REQUIRE(ok(b));
    CAD_CHECK(near(volume(b), 30000.0 - 0.5 * 9.0 * 50.0));
  }
  {  // the third upright edge: only the setup that looks at the leg will do, the slanted side has none
    const Built b = build(tri + eb("c", "left", "body.side[2] & body.side[3]", "2") + "}\n");
    CAD_REQUIRE(ok(b));
    const Built c = build(tri + eb("c", "front", "body.side[2] & body.side[3]", "2") + "}\n");
    CAD_CHECK(refused(c, 1, E::wrong_side, "setup"));
    const Built d = build(tri + eb("c", "top", "body.side[2] & body.side[3]", "2") + "}\n");
    CAD_CHECK(refused(d, 1, E::wrong_side, "setup"));
  }
  {  // a setback that uses up the shorter leg (30): too big
    const Built b = build(tri + eb("c", "left", "body.side[1] & body.side[3]", "29.9") + "}\n");
    CAD_CHECK(ok(b));
    const Built c = build(tri + eb("c", "left", "body.side[1] & body.side[3]", "30") + "}\n");
    CAD_CHECK(refused(c, 1, E::too_big, "size"));
  }
}

CAD_TEST(the_wrong_side_and_a_neighbour_in_the_way) {
  {  // the setup must look at one of the two faces
    for (const char* setup : {"under", "right"}) {
      const Built b = build(block(eb("c", setup, "stock.top & stock.side[-Y]", "2")));
      CAD_CHECK(refused(b, 0, E::wrong_side, "setup"));
      CAD_CHECK(b.tree.statements[b.r.run.stmt].line == 9u && m::build_message(b.tree, b.r) == "op \"c\": op: wrong_side");
    }
  }
  {  // a hole 6 across at (30, 6): its rim is 3 from the edge
    const Built b = build(block(hole("6", "6") + eb("c", "top", "stock.top & stock.side[-Y]", "2.9")));
    CAD_CHECK(ok(b) && b.r.state.names.size() == 9u);
    const Built c = build(block(hole("6", "6") + eb("c", "top", "stock.top & stock.side[-Y]", "3")));
    CAD_CHECK(refused(c, 1, E::blocked, "edge"));
    CAD_REQUIRE(c.parsed);
    CAD_CHECK(l::format_expr(c.tree.exprs, c.r.run.expr) == "stock.top & stock.side[-Y]");
    CAD_CHECK(m::build_message(c.tree, c.r) == "op \"c\": op: blocked");
    // The other long edge of the top is 51 from the hole.
    const Built d = build(block(hole("6", "6") + eb("c", "top", "stock.top & stock.side[+Y]", "10")));
    CAD_CHECK(ok(d));
  }
  {  // the wrong side is said before the neighbour in the way
    const Built b = build(block(hole("6", "6") + eb("c", "under", "stock.top & stock.side[-Y]", "3")));
    CAD_CHECK(refused(b, 1, E::wrong_side, "setup"));
  }
}

CAD_TEST(what_the_cut_refuses) {
  {  // too big, and a size no larger than the tolerance: at the size statement, with its expression
    const Built b = build(block(eb("c", "top", "stock.top & stock.side[-Y]", "20")));
    CAD_CHECK(refused(b, 0, E::too_big, "size"));
    CAD_REQUIRE(b.parsed);
    CAD_CHECK(l::format_expr(b.tree.exprs, b.r.run.expr) == "20" && m::build_message(b.tree, b.r) == "op \"c\": op: too_big");
    const Built c = build(block(eb("c", "top", "stock.top & stock.side[-Y]", "0.000001")));
    CAD_CHECK(refused(c, 0, E::bad_size, "size"));
    // The size is judged before the side: a setup that does not look at the edge changes nothing.
    const Built d = build(block(eb("c", "under", "stock.top & stock.side[-Y]", "20")));
    CAD_CHECK(refused(d, 0, E::too_big, "size"));
  }
  {  // an inside corner: the floor of a pocket and its wall
    const Built b = build(block(std::string(kPocket) + eb("c", "top", "pk.floor & pk.wall[+X]", "1")));
    CAD_CHECK(refused(b, 1, E::concave, "edge"));
    CAD_REQUIRE(b.parsed);
    CAD_CHECK(l::format_expr(b.tree.exprs, b.r.run.expr) == "pk.floor & pk.wall[+X]");
    CAD_CHECK(m::build_message(b.tree, b.r) == "op \"c\": op: concave");
  }
  {  // the rim of a pocket's wall: its ends run into the corner arcs
    const Built b = build(block(std::string(kPocket) + eb("c", "top", "pk.wall[+X] & stock.top", "1")));
    CAD_CHECK(refused(b, 1, E::bad_corner, "edge"));
    CAD_CHECK(m::build_message(b.tree, b.r) == "op \"c\": op: bad_corner");
  }
  {  // a straight edge with a cylinder on one side: a pocket's wall and its corner
    const Built b = build(block(std::string(kPocket) + eb("c", "top", "pk.wall[+X] & pk.corner[+X+Y]", "1")));
    CAD_CHECK(refused(b, 1, E::not_planes, "edge"));
    CAD_CHECK(m::build_message(b.tree, b.r) == "op \"c\": op: not_planes");
  }
  {  // a refusal leaves the part as it was: the pocket's 16 faces and their names
    const Built whole = build(block(kPocket));
    CAD_REQUIRE(ok(whole));
    for (const char* edge : {"pk.floor & pk.wall[+X]", "pk.wall[+X] & stock.top", "pk.wall[+X] & pk.corner[+X+Y]"}) {
      const Built b = build(block(std::string(kPocket) + eb("c", "top", edge, "1")));
      CAD_REQUIRE(b.parsed && b.r.error == m::BuildError::op);
      CAD_CHECK(b.r.state.names == whole.r.state.names && b.r.state.body.faces.size() == whole.r.state.body.faces.size() &&
                b.r.state.body.edges.size() == whole.r.state.body.edges.size() &&
                b.r.state.body.vertices.size() == whole.r.state.body.vertices.size());
    }
    const Built plain = build(block(hole("6", "6")));
    CAD_REQUIRE(ok(plain));
    for (const char* setup : {"top", "under"}) {   // blocked, and the wrong side
      const Built b = build(block(hole("6", "6") + eb("c", setup, "stock.top & stock.side[-Y]", "3")));
      CAD_REQUIRE(b.parsed && b.r.error == m::BuildError::op);
      CAD_CHECK(b.r.state.names == plain.r.state.names && b.r.state.body.faces.size() == plain.r.state.body.faces.size() &&
                b.r.state.body.edges.size() == plain.r.state.body.edges.size() &&
                b.r.state.body.vertices.size() == plain.r.state.body.vertices.size() &&
                t::check_topology(b.r.state.body).empty() && t::check_geometry(b.r.state.body).empty());
    }
  }
}

CAD_TEST(the_new_values_and_names) {
  CAD_CHECK(static_cast<int>(E::blocked) == 13 && static_cast<int>(E::not_planes) == 14 && static_cast<int>(E::bad_corner) == 15);
  CAD_CHECK(m::detail::edge_break_error_name(14) == "not_planes" && m::detail::edge_break_error_name(15) == "bad_corner");
  CAD_CHECK(m::detail::edge_break_error_name(16) == "unknown" && m::detail::edge_break_error_name(13) == "blocked" &&
            m::detail::edge_break_error_name(6) == "bad_edge");
}
