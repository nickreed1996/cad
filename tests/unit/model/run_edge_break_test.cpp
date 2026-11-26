// run_edge_break_test.cpp — acceptance tests for T-313: the runner of `op edge_break`
// (cad/model/run_edge_break.hpp; D-027).
//
// The build does not call the runner yet, so the tests run a part's ops themselves: every op with
// run_op, an edge_break with run_edge_break.
//
// - the mouth of a hole: the wall's face becomes <op>.chamfer, a cone where the statements say, and
//   the wall is a new last face with its old name; either order of the two faces;
// - a shaft: the rim of its end, of its shoulder, and of its other end from the other side; a size
//   given by a parameter;
// - a hole in a shaft's end, and the end's rim outside it;
// - what is read, in order: a patterned name, the setup, the edge statement, the size;
// - what the reference refuses, at the edge statement with the expression that is wrong;
// - what the cut refuses, at the statement that is wrong: the edge, or the size;
// - the wrong side, at the setup statement; a neighbour in the way, at the edge statement;
// - a refusal leaves the part as it was.
#include "cad/model/run_edge_break.hpp"
#include "cad_test.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "cad/geom/cone.hpp"
#include "cad/geom/cylinder.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/build.hpp"
#include "cad/model/op_args.hpp"
#include "cad/model/op_list.hpp"
#include "cad/model/params.hpp"
#include "cad/model/process.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/model/setups.hpp"
#include "cad/model/units.hpp"
#include "cad/ops/stock.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"

namespace l = cad::lang;
namespace m = cad::model;
using Names = std::vector<std::string>;
using E = m::EdgeBreakError;

namespace {

struct Built {
  l::SyntaxTree tree;
  m::PartState state;     // after the last op that ran
  m::PartState before;    // before the op that failed (or the last op)
  m::RunResult run;       // of the op that failed; none when every op ran
  std::size_t op = 0;     // the index of the op that failed
  bool parsed = false;
};

// What build_part does, with run_edge_break for an edge_break.
Built build(const std::string& src) {
  Built b;
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(src), b.tree, d) || b.tree.statements.empty()) return b;
  const m::FileUnits u = m::file_units(b.tree, b.tree.root);
  const m::ParamsResult p = m::collect_params(b.tree, b.tree.root);
  const m::ProcessResult pr = m::read_process(b.tree, b.tree.root, p.params, u.factor);
  const m::SetupsResult su = m::collect_setups(b.tree, b.tree.root);
  const m::OpsResult os = m::collect_ops(b.tree, b.tree.root);
  if (u.error != m::UnitsError::none || p.error != m::ParamError::none || pr.error != m::ProcessError::none ||
      su.error != m::SetupsError::none || os.error != m::OpsError::none)
    return b;
  if (pr.present) b.state = m::stock_state(std::move(cad::ops::make_stock(pr.size, 1e-6).body));
  const m::OpContext ctx{&b.tree, p.params, u.factor, su.setups, 1e-6};
  b.parsed = true;
  for (std::size_t i = 0; i < os.ops.size(); ++i) {
    b.before = b.state;
    b.run = os.ops[i].kind == m::OpKind::edge_break ? m::run_edge_break(b.state, ctx, os.ops[i])
                                                    : m::run_op(b.state, ctx, os.ops[i]);
    if (b.run.error != m::RunError::none) {
      b.op = i;
      return b;
    }
  }
  return b;
}

bool ok(const Built& b) {
  return b.parsed && b.run.error == m::RunError::none && b.state.names.size() == b.state.body.faces.size() &&
         cad::topo::check_topology(b.state.body).empty() && cad::topo::check_geometry(b.state.body).empty();
}

// The op failed with RunError::op and this word, and the part is as it was before the op.
bool refused(const Built& b, E e) {
  return b.parsed && b.run.error == m::RunError::op && b.run.op_error == static_cast<std::uint8_t>(e) &&
         b.state.names == b.before.names && b.state.body.faces.size() == b.before.body.faces.size() &&
         b.state.body.edges.size() == b.before.body.edges.size() &&
         b.state.body.vertices.size() == b.before.body.vertices.size() && cad::topo::check_topology(b.state.body).empty() &&
         cad::topo::check_geometry(b.state.body).empty();
}

// A plate 100 x 60 x 20 with a hole 10 across and 12 deep at (50, 30); `rest` starts at line 12.
std::string plate(std::string_view rest) {
  return "part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n  setup top { access +Z }\n"
         "  setup under { access -Z }\n"
         "  op hole \"m\" {\n    setup top\n    type drilled\n    diameter 10\n    depth 12\n"
         "    pattern grid(origin: (50, 30), pitch: (1, 1), count: (1, 1))\n  }\n" + std::string(rest) + "}\n";
}

// A shaft along Z: radius 10 from 0 to 20, radius 6 from 20 to 50; `rest` starts at line 9.
std::string shaft(std::string_view rest) {
  return "part \"s\" {\n  units mm\n"
         "  op revolve \"shaft\" {\n    axis Z\n    profile polygon((0, 0), (10, 0), (10, 20), (6, 20), (6, 50), (0, 50))\n  }\n"
         "  setup tip { access +Z }\n  setup tail { access -Z }\n" + std::string(rest) + "}\n";
}

// One edge_break on three lines after its opening line: setup, edge, size.
std::string eb(std::string_view name, std::string_view setup, std::string_view edge, std::string_view size) {
  return "  op edge_break \"" + std::string(name) + "\" {\n    setup " + std::string(setup) + "\n    edge " +
         std::string(edge) + "\n    size " + std::string(size) + "\n  }\n";
}

bool near(double a, double b) { return std::fabs(a - b) < 1e-9; }

std::size_t face_of(const m::PartState& s, std::string_view name) {
  return static_cast<std::size_t>(std::find(s.names.begin(), s.names.end(), name) - s.names.begin());
}

// Face `name` is a 45 degree cone whose narrow end is at height z on the Z axis through (x, y), of
// radius r there, opening along +Z (up) or -Z.
bool cone(const m::PartState& s, std::string_view name, double x, double y, double z, double r, bool up) {
  const std::size_t f = face_of(s, name);
  if (f >= s.body.faces.size()) return false;
  const cad::topo::SurfaceRef ref = s.body.faces[f].surface;
  if (ref.kind != cad::topo::SurfaceKind::cone) return false;
  const cad::geom::Cone& c = s.body.cones[ref.index];
  return near(c.frame.origin.x, x) && near(c.frame.origin.y, y) && near(c.frame.origin.z, z) && near(c.radius, r) &&
         near(c.half_angle, std::numbers::pi / 4) && near(c.frame.normal.z, up ? 1.0 : -1.0);
}

// Face `name` is a cylinder of radius r.
bool cylinder(const m::PartState& s, std::string_view name, double r) {
  const std::size_t f = face_of(s, name);
  if (f >= s.body.faces.size()) return false;
  const cad::topo::SurfaceRef ref = s.body.faces[f].surface;
  return ref.kind == cad::topo::SurfaceKind::cylinder && near(s.body.cylinders[ref.index].radius, r);
}

const l::Statement& at_stmt(const Built& b) { return b.tree.statements[b.run.stmt]; }

// The text of the expression the failure points at.
std::string at_expr(const Built& b) { return l::format_expr(b.tree.exprs, b.run.expr); }

}  // namespace

CAD_TEST(the_mouth_of_a_hole) {
  const Names want{"stock.top", "stock.bottom", "stock.side[-Y]", "stock.side[+X]", "stock.side[+Y]", "stock.side[-X]",
                   "deburr.chamfer", "m.floor", "m.bore"};
  for (const char* edge : {"m.bore & stock.top", "stock.top & m.bore"}) {
    const Built b = build(plate(eb("deburr", "top", edge, "0.5")));
    CAD_REQUIRE(ok(b));
    CAD_CHECK(b.state.names == want);
    // The cone's narrow end is 0.5 below the top, with the hole's radius; it opens upward.
    CAD_CHECK(cone(b.state, "deburr.chamfer", 50, 30, 19.5, 5, true));
    CAD_CHECK(cylinder(b.state, "m.bore", 5));
    CAD_CHECK(b.state.body.faces[6].reversed && b.state.body.faces[8].reversed);
  }
  {  // the hole alone has 8 faces: bore at 6, floor at 7
    const Built b = build(plate(""));
    CAD_REQUIRE(ok(b));
    CAD_CHECK(b.state.names.size() == 8u && b.state.names[6] == "m.bore" && b.state.names[7] == "m.floor");
  }
}

CAD_TEST(a_shaft) {
  {  // the end's rim, the shoulder's rim, and the other end from the other side
    const Built b = build(shaft(eb("c1", "tip", "shaft.end & shaft.side[2]", "1") +
                                eb("c2", "tip", "shaft.side[1] & shaft.shoulder[1]", "2") +
                                eb("c3", "tail", "shaft.start & shaft.side[1]", "1.5")));
    CAD_REQUIRE(ok(b));
    CAD_CHECK(b.state.names == Names({"c2.chamfer", "shaft.start", "shaft.shoulder[1]", "c1.chamfer", "shaft.end",
                                      "shaft.side[2]", "c3.chamfer", "shaft.side[1]"}));
    // A boss's cone has its narrow end at the rim and opens back into the part.
    CAD_CHECK(cone(b.state, "c1.chamfer", 0, 0, 50, 5, false));
    CAD_CHECK(cone(b.state, "c2.chamfer", 0, 0, 20, 8, false));
    CAD_CHECK(cone(b.state, "c3.chamfer", 0, 0, 0, 8.5, true));
    CAD_CHECK(cylinder(b.state, "shaft.side[1]", 10) && cylinder(b.state, "shaft.side[2]", 6));
    CAD_CHECK(!b.state.body.faces[0].reversed && !b.state.body.faces[7].reversed);
  }
  {  // one chamfer: the wall's old face is the cone, the wall is the new last face
    const Built b = build(shaft(eb("c1", "tip", "shaft.side[2] & shaft.end", "1")));
    CAD_REQUIRE(ok(b));
    CAD_CHECK(b.state.names ==
              Names({"shaft.side[1]", "shaft.start", "shaft.shoulder[1]", "c1.chamfer", "shaft.end", "shaft.side[2]"}));
  }
  {  // the size is a length: a parameter, and a unit of its own
    const Built b = build("part \"s\" {\n  units mm\n  param c = 1.5\n"
                          "  op revolve \"shaft\" {\n    axis Z\n    profile polygon((0, 0), (10, 0), (10, 20), (0, 20))\n  }\n"
                          "  setup tip { access +Z }\n  setup tail { access -Z }\n" +
                          eb("a", "tip", "shaft.end & shaft.side[1]", "c * 2") +
                          eb("b", "tail", "shaft.side[1] & shaft.start", "0.1in") + "}\n");
    CAD_REQUIRE(ok(b));
    CAD_CHECK(cone(b.state, "a.chamfer", 0, 0, 20, 7, false));
    CAD_CHECK(cone(b.state, "b.chamfer", 0, 0, 0, 10 - 2.54, true));
  }
  {  // the file's unit is the size's: an inch shaft, a tenth of an inch off its rim
    const Built b = build("part \"s\" {\n  units in\n"
                          "  op revolve \"shaft\" {\n    axis Z\n    profile polygon((0, 0), (1, 0), (1, 2), (0, 2))\n  }\n"
                          "  setup tip { access +Z }\n" + eb("a", "tip", "shaft.end & shaft.side[1]", "0.1") + "}\n");
    CAD_REQUIRE(ok(b));
    CAD_CHECK(cone(b.state, "a.chamfer", 0, 0, 50.8, 25.4 - 2.54, false));
  }
  {  // the tolerance is the context's (1e-6 here): half a micron is a size
    const Built b = build(shaft(eb("a", "tip", "shaft.end & shaft.side[2]", "0.0005")));
    CAD_REQUIRE(ok(b));
    CAD_CHECK(cone(b.state, "a.chamfer", 0, 0, 50, 6 - 0.0005, false));
  }
}

CAD_TEST(a_hole_in_a_shafts_end) {
  const std::string bore = "  op hole \"bore\" {\n    setup tip\n    type drilled\n    diameter 5\n    depth 12\n"
                           "    pattern grid(origin: (0, 0), pitch: (1, 1), count: (1, 1))\n  }\n";
  {  // the bore's mouth, then the end's rim around it: the bore is inside the ring the rim loses
    const Built b = build(shaft(bore + eb("in", "tip", "bore.bore & shaft.end", "0.5") +
                                eb("out", "tip", "shaft.end & shaft.side[2]", "1")));
    CAD_REQUIRE(ok(b));
    CAD_CHECK(b.state.names.size() == 9u);
    CAD_CHECK(cone(b.state, "in.chamfer", 0, 0, 49.5, 2.5, true));
    CAD_CHECK(cone(b.state, "out.chamfer", 0, 0, 50, 5, false));
  }
  {  // a rim chamfer that would reach the bore's own chamfer is too big for the end face... the
     // bore's mouth is 3 from the axis, the rim would come to 3: the cone of `in` is in the way
    const Built b = build(shaft(bore + eb("in", "tip", "bore.bore & shaft.end", "0.5") +
                                eb("out", "tip", "shaft.end & shaft.side[2]", "3")));
    CAD_CHECK(refused(b, E::blocked) && b.op == 3u);
  }
}

CAD_TEST(what_is_read_in_order) {
  {  // a patterned name: nothing else is looked at
    const Built b = build(plate("  op edge_break \"d[1..2]\" {\n    setup nowhere\n  }\n"));
    CAD_REQUIRE(b.parsed);
    CAD_CHECK(b.run.error == m::RunError::count && at_stmt(b).keyword == "op" && at_stmt(b).line == 13u);
  }
  {  // no setup; an unknown one — before the edge and the size
    const Built b = build(plate("  op edge_break \"d\" {\n    size 0\n  }\n"));
    CAD_REQUIRE(b.parsed);
    CAD_CHECK(b.run.error == m::RunError::setup && b.run.arg == m::ArgError::missing && at_stmt(b).line == 13u);
    const Built c = build(plate("  op edge_break \"d\" {\n    setup side\n    size 0\n  }\n"));
    CAD_REQUIRE(c.parsed);
    CAD_CHECK(c.run.error == m::RunError::setup && c.run.arg == m::ArgError::unknown_setup && at_stmt(c).line == 14u);
  }
  {  // no edge statement; two; one with two arguments — before the size
    const Built b = build(plate("  op edge_break \"d\" {\n    setup top\n    size 0\n  }\n"));
    CAD_REQUIRE(b.parsed);
    CAD_CHECK(b.run.error == m::RunError::argument && b.run.arg == m::ArgError::missing && at_stmt(b).keyword == "op");
    const Built c = build(plate("  op edge_break \"d\" {\n    setup top\n    edge m.bore & stock.top\n"
                                "    edge m.bore & m.floor\n    size 0\n  }\n"));
    CAD_REQUIRE(c.parsed);
    CAD_CHECK(c.run.error == m::RunError::argument && c.run.arg == m::ArgError::duplicate && at_stmt(c).line == 16u);
    const Built e = build(plate("  op edge_break \"d\" {\n    setup top\n    edge m.bore & stock.top 2\n    size 0\n  }\n"));
    CAD_REQUIRE(e.parsed);
    CAD_CHECK(e.run.error == m::RunError::argument && e.run.arg == m::ArgError::bad_form && at_stmt(e).keyword == "edge" &&
              at_stmt(e).line == 15u);
  }
  {  // the size: missing, not positive, not a length — before the edge is looked up
    const Built b = build(plate("  op edge_break \"d\" {\n    setup top\n    edge nothing & nowhere\n  }\n"));
    CAD_REQUIRE(b.parsed);
    CAD_CHECK(b.run.error == m::RunError::argument && b.run.arg == m::ArgError::missing && at_stmt(b).keyword == "op");
    const Built c = build(plate(eb("d", "top", "nothing & nowhere", "0")));
    CAD_REQUIRE(c.parsed);
    CAD_CHECK(c.run.error == m::RunError::argument && c.run.arg == m::ArgError::not_positive && at_stmt(c).keyword == "size" &&
              at_expr(c) == "0");
    const Built e = build(plate(eb("d", "top", "nothing & nowhere", "45deg")));
    CAD_REQUIRE(e.parsed);
    CAD_CHECK(e.run.error == m::RunError::argument && e.run.arg == m::ArgError::not_length && at_stmt(e).line == 16u);
  }
}

CAD_TEST(what_the_reference_refuses) {
  {  // not `a & b`
    const Built b = build(plate(eb("d", "top", "m.bore", "0.5")));
    CAD_CHECK(refused(b, E::not_edge) && b.op == 1u && at_stmt(b).keyword == "edge" && at_stmt(b).line == 15u &&
              at_expr(b) == "m.bore");
  }
  {  // a name that is no face: the side that is wrong
    const Built b = build(plate(eb("d", "top", "m.bore & stock.lid", "0.5")));
    CAD_CHECK(refused(b, E::unknown_face) && at_stmt(b).keyword == "edge" && at_expr(b) == "stock.lid");
    const Built c = build(plate(eb("d", "top", "m.wall & stock.top", "0.5")));
    CAD_CHECK(refused(c, E::unknown_face) && at_expr(c) == "m.wall");
  }
  {  // the same face twice
    const Built b = build(plate(eb("d", "top", "m.bore & m.bore", "0.5")));
    CAD_CHECK(refused(b, E::same_face) && at_stmt(b).keyword == "edge" && at_expr(b) == "m.bore & m.bore");
  }
  {  // two faces that do not meet
    const Built b = build(plate(eb("d", "top", "stock.top & stock.bottom", "0.5")));
    CAD_CHECK(refused(b, E::no_edge) && at_stmt(b).keyword == "edge" && at_expr(b) == "stock.top & stock.bottom");
  }
}

CAD_TEST(what_the_cut_refuses) {
  {  // an arc that is not a full circle (the round end of a slot's rim)
    const Built b = build(plate("  op slot \"cable\" {\n    setup top\n    start (30, 50)\n    end (70, 50)\n    width 6\n    depth 4\n  }\n" + eb("d", "top", "cable.end[-X] & stock.top", "0.5")));
    CAD_CHECK(refused(b, E::bad_edge) && at_stmt(b).keyword == "edge" && at_expr(b) == "cable.end[-X] & stock.top");
  }
  {  // a size no larger than the tolerance: at the size
    const Built b = build(plate(eb("d", "top", "m.bore & stock.top", "0.000001")));
    CAD_CHECK(refused(b, E::bad_size) && at_stmt(b).keyword == "size" && at_stmt(b).line == 16u && at_expr(b) == "0.000001");
  }
  {  // a circle, but between a plane and a cone: the edge a first edge_break left
    const Built b = build(plate(eb("d", "top", "m.bore & stock.top", "0.5") + eb("e", "top", "d.chamfer & stock.top", "0.2")));
    CAD_CHECK(refused(b, E::not_rim) && b.op == 2u && at_stmt(b).keyword == "edge" && at_expr(b) == "d.chamfer & stock.top");
  }
  {  // an inside corner: the bottom of the hole
    const Built b = build(plate(eb("d", "top", "m.floor & m.bore", "0.5")));
    CAD_CHECK(refused(b, E::concave) && at_stmt(b).keyword == "edge" && at_expr(b) == "m.floor & m.bore");
  }
  {  // as deep as the hole; as wide as the boss: at the size
    const Built b = build(plate(eb("d", "top", "m.bore & stock.top", "6 * 2")));
    CAD_CHECK(refused(b, E::too_big) && at_stmt(b).keyword == "size" && at_expr(b) == "6 * 2");
    const Built c = build(shaft(eb("d", "tip", "shaft.end & shaft.side[2]", "6")));
    CAD_CHECK(refused(c, E::too_big) && c.op == 1u && at_stmt(c).keyword == "size" && at_stmt(c).line == 12u);
  }
}

CAD_TEST(the_wrong_side_and_a_neighbour) {
  {  // the hole's mouth is on top: not reachable from below
    const Built b = build(plate(eb("d", "under", "m.bore & stock.top", "0.5")));
    CAD_CHECK(refused(b, E::wrong_side) && at_stmt(b).keyword == "setup" && at_stmt(b).line == 14u && b.run.expr == 0u);
  }
  {  // a shaft's ends
    const Built b = build(shaft(eb("d", "tip", "shaft.start & shaft.side[1]", "1")));
    CAD_CHECK(refused(b, E::wrong_side) && at_stmt(b).line == 10u);
    const Built c = build(shaft(eb("d", "tail", "shaft.end & shaft.side[2]", "1")));
    CAD_CHECK(refused(c, E::wrong_side));
    const Built e = build(shaft(eb("d", "tail", "shaft.side[1] & shaft.shoulder[1]", "1")));
    CAD_CHECK(refused(e, E::wrong_side));
  }
  // A second hole 4 across at (57.2, 30): its wall is 5.2 from the first hole's axis.
  const std::string second = "  op hole \"n\" {\n    setup top\n    type drilled\n    diameter 4\n    depth 3\n"
                             "    pattern grid(origin: (57.2, 30), pitch: (1, 1), count: (1, 1))\n  }\n";
  {  // a chamfer to radius 5.5 would cut into it
    const Built b = build(plate(second + eb("d", "top", "m.bore & stock.top", "0.5")));
    CAD_CHECK(refused(b, E::blocked) && b.op == 2u && at_stmt(b).keyword == "edge" && at_stmt(b).line == 22u &&
              at_expr(b) == "m.bore & stock.top");
  }
  {  // one to radius 5.1 does not
    const Built b = build(plate(second + eb("d", "top", "m.bore & stock.top", "0.1")));
    CAD_REQUIRE(ok(b));
    CAD_CHECK(cone(b.state, "d.chamfer", 50, 30, 19.9, 5, true));
  }
  {  // a hole from below at (55.25, 30) that stops 0.2 under the top: nothing shows on top, but a
     // chamfer 0.5 deep would break into it; one 0.1 deep stays above it
    const std::string blind = "  op hole \"u\" {\n    setup under\n    type drilled\n    diameter 0.4\n    depth 19.8\n"
                              "    pattern grid(origin: (55.25, 30), pitch: (1, 1), count: (1, 1))\n  }\n";
    const Built b = build(plate(blind + eb("d", "top", "m.bore & stock.top", "0.5")));
    CAD_CHECK(refused(b, E::blocked) && b.op == 2u);
    const Built c = build(plate(blind + eb("d", "top", "m.bore & stock.top", "0.1")));
    CAD_CHECK(ok(c));
  }
  {  // the wrong side is said before the neighbour
    const Built b = build(plate(second + eb("d", "under", "m.bore & stock.top", "0.5")));
    CAD_CHECK(refused(b, E::wrong_side));
  }
}

CAD_TEST(the_enumerators) {
  CAD_CHECK(static_cast<int>(E::none) == 0 && static_cast<int>(E::not_edge) == 1 && static_cast<int>(E::unknown_face) == 2 &&
            static_cast<int>(E::same_face) == 3 && static_cast<int>(E::no_edge) == 4 && static_cast<int>(E::many_edges) == 5 &&
            static_cast<int>(E::bad_edge) == 6 && static_cast<int>(E::bad_size) == 7 && static_cast<int>(E::not_rim) == 8 &&
            static_cast<int>(E::bad_wall) == 9 && static_cast<int>(E::concave) == 10 && static_cast<int>(E::too_big) == 11 &&
            static_cast<int>(E::wrong_side) == 12 && static_cast<int>(E::blocked) == 13);
}
