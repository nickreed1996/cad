// build_edge_break_test.cpp — acceptance tests for T-314: `op edge_break` in the build
// (cad/model/build.hpp, cad/model/op_statements.hpp, cad/model/build_report.hpp; D-027).
//
// - has_runner and op_takes: edge_break has a runner and takes setup, edge, size and was;
// - a plate with a hole and a shaft build with their edge breaks, through build_part;
// - a statement the op does not take stops the build before the op runs;
// - the runner's failures come through with their EdgeBreakError and print by name;
// - edge_break_error_name: every value by its spelling.
#include "cad/model/build.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/build_report.hpp"
#include "cad/model/op_list.hpp"
#include "cad/model/op_statements.hpp"
#include "cad/model/run_edge_break.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"

namespace l = cad::lang;
namespace m = cad::model;
using Names = std::vector<std::string>;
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
         cad::topo::check_topology(b.r.state.body).empty() && cad::topo::check_geometry(b.r.state.body).empty();
}

// A plate 100 x 60 x 20 with a hole 10 across and 12 deep at (50, 30); `rest` starts at line 12.
std::string plate(std::string_view rest) {
  return "part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n  setup top { access +Z }\n"
         "  setup under { access -Z }\n"
         "  op hole \"m\" {\n    setup top\n    type drilled\n    diameter 10\n    depth 12\n"
         "    pattern grid(origin: (50, 30), pitch: (1, 1), count: (1, 1))\n  }\n" + std::string(rest) + "}\n";
}

std::string eb(std::string_view name, std::string_view setup, std::string_view edge, std::string_view size,
               std::string_view more = "") {
  return "  op edge_break \"" + std::string(name) + "\" {\n    setup " + std::string(setup) + "\n    edge " +
         std::string(edge) + "\n    size " + std::string(size) + "\n" + std::string(more) + "  }\n";
}

// The build stopped at op 1 with RunError::op and this word.
bool refused(const Built& b, E e) {
  return b.parsed && b.r.error == m::BuildError::op && b.r.op == 1u && b.r.run.error == m::RunError::op &&
         b.r.run.op_error == static_cast<std::uint8_t>(e);
}

}  // namespace

CAD_TEST(the_table) {
  CAD_CHECK(m::has_runner(m::OpKind::edge_break));
  CAD_CHECK(m::has_runner(m::OpKind::face_mill) && m::has_runner(m::OpKind::pocket) && m::has_runner(m::OpKind::hole) &&
            m::has_runner(m::OpKind::extrude) && m::has_runner(m::OpKind::contour) && m::has_runner(m::OpKind::revolve));
  for (const m::OpKind k : {m::OpKind::sweep, m::OpKind::loft, m::OpKind::shell,
                            m::OpKind::boolean, m::OpKind::mirror})
    CAD_CHECK(!m::has_runner(k));
  for (const char* k : {"setup", "edge", "size", "was"}) CAD_CHECK(m::op_takes(m::OpKind::edge_break, k));
  for (const char* k : {"depth", "edges", "Edge", "diameter", "pattern", "skip", "profile", "angle", "type", ""})
    CAD_CHECK(!m::op_takes(m::OpKind::edge_break, k));
  // The other kinds' lists are as they were.
  CAD_CHECK(m::op_takes(m::OpKind::hole, "pattern") && !m::op_takes(m::OpKind::hole, "edge"));
  CAD_CHECK(m::op_takes(m::OpKind::revolve, "axis") && !m::op_takes(m::OpKind::revolve, "size"));
  CAD_CHECK(m::op_takes(m::OpKind::sweep, "anything") && m::op_takes(m::OpKind::chamfer, "edge"));
}

CAD_TEST(parts_with_edge_breaks) {
  {
    const Built b = build(plate(eb("deburr", "top", "m.bore & stock.top", "0.5")));
    CAD_REQUIRE(ok(b));
    CAD_CHECK(b.r.state.names == Names({"stock.top", "stock.bottom", "stock.side[-Y]", "stock.side[+X]", "stock.side[+Y]",
                                        "stock.side[-X]", "deburr.chamfer", "m.floor", "m.bore"}));
    CAD_CHECK(b.r.state.body.faces[6].surface.kind == cad::topo::SurfaceKind::cone);
  }
  {  // `was` is taken
    const Built b = build(plate(eb("deburr", "top", "m.bore & stock.top", "0.5", "    was \"break\"\n")));
    CAD_CHECK(ok(b));
  }
  {  // a shaft with no process: its two ends and its shoulder, and a later op that names a chamfer's neighbour
    const Built b = build(
        "part \"s\" {\n  units mm\n"
        "  op revolve \"shaft\" {\n    axis Z\n    profile polygon((0, 0), (10, 0), (10, 20), (6, 20), (6, 50), (0, 50))\n  }\n"
        "  setup tip { access +Z }\n  setup tail { access -Z }\n" +
        eb("c1", "tip", "shaft.end & shaft.side[2]", "1") + eb("c2", "tip", "shaft.side[1] & shaft.shoulder[1]", "2") +
        eb("c3", "tail", "shaft.start & shaft.side[1]", "1.5") + "}\n");
    CAD_REQUIRE(ok(b));
    CAD_CHECK(b.r.state.names == Names({"c2.chamfer", "shaft.start", "shaft.shoulder[1]", "c1.chamfer", "shaft.end",
                                        "shaft.side[2]", "c3.chamfer", "shaft.side[1]"}));
  }
}

CAD_TEST(what_stops_the_build) {
  {  // a statement the op does not take, at that statement (line 17), before any op runs
    const Built b = build(plate(eb("d", "top", "m.bore & stock.top", "0.5", "    depth 1\n")));
    CAD_REQUIRE(b.parsed);
    CAD_CHECK(b.r.error == m::BuildError::statement && b.r.op == 1u && b.tree.statements[b.r.stmt].keyword == "depth" &&
              b.tree.statements[b.r.stmt].line == 17u);
    CAD_CHECK(b.r.state.body.faces.empty());
  }
  {  // a reference that is not `a & b`
    const Built b = build(plate(eb("d", "top", "m.bore", "0.5")));
    CAD_CHECK(refused(b, E::not_edge) && b.tree.statements[b.r.run.stmt].keyword == "edge");
    CAD_CHECK(m::build_message(b.tree, b.r) == "op \"d\": op: not_edge");
  }
  {  // a face that is not there
    const Built b = build(plate(eb("d", "top", "m.bore & stock.lid", "0.5")));
    // The message starts with these words; what follows them is T-424's (D-063).
    CAD_CHECK(refused(b, E::unknown_face) && m::build_message(b.tree, b.r).starts_with("op \"d\": op: unknown_face"));
  }
  {  // an arc that is not a full circle (the round end of a slot's rim)
    const Built b = build(plate("  op slot \"cable\" {\n    setup top\n    start (30, 50)\n    end (70, 50)\n    width 6\n    depth 4\n  }\n" + eb("d", "top", "cable.end[-X] & stock.top", "0.5")));
    CAD_CHECK(b.parsed && b.r.error == m::BuildError::op && b.r.op == 2u && b.r.run.error == m::RunError::op &&
              b.r.run.op_error == static_cast<std::uint8_t>(E::bad_edge) &&
              m::build_message(b.tree, b.r) == "op \"d\": op: bad_edge");
  }
  {  // too big, at the size
    const Built b = build(plate(eb("d", "top", "m.bore & stock.top", "12")));
    CAD_CHECK(refused(b, E::too_big) && b.tree.statements[b.r.run.stmt].keyword == "size");
    CAD_CHECK(m::build_message(b.tree, b.r) == "op \"d\": op: too_big");
  }
  {  // the wrong side, at the setup
    const Built b = build(plate(eb("d", "under", "m.bore & stock.top", "0.5")));
    CAD_CHECK(refused(b, E::wrong_side) && b.tree.statements[b.r.run.stmt].keyword == "setup");
    CAD_CHECK(m::build_message(b.tree, b.r) == "op \"d\": op: wrong_side");
  }
  {  // the generic failures print as for every op
    const Built b = build(plate("  op edge_break \"d\" {\n    setup top\n    size 1\n  }\n"));
    CAD_REQUIRE(b.parsed);
    CAD_CHECK(b.r.error == m::BuildError::op && b.r.run.error == m::RunError::argument &&
              m::build_message(b.tree, b.r) == "op \"d\": argument: missing");
  }
}

CAD_TEST(the_names_of_the_errors) {
  const char* const names[] = {"none",    "not_edge", "unknown_face", "same_face", "no_edge", "many_edges", "bad_edge",
                               "bad_size", "not_rim",  "bad_wall",     "concave",   "too_big", "wrong_side", "blocked"};
  for (std::uint8_t e = 0; e < 14; ++e) CAD_CHECK(m::detail::edge_break_error_name(e) == names[e]);
  CAD_CHECK(m::detail::edge_break_error_name(16) == "unknown" && m::detail::edge_break_error_name(255) == "unknown");
  CAD_CHECK(m::detail::edge_break_error_name(static_cast<std::uint8_t>(E::blocked)) == "blocked");
  // The other kinds' names are as they were.
  CAD_CHECK(m::detail::revolve_error_name(1) == "onto_body" && m::detail::contour_error_name(3) == "outside");
}
