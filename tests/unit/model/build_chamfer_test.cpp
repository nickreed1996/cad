// build_chamfer_test.cpp — acceptance tests for T-331: `op chamfer` in the build
// (cad/model/build.hpp, cad/model/op_statements.hpp, cad/model/build_report.hpp; D-033).
//
// - has_runner and op_takes: chamfer has a runner and takes edge, size and was — not setup;
// - parts with chamfers build through build_part: a plate's hole and edges, a shaft with no
//   process and no setup;
// - a statement the op does not take (a setup among them) stops the build before any op runs;
// - the runner's failures come through with their EdgeBreakError and print by name.
#include "cad/model/build.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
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
#include "cad/topo/volume.hpp"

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
         "  op hole \"m\" {\n    setup top\n    type drilled\n    diameter 10\n    depth 12\n"
         "    pattern grid(origin: (50, 30), pitch: (1, 1), count: (1, 1))\n  }\n" + std::string(rest) + "}\n";
}

// A block 100 x 60 x 20 and nothing else; `rest` starts at line 4.
std::string block(std::string_view rest) {
  return "part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n" + std::string(rest) + "}\n";
}

std::string ch(std::string_view name, std::string_view edge, std::string_view size, std::string_view more = "") {
  return "  op chamfer \"" + std::string(name) + "\" {\n    edge " + std::string(edge) + "\n    size " + std::string(size) +
         "\n" + std::string(more) + "  }\n";
}

// The build stopped at op `op` with RunError::op and this word.
bool refused(const Built& b, E e, std::size_t op) {
  return b.parsed && b.r.error == m::BuildError::op && b.r.op == op && b.r.run.error == m::RunError::op &&
         b.r.run.op_error == static_cast<std::uint8_t>(e);
}

}  // namespace

CAD_TEST(the_table) {
  CAD_CHECK(m::has_runner(m::OpKind::chamfer));
  CAD_CHECK(m::has_runner(m::OpKind::face_mill) && m::has_runner(m::OpKind::pocket) && m::has_runner(m::OpKind::hole) &&
            m::has_runner(m::OpKind::extrude) && m::has_runner(m::OpKind::contour) && m::has_runner(m::OpKind::revolve) &&
            m::has_runner(m::OpKind::edge_break) && m::has_runner(m::OpKind::slot));
  for (const m::OpKind k : {m::OpKind::sweep, m::OpKind::loft, m::OpKind::shell, m::OpKind::fillet, m::OpKind::boolean,
                            m::OpKind::mirror})
    CAD_CHECK(!m::has_runner(k));
  for (const char* k : {"edge", "size", "was"}) CAD_CHECK(m::op_takes(m::OpKind::chamfer, k));
  for (const char* k : {"setup", "depth", "edges", "Edge", "diameter", "pattern", "skip", "profile", "angle", "type",
                        "anything", ""})
    CAD_CHECK(!m::op_takes(m::OpKind::chamfer, k));
  // The other kinds' lists are as they were.
  CAD_CHECK(m::op_takes(m::OpKind::edge_break, "setup") && m::op_takes(m::OpKind::edge_break, "edge") &&
            !m::op_takes(m::OpKind::edge_break, "depth"));
  CAD_CHECK(m::op_takes(m::OpKind::slot, "width") && !m::op_takes(m::OpKind::slot, "edge"));
  CAD_CHECK(m::op_takes(m::OpKind::fillet, "anything") && m::op_takes(m::OpKind::mirror, "setup"));
}

CAD_TEST(parts_with_chamfers) {
  {  // the mouth of a hole, then an upright edge no setup looks at
    const Built b = build(plate(ch("lead", "m.bore & stock.top", "0.5") + ch("c", "stock.side[-Y] & stock.side[+X]", "3")));
    CAD_REQUIRE(ok(b));
    CAD_CHECK(b.r.state.names == Names({"stock.top", "stock.bottom", "stock.side[-Y]", "stock.side[+X]", "stock.side[+Y]",
                                        "stock.side[-X]", "lead.chamfer", "m.floor", "m.bore", "c.chamfer"}));
    CAD_CHECK(b.r.state.body.faces[6].surface.kind == cad::topo::SurfaceKind::cone);
  }
  {  // a block with no setup at all; `was` is taken
    const Built b = build(block(ch("c", "stock.top & stock.side[-Y]", "2", "    was \"bevel\"\n")));
    CAD_REQUIRE(ok(b));
    const std::optional<double> v = cad::topo::polyhedron_volume(b.r.state.body);
    CAD_CHECK(b.r.state.names.size() == 7u && b.r.state.names.back() == "c.chamfer" && v.has_value() &&
              std::fabs(*v - (120000.0 - 200.0)) < 1e-6);
  }
  {  // a shaft with no process and no setup
    const Built b = build(
        "part \"s\" {\n  units mm\n"
        "  op revolve \"shaft\" {\n    axis Z\n    profile polygon((0, 0), (10, 0), (10, 20), (6, 20), (6, 50), (0, 50))\n  }\n" +
        ch("c1", "shaft.end & shaft.side[2]", "1") + ch("c2", "shaft.start & shaft.side[1]", "1.5") + "}\n");
    CAD_REQUIRE(ok(b));
    CAD_CHECK(b.r.state.names == Names({"c2.chamfer", "shaft.start", "shaft.shoulder[1]", "c1.chamfer", "shaft.end",
                                        "shaft.side[2]", "shaft.side[1]"}));
  }
  {  // a chamfer and an edge_break in one part
    const Built b = build(plate(ch("c", "stock.top & stock.side[-Y]", "1") +
                                "  op edge_break \"d\" {\n    setup top\n    edge m.bore & stock.top\n    size 0.5\n  }\n"));
    CAD_REQUIRE(ok(b));
    CAD_CHECK(b.r.state.names.size() == 10u && b.r.state.names[6] == "d.chamfer" && b.r.state.names[8] == "c.chamfer" &&
              b.r.state.names[9] == "m.bore");
  }
}

CAD_TEST(what_stops_the_build) {
  {  // a setup statement: the op does not take one (line 15), and no op has run
    const Built b = build(plate(ch("c", "m.bore & stock.top", "0.5", "    setup top\n")));
    CAD_REQUIRE(b.parsed);
    CAD_CHECK(b.r.error == m::BuildError::statement && b.r.op == 1u && b.tree.statements[b.r.stmt].keyword == "setup" &&
              b.tree.statements[b.r.stmt].line == 15u);
    CAD_CHECK(b.r.state.body.faces.empty());
  }
  {  // any other statement
    const Built b = build(plate(ch("c", "m.bore & stock.top", "0.5", "    depth 1\n")));
    CAD_CHECK(b.parsed && b.r.error == m::BuildError::statement && b.tree.statements[b.r.stmt].keyword == "depth");
  }
  {  // the runner's refusals, by name
    const Built n = build(plate(ch("d", "m.bore", "0.5")));
    CAD_CHECK(refused(n, E::not_edge, 1) && n.tree.statements[n.r.run.stmt].keyword == "edge");
    CAD_CHECK(m::build_message(n.tree, n.r) == "op \"d\": op: not_edge");
    const Built t = build(plate(ch("d", "m.bore & stock.top", "12")));
    CAD_CHECK(refused(t, E::too_big, 1) && t.tree.statements[t.r.run.stmt].keyword == "size");
    CAD_CHECK(m::build_message(t.tree, t.r) == "op \"d\": op: too_big");
    const Built k = build(block("  setup top { access +Z }\n  op hole \"h\" {\n    setup top\n    type drilled\n    diameter 6\n"
                                "    depth 5\n    pattern grid(origin: (30, 6), pitch: (1, 1), count: (1, 1))\n  }\n" +
                                ch("d", "stock.top & stock.side[-Y]", "3")));
    CAD_CHECK(refused(k, E::blocked, 1) && m::build_message(k.tree, k.r) == "op \"d\": op: blocked");
  }
  {  // the generic failures print as for every op
    const Built b = build(plate("  op chamfer \"d\" {\n    size 1\n  }\n"));
    CAD_REQUIRE(b.parsed);
    CAD_CHECK(b.r.error == m::BuildError::op && b.r.run.error == m::RunError::argument &&
              m::build_message(b.tree, b.r) == "op \"d\": argument: missing");
    const Built p = build(block("  op chamfer \"d[1..2]\" {\n    edge stock.top & stock.side[-Y]\n    size 1\n  }\n"));
    CAD_CHECK(p.parsed && p.r.error == m::BuildError::op && p.r.run.error == m::RunError::count);
  }
}
