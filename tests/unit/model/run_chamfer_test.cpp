// run_chamfer_test.cpp — acceptance tests for T-330: run_chamfer in cad/model/run_edge_break.hpp,
// the runner of the process-neutral `op chamfer` (D-033).
//
// The build does not call the runner yet, so the tests run a part's ops themselves.
//
// - a chamfer needs no setup: straight edges on any side of a block, the mouth of a hole, a
//   shaft's far end, in a file with no setup at all; a setup statement in the op is not read;
// - the same body and names as edge_break gives from the right setup;
// - what is read and refused is the same as for edge_break, minus the setup: a pattern, the edge
//   statement, the size, the reference, the cut, a neighbour in the way; a refusal leaves the part;
// - edge_break itself still reads its setup and still refuses the wrong side.
#include "cad/model/run_edge_break.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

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
#include "cad/topo/volume.hpp"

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

// What build_part does, with run_chamfer for a chamfer and run_edge_break for an edge_break.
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
    const m::OpKind k = os.ops[i].kind;
    b.run = k == m::OpKind::chamfer      ? m::run_chamfer(b.state, ctx, os.ops[i])
            : k == m::OpKind::edge_break ? m::run_edge_break(b.state, ctx, os.ops[i])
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
         b.state.body.vertices.size() == b.before.body.vertices.size() && cad::topo::check_topology(b.state.body).empty();
}

std::string_view keyword(const Built& b) { return b.tree.statements[b.run.stmt].keyword; }

bool vol(const Built& b, double want) {
  const std::optional<double> v = cad::topo::polyhedron_volume(b.state.body);
  return v.has_value() && std::fabs(*v - want) < 1e-6;
}

// A block 100 x 60 x 20 with NO setup; `rest` is its ops.
std::string block(std::string_view rest) {
  return "part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n" + std::string(rest) + "}\n";
}

// The same block with setups top and under and a hole 10 across, 12 deep at (50, 30).
std::string plate(std::string_view rest) {
  return "part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n  setup top { access +Z }\n"
         "  setup under { access -Z }\n"
         "  op hole \"m\" {\n    setup top\n    type drilled\n    diameter 10\n    depth 12\n"
         "    pattern grid(origin: (50, 30), pitch: (1, 1), count: (1, 1))\n  }\n" + std::string(rest) + "}\n";
}

std::string op(std::string_view kind, std::string_view name, std::string_view body) {
  return "  op " + std::string(kind) + " \"" + std::string(name) + "\" {\n" + std::string(body) + "  }\n";
}

std::string ch(std::string_view name, std::string_view edge, std::string_view size, std::string_view more = "") {
  return op("chamfer", name, "    edge " + std::string(edge) + "\n    size " + std::string(size) + "\n" + std::string(more));
}

}  // namespace

CAD_TEST(straight_edges_with_no_setup) {
  {  // a top edge
    const Built b = build(block(ch("c", "stock.top & stock.side[-Y]", "2")));
    CAD_REQUIRE(ok(b));
    CAD_CHECK(b.state.names.size() == 7u && b.state.names.back() == "c.chamfer" && vol(b, 120000.0 - 200.0));
  }
  {  // an upright edge: edge_break needs a side setup for it, a chamfer needs none
    const Built b = build(block(ch("c", "stock.side[-Y] & stock.side[+X]", "3")));
    CAD_REQUIRE(ok(b));
    CAD_CHECK(b.state.names.back() == "c.chamfer" && vol(b, 120000.0 - 0.5 * 9.0 * 20.0));
  }
  {  // a bottom edge, then a top one, then an upright one
    const Built b = build(block(ch("c1", "stock.side[+Y] & stock.bottom", "1") + ch("c2", "stock.top & stock.side[-X]", "2") +
                                ch("c3", "stock.side[-Y] & stock.side[+X]", "1")));
    CAD_REQUIRE(ok(b));
    CAD_CHECK(b.state.names.size() == 9u && b.state.names[6] == "c1.chamfer" && b.state.names[7] == "c2.chamfer" &&
              b.state.names[8] == "c3.chamfer");
    CAD_CHECK(vol(b, 120000.0 - 0.5 * 100.0 - 0.5 * 4.0 * 60.0 - 0.5 * 20.0));
  }
  {  // a setup statement in the op is not read by the runner: no such setup exists here
    const Built b = build(block(ch("c", "stock.top & stock.side[-Y]", "2", "    setup nowhere\n")));
    CAD_CHECK(ok(b) && vol(b, 120000.0 - 200.0));
  }
}

CAD_TEST(round_rims_with_no_setup) {
  {  // the mouth of a hole: the names edge_break gives
    const Built b = build(plate(ch("lead", "m.bore & stock.top", "0.5")));
    CAD_REQUIRE(ok(b));
    CAD_CHECK(b.state.names == Names({"stock.top", "stock.bottom", "stock.side[-Y]", "stock.side[+X]", "stock.side[+Y]",
                                      "stock.side[-X]", "lead.chamfer", "m.floor", "m.bore"}));
    CAD_CHECK(b.state.body.faces[6].surface.kind == cad::topo::SurfaceKind::cone);
  }
  {  // the same part by edge_break from the top: the same names, as many faces, edges and vertices
    const Built a = build(plate(ch("lead", "m.bore & stock.top", "0.5")));
    const Built e = build(plate(op("edge_break", "lead", "    setup top\n    edge m.bore & stock.top\n    size 0.5\n")));
    CAD_REQUIRE(ok(a) && ok(e));
    CAD_CHECK(a.state.names == e.state.names && a.state.body.faces.size() == e.state.body.faces.size() &&
              a.state.body.edges.size() == e.state.body.edges.size() &&
              a.state.body.vertices.size() == e.state.body.vertices.size());
  }
  {  // a shaft in a file with no process and no setup: both ends and the shoulder
    const Built b = build(
        "part \"s\" {\n  units mm\n"
        "  op revolve \"shaft\" {\n    axis Z\n    profile polygon((0, 0), (10, 0), (10, 20), (6, 20), (6, 50), (0, 50))\n  }\n" +
        ch("c1", "shaft.end & shaft.side[2]", "1") + ch("c2", "shaft.side[1] & shaft.shoulder[1]", "2") +
        ch("c3", "shaft.start & shaft.side[1]", "1.5") + "}\n");
    CAD_REQUIRE(ok(b));
    CAD_CHECK(b.state.names == Names({"c2.chamfer", "shaft.start", "shaft.shoulder[1]", "c1.chamfer", "shaft.end",
                                      "shaft.side[2]", "c3.chamfer", "shaft.side[1]"}));
  }
}

CAD_TEST(what_is_read_and_refused) {
  {  // a patterned name
    const Built b = build(block(op("chamfer", "c[1..2]", "    edge stock.top & stock.side[-Y]\n    size 1\n")));
    CAD_CHECK(b.parsed && b.run.error == m::RunError::count);
  }
  {  // no edge statement; the edge statement's form; no size
    const Built b = build(block(op("chamfer", "c", "    size 1\n")));
    CAD_CHECK(b.parsed && b.run.error == m::RunError::argument && b.run.arg == m::ArgError::missing);
    const Built f = build(block(op("chamfer", "c", "    edge stock.top stock.bottom\n    size 1\n")));
    CAD_CHECK(f.parsed && f.run.error == m::RunError::argument && f.run.arg == m::ArgError::bad_form && keyword(f) == "edge");
    const Built s = build(block(op("chamfer", "c", "    edge stock.top & stock.side[-Y]\n")));
    CAD_CHECK(s.parsed && s.run.error == m::RunError::argument && s.run.arg == m::ArgError::missing);
    const Built z = build(block(ch("c", "stock.top & stock.side[-Y]", "0")));
    CAD_CHECK(z.parsed && z.run.error == m::RunError::argument && z.run.arg == m::ArgError::not_positive && keyword(z) == "size");
  }
  {  // the reference
    const Built b = build(block(ch("c", "stock.top", "1")));
    CAD_CHECK(refused(b, E::not_edge) && keyword(b) == "edge");
    const Built u = build(block(ch("c", "stock.top & stock.lid", "1")));
    CAD_CHECK(refused(u, E::unknown_face) && keyword(u) == "edge");
    const Built n = build(block(ch("c", "stock.top & stock.bottom", "1")));
    CAD_CHECK(refused(n, E::no_edge) && keyword(n) == "edge");
  }
  {  // the cut: too big, at the size
    const Built b = build(block(ch("c", "stock.top & stock.side[-Y]", "20")));
    CAD_CHECK(refused(b, E::too_big) && keyword(b) == "size");
    const Built r = build(plate(ch("c", "m.bore & stock.top", "12")));
    CAD_CHECK(refused(r, E::too_big) && keyword(r) == "size");
  }
  {  // a neighbour in the way: a hole of radius 3 whose rim is 3 from the edge
    const std::string hole = "  setup top { access +Z }\n  op hole \"h\" {\n    setup top\n    type drilled\n    diameter 6\n    depth 5\n"
                             "    pattern grid(origin: (30, 6), pitch: (1, 1), count: (1, 1))\n  }\n";
    const Built b = build(block(hole + ch("c", "stock.top & stock.side[-Y]", "3")));
    CAD_CHECK(refused(b, E::blocked) && keyword(b) == "edge" && b.op == 1u);
    const Built c = build(block(hole + ch("c", "stock.top & stock.side[-Y]", "2.9")));
    CAD_CHECK(ok(c));
    // a rim's neighbour: a second hole close to the first one's mouth
    const Built r = build(plate("  op hole \"n\" {\n    setup top\n    type drilled\n    diameter 4\n    depth 5\n"
                                "    pattern grid(origin: (58, 30), pitch: (1, 1), count: (1, 1))\n  }\n" +
                                ch("c", "m.bore & stock.top", "1")));
    CAD_CHECK(refused(r, E::blocked) && keyword(r) == "edge");
  }
}

CAD_TEST(edge_break_still_reads_its_setup) {
  {  // no setup statement
    const Built b = build(plate(op("edge_break", "d", "    edge m.bore & stock.top\n    size 0.5\n")));
    CAD_CHECK(b.parsed && b.run.error == m::RunError::setup && b.run.arg == m::ArgError::missing);
  }
  {  // a setup that does not exist
    const Built b = build(plate(op("edge_break", "d", "    setup nowhere\n    edge m.bore & stock.top\n    size 0.5\n")));
    CAD_CHECK(b.parsed && b.run.error == m::RunError::setup && b.run.arg == m::ArgError::unknown_setup);
  }
  {  // the wrong side, round and straight
    const Built r = build(plate(op("edge_break", "d", "    setup under\n    edge m.bore & stock.top\n    size 0.5\n")));
    CAD_CHECK(refused(r, E::wrong_side) && keyword(r) == "setup");
    const Built s = build(plate(op("edge_break", "d", "    setup top\n    edge stock.side[-Y] & stock.side[+X]\n    size 1\n")));
    CAD_CHECK(refused(s, E::wrong_side) && keyword(s) == "setup");
    const Built u = build(plate(op("edge_break", "d", "    setup under\n    edge stock.top & stock.side[-Y]\n    size 1\n")));
    CAD_CHECK(refused(u, E::wrong_side) && keyword(u) == "setup");
  }
  {  // and the right side still works
    const Built b = build(plate(op("edge_break", "d", "    setup top\n    edge stock.top & stock.side[-Y]\n    size 1\n")));
    CAD_CHECK(ok(b) && b.state.names.back() == "d.chamfer");
  }
}
