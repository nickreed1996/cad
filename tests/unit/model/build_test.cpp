// build_test.cpp — acceptance tests for T-141: has_runner, run_op and build_part in
// cad/model/build.hpp.
//
// - spec_bracket: the worked example of SPEC §0, exactly as written there (material, comment and all),
//   builds into a valid body whose 23 faces have the names the SPEC uses;
// - inches: a file in inches with a parameter: plain numbers and the parameter are in the file's units;
// - has_runner and run_op on their own;
// - errors, one file each, with the statement (and expression, op index, inner result) they name, and
//   the order of the checks: units, params, process, no process, setups, ops, an op kind with no runner
//   (checked before the stock is made), the stock, then the first failing op (the state is the part
//   before that op).
#include "cad/model/build.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/op_list.hpp"
#include "cad/model/params.hpp"
#include "cad/model/process.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/model/setups.hpp"
#include "cad/model/units.hpp"
#include "cad/ops/pocket.hpp"
#include "cad/ops/stock.hpp"
#include "cad/topo/validate.hpp"

namespace l = cad::lang;
namespace m = cad::model;
namespace ops = cad::ops;
namespace t = cad::topo;
using Names = std::vector<std::string>;

namespace {

const double kTol = 1e-6;

struct Parsed {
  l::SyntaxTree tree;
  bool ok = false;
};

Parsed parse(std::string_view src) {
  Parsed p;
  std::vector<l::Diagnostic> d;
  p.ok = l::parse_file(l::tokenize(src), p.tree, d) && !p.tree.statements.empty();
  return p;
}

m::BuildResult build(const Parsed& p) { return m::build_part(p.tree, p.tree.root, kTol); }

double top_z(const t::Body& b) {
  double z = -1e300;
  for (const t::Vertex& v : b.vertices)
    if (v.alive && v.point.z > z) z = v.point.z;
  return z;
}
double max_x(const t::Body& b) {
  double x = -1e300;
  for (const t::Vertex& v : b.vertices)
    if (v.alive && v.point.x > x) x = v.point.x;
  return x;
}

// SPEC §0, verbatim.
const char* kSpec =
    "part \"bracket\" {\n"
    "  units mm\n"
    "  material \"6061-T6\"\n"
    "  process mill_3axis { stock block(100, 60, 20) }\n"
    "\n"
    "  setup top { access +Z }\n"
    "\n"
    "  op face_mill \"top_face\" {\n"
    "    setup top\n"
    "    depth 1\n"
    "  }\n"
    "  op pocket    \"cable_slot\" {\n"
    "    setup top\n"
    "    profile rect(center: (50, 30), size: (40, 12))\n"
    "    depth 8\n"
    "    corner_radius 3        # >= 6mm endmill radius; checked by mill_3axis rules\n"
    "  }\n"
    "  op hole \"mount[1..4]\" {\n"
    "    setup top\n"
    "    type tapped \"M5x0.8\"\n"
    "    depth 10\n"
    "    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))\n"
    "  }\n"
    "}\n";

// The common start of the error files: stock, one setup, a face mill.
std::string head(std::string_view stock) {
  return std::string("part \"p\" {\n"                     // 1
                     "  units mm\n"                       // 2
                     "  process mill_3axis { stock ") +   // 3
         std::string(stock) +
         " }\n"
         "  setup top { access +Z }\n"                    // 4
         "  op face_mill \"top_face\" {\n"                // 5
         "    setup top\n"                                // 6
         "    depth 1\n"                                  // 7
         "  }\n";                                         // 8
}
const std::string kBlock = "block(100, 60, 20)";

}  // namespace

CAD_TEST(spec_bracket) {
  const Parsed p = parse(kSpec);
  CAD_REQUIRE(p.ok);
  const m::BuildResult r = build(p);
  CAD_REQUIRE(r.error == m::BuildError::none);
  CAD_CHECK(r.op == 0u && r.stmt == 0u && r.expr == 0u && r.run.error == m::RunError::none);
  CAD_CHECK(t::check_topology(r.state.body).empty());
  const Names want = {"stock.bottom",           "stock.side[-Y]",          "stock.side[+X]",
                      "stock.side[+Y]",         "stock.side[-X]",          "top_face.floor",
                      "cable_slot.floor",       "cable_slot.wall[-Y]",     "cable_slot.corner[+X-Y]",
                      "cable_slot.wall[+X]",    "cable_slot.corner[+X+Y]", "cable_slot.wall[+Y]",
                      "cable_slot.corner[-X+Y]", "cable_slot.wall[-X]",    "cable_slot.corner[-X-Y]",
                      "mount[1].bore",          "mount[1].floor",          "mount[2].bore",
                      "mount[2].floor",         "mount[3].bore",           "mount[3].floor",
                      "mount[4].bore",          "mount[4].floor"};
  CAD_CHECK(r.state.names == want);
  CAD_REQUIRE(r.state.body.faces.size() == want.size());
  CAD_CHECK(std::fabs(top_z(r.state.body) - 19.0) < 1e-12);
  // Building twice gives the same names and the same entity counts (D-004).
  const m::BuildResult again = build(p);
  CAD_CHECK(again.state.names == r.state.names && again.state.body.vertices.size() == r.state.body.vertices.size() &&
            again.state.body.edges.size() == r.state.body.edges.size());
}

CAD_TEST(inches) {
  const Parsed p = parse(
      "part \"p\" {\n"
      "  units in\n"
      "  param skim = 0.04\n"
      "  process mill_3axis { stock block(4, 2.5, 1) }\n"
      "  setup top { access +Z }\n"
      "  op face_mill \"top_face\" {\n"
      "    setup top\n"
      "    depth skim\n"
      "  }\n"
      "  op pocket \"slot\" {\n"
      "    setup top\n"
      "    profile rect(center: (2, 1.25), size: (1, 0.5))\n"
      "    depth 0.25\n"
      "  }\n"
      "}\n");
  CAD_REQUIRE(p.ok);
  const m::BuildResult r = build(p);
  CAD_REQUIRE(r.error == m::BuildError::none);
  CAD_CHECK(t::check_topology(r.state.body).empty());
  CAD_CHECK(std::fabs(max_x(r.state.body) - 101.6) < 1e-9);
  CAD_CHECK(std::fabs(top_z(r.state.body) - 0.96 * 25.4) < 1e-9);
  CAD_CHECK((r.state.names == Names{"stock.bottom", "stock.side[-Y]", "stock.side[+X]", "stock.side[+Y]",
                                    "stock.side[-X]", "top_face.floor", "slot.floor", "slot.wall[-Y]", "slot.wall[+X]",
                                    "slot.wall[+Y]", "slot.wall[-X]"}));
}

CAD_TEST(runners) {
  CAD_CHECK(m::has_runner(m::OpKind::face_mill) && m::has_runner(m::OpKind::pocket) && m::has_runner(m::OpKind::hole));
  CAD_CHECK(m::has_runner(m::OpKind::extrude));
  for (const m::OpKind k : {m::OpKind::contour, m::OpKind::slot, m::OpKind::edge_break,
                            m::OpKind::revolve, m::OpKind::sweep, m::OpKind::loft, m::OpKind::shell,
                            m::OpKind::fillet, m::OpKind::chamfer, m::OpKind::boolean, m::OpKind::mirror})
    CAD_CHECK(!m::has_runner(k));
  // run_op dispatches on the kind: a pocket op given to run_op runs the pocket runner.
  const Parsed p = parse(head(kBlock) +
                         "  op pocket \"slot\" {\n"
                         "    setup top\n"
                         "    profile rect(center: (50, 30), size: (40, 12))\n"
                         "    depth 8\n"
                         "    corner_radius 3\n"
                         "  }\n"
                         "  op hole \"h\" {\n"
                         "    setup top\n"
                         "    type drilled\n"
                         "    diameter 6\n"
                         "    depth 5\n"
                         "    pattern grid(origin: (10, 10), pitch: (1, 1), count: (1, 1))\n"
                         "  }\n"
                         "}\n");
  CAD_REQUIRE(p.ok);
  const m::FileUnits u = m::file_units(p.tree, p.tree.root);
  const m::ParamsResult pr = m::collect_params(p.tree, p.tree.root);
  const m::SetupsResult su = m::collect_setups(p.tree, p.tree.root);
  const m::OpsResult os = m::collect_ops(p.tree, p.tree.root);
  CAD_REQUIRE(os.error == m::OpsError::none && os.ops.size() == 3u);
  m::OpContext ctx;
  ctx.tree = &p.tree;
  ctx.params = pr.params;
  ctx.file_factor = u.factor;
  ctx.setups = su.setups;
  ctx.tol = kTol;
  m::PartState s = m::stock_state(ops::make_stock({100.0, 60.0, 20.0}, kTol).body);
  CAD_REQUIRE(m::run_op(s, ctx, os.ops[0]).error == m::RunError::none);
  CAD_CHECK(s.names.size() == 6u && s.names[5] == "top_face.floor");
  CAD_REQUIRE(m::run_op(s, ctx, os.ops[1]).error == m::RunError::none);
  CAD_CHECK(s.names.size() == 15u && s.names[8] == "slot.corner[+X-Y]");
  CAD_REQUIRE(m::run_op(s, ctx, os.ops[2]).error == m::RunError::none);
  CAD_CHECK(s.names.size() == 17u && s.names[15] == "h.bore" && s.names[16] == "h.floor");
}

CAD_TEST(errors) {
  auto line = [](const Parsed& p, l::StmtId id) { return p.tree.statements[id].line; };
  {  // no units (and a bad parameter, and no process): units first
    const Parsed p = parse("part \"p\" {\n  param w = q * 2\n  setup top { access +Z }\n}\n");
    CAD_REQUIRE(p.ok);
    const m::BuildResult r = build(p);
    CAD_CHECK(r.error == m::BuildError::units && r.units == m::UnitsError::missing && r.stmt == 0u &&
              r.state.names.empty());
  }
  {  // a parameter that does not evaluate: the name it stopped at
    const Parsed p = parse("part \"p\" {\n  units mm\n  param w = q * 2\n}\n");
    CAD_REQUIRE(p.ok);
    const m::BuildResult r = build(p);
    CAD_CHECK(r.error == m::BuildError::params && r.params == m::ParamError::eval && line(p, r.stmt) == 3u);
    CAD_CHECK(r.expr != 0u && p.tree.exprs[r.expr].kind == l::ExprKind::Name && p.tree.exprs[r.expr].text == "q");
  }
  {  // a stock size of 0, and a bad setup name: the process first
    const Parsed p = parse("part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 0, 20) }\n"
                           "  setup Top { access +Z }\n}\n");
    CAD_REQUIRE(p.ok);
    const m::BuildResult r = build(p);
    CAD_CHECK(r.error == m::BuildError::process && r.process == m::ProcessError::not_positive && line(p, r.stmt) == 3u);
    CAD_CHECK(r.expr != 0u && p.tree.exprs[r.expr].line == 3u);
  }
  {  // no process: phase 1 has nothing to start from
    const Parsed p = parse("part \"p\" {\n  units mm\n  setup top { access +Z }\n}\n");
    CAD_REQUIRE(p.ok);
    const m::BuildResult r = build(p);
    CAD_CHECK(r.error == m::BuildError::no_process && r.stmt == p.tree.root && r.state.names.empty());
  }
  {  // a bad setup name, and a duplicate op: setups first
    const Parsed p = parse("part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n"
                           "  setup Top { access +Z }\n"
                           "  op face_mill \"a\" {\n    setup Top\n    depth 1\n  }\n"
                           "  op face_mill \"a\" {\n    setup Top\n    depth 1\n  }\n}\n");
    CAD_REQUIRE(p.ok);
    const m::BuildResult r = build(p);
    CAD_CHECK(r.error == m::BuildError::setups && r.setups == m::SetupsError::bad_name && line(p, r.stmt) == 4u);
  }
  {  // a duplicate op name
    const Parsed p = parse(head(kBlock) + "  op pocket \"top_face\" {\n    setup top\n  }\n}\n");
    CAD_REQUIRE(p.ok);
    const m::BuildResult r = build(p);
    CAD_CHECK(r.error == m::BuildError::ops && r.ops == m::OpsError::duplicate && line(p, r.stmt) == 9u &&
              r.state.names.empty());
  }
  {  // an op with no runner, in a file whose stock is too thin: the runner check comes first, and no
     // op runs
    const Parsed p = parse(head("block(100, 60, 0.000001)") + "  op revolve \"e\" {\n  }\n}\n");
    CAD_REQUIRE(p.ok);
    const m::BuildResult r = build(p);
    CAD_CHECK(r.error == m::BuildError::unsupported && r.op == 1u && line(p, r.stmt) == 9u && r.state.names.empty());
  }
  {  // a stock thinner than twice the tolerance
    const Parsed p = parse(head("block(100, 60, 0.000001)") + "}\n");
    CAD_REQUIRE(p.ok);
    const m::BuildResult r = build(p);
    CAD_CHECK(r.error == m::BuildError::stock && r.stock == ops::StockError::too_thin && line(p, r.stmt) == 3u &&
              p.tree.statements[r.stmt].keyword == "process" && r.state.names.empty());
  }
  {  // the second op fails: the state is the part after the first, and run holds the runner's result
    const Parsed p = parse(head(kBlock) +
                           "  op pocket \"deep\" {\n"     // 9
                           "    setup top\n"
                           "    profile rect(center: (50, 30), size: (40, 12))\n"
                           "    depth 25\n"
                           "  }\n"
                           "  op pocket \"never\" {\n"
                           "  }\n"
                           "}\n");
    CAD_REQUIRE(p.ok);
    const m::BuildResult r = build(p);
    CAD_CHECK(r.error == m::BuildError::op && r.op == 1u && line(p, r.stmt) == 9u);
    CAD_CHECK(r.run.error == m::RunError::op && r.run.op_error == static_cast<std::uint8_t>(ops::PocketError::too_deep) &&
              r.run.stmt == r.stmt);
    CAD_CHECK((r.state.names == Names{"stock.bottom", "stock.side[-Y]", "stock.side[+X]", "stock.side[+Y]",
                                      "stock.side[-X]", "top_face.floor"}));
    CAD_CHECK(t::check_topology(r.state.body).empty());
  }
  {  // a hole op with no type: run holds the runner's error
    const Parsed p = parse(head(kBlock) + "  op hole \"h\" {\n    setup top\n  }\n}\n");
    CAD_REQUIRE(p.ok);
    const m::BuildResult r = build(p);
    CAD_CHECK(r.error == m::BuildError::op && r.op == 1u && r.run.error == m::RunError::hole_type);
    CAD_CHECK(r.state.names.size() == 6u && r.state.names[5] == "top_face.floor");
  }
}
