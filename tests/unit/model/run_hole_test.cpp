// run_hole_test.cpp — acceptance tests for T-140: instance_name and run_hole in
// cad/model/run_hole.hpp.
//
// - bracket: all of SPEC §0 (top_face, cable_slot, mount[1..4]): the four tapped M5x0.8 holes use the
//   4.2 tap drill (radius 2.1), sit at (10, 10), (90, 10), (10, 50), (90, 50) in that order with floors
//   at z = 9, and are named mount[1].bore, mount[1].floor, ..., mount[4].floor after the earlier names;
// - a drilled hole without a range (one instance, the op's own name) and a range not starting at 1;
// - instance_name on its own;
// - errors, each with the statement (and expression or instance) it names and the state unchanged:
//   setup, type (missing, unknown thread; read before the depth), depth (read before the pattern),
//   pattern (missing), count (range 1..3 for four points; no range for two points), and a hole that
//   fails on the second instance (the first is not kept).
#include "cad/model/run_hole.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/hole.hpp"
#include "cad/model/op_list.hpp"
#include "cad/model/params.hpp"
#include "cad/model/pattern.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/model/run_pocket.hpp"
#include "cad/model/setups.hpp"
#include "cad/model/units.hpp"
#include "cad/ops/recess_op.hpp"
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
  m::ParamsResult params;
  m::FileUnits units;
  m::SetupsResult setups;
  m::OpsResult ops;
  bool ok = false;
};

Parsed parse(std::string_view src) {
  Parsed p;
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(src), p.tree, d) || p.tree.statements.empty()) return p;
  const l::StmtId part = p.tree.root;
  p.params = m::collect_params(p.tree, part);
  p.units = m::file_units(p.tree, part);
  p.setups = m::collect_setups(p.tree, part);
  p.ops = m::collect_ops(p.tree, part);
  p.ok = p.params.error == m::ParamError::none && p.units.error == m::UnitsError::none &&
         p.setups.error == m::SetupsError::none && p.ops.error == m::OpsError::none;
  return p;
}

m::OpContext context(const Parsed& p) {
  m::OpContext c;
  c.tree = &p.tree;
  c.params = std::span<const m::Param>(p.params.params.data(), p.params.params.size());
  c.file_factor = p.units.factor;
  c.setups = std::span<const m::SetupRecord>(p.setups.setups.data(), p.setups.setups.size());
  c.tol = kTol;
  return c;
}

// The stock after SPEC §0's top_face (ops[0] of every file below).
m::PartState milled(const Parsed& p, const m::OpContext& ctx) {
  m::PartState s = m::stock_state(ops::make_stock({100.0, 60.0, 20.0}, kTol).body);
  const m::RunResult r = m::run_face_mill(s, ctx, p.ops.ops[0]);
  if (r.error != m::RunError::none) s.names.clear();
  return s;
}

std::size_t index_of(const Names& names, std::string_view name) {
  for (std::size_t f = 0; f < names.size(); ++f)
    if (names[f] == name) return f;
  return names.size();
}

const char* kHead =
    "part \"bracket\" {\n"                                    // 1
    "  units mm\n"                                            // 2
    "  process mill_3axis { stock block(100, 60, 20) }\n"     // 3
    "  setup top { access +Z }\n"                             // 4
    "  op face_mill \"top_face\" {\n"                         // 5
    "    setup top\n"                                         // 6
    "    depth 1\n"                                           // 7
    "  }\n";                                                  // 8

const Names kMilled = {"stock.bottom", "stock.side[-Y]", "stock.side[+X]", "stock.side[+Y]", "stock.side[-X]",
                       "top_face.floor"};

}  // namespace

CAD_TEST(bracket) {
  const Parsed p = parse(std::string(kHead) +
                         "  op pocket \"cable_slot\" {\n"
                         "    setup top\n"
                         "    profile rect(center: (50, 30), size: (40, 12))\n"
                         "    depth 8\n"
                         "    corner_radius 3\n"
                         "  }\n"
                         "  op hole \"mount[1..4]\" {\n"
                         "    setup top\n"
                         "    type tapped \"M5x0.8\"\n"
                         "    depth 10\n"
                         "    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))\n"
                         "  }\n"
                         "}\n");
  CAD_REQUIRE(p.ok && p.ops.ops.size() == 3u);
  const m::OpContext ctx = context(p);
  m::PartState s = milled(p, ctx);
  CAD_REQUIRE(s.names == kMilled);
  CAD_REQUIRE(m::run_pocket(s, ctx, p.ops.ops[1]).error == m::RunError::none);
  CAD_REQUIRE(s.names.size() == 15u);
  const Names after_pocket = s.names;
  const m::RunResult r = m::run_hole(s, ctx, p.ops.ops[2]);
  CAD_REQUIRE(r.error == m::RunError::none);
  CAD_CHECK(r.stmt == 0u && r.expr == 0u && r.instance == 0u && r.op_error == 0u && r.hole == m::HoleError::none &&
            r.pattern == m::PatternError::none);
  CAD_CHECK(t::check_topology(s.body).empty());
  Names want = after_pocket;
  for (const char* n : {"mount[1].bore", "mount[1].floor", "mount[2].bore", "mount[2].floor", "mount[3].bore",
                        "mount[3].floor", "mount[4].bore", "mount[4].floor"})
    want.push_back(n);
  CAD_CHECK(s.names == want);
  CAD_REQUIRE(s.body.faces.size() == want.size());
  const double xs[4] = {10.0, 90.0, 10.0, 90.0};
  const double ys[4] = {10.0, 10.0, 50.0, 50.0};
  for (std::size_t k = 0; k < 4; ++k) {
    const t::Face& bore = s.body.faces[15 + 2 * k];
    const t::Face& floor = s.body.faces[16 + 2 * k];
    CAD_REQUIRE(bore.surface.kind == t::SurfaceKind::cylinder && floor.surface.kind == t::SurfaceKind::plane);
    const cad::geom::Cylinder& c = s.body.cylinders[bore.surface.index];
    CAD_CHECK(std::fabs(c.radius - 2.1) < 1e-12);
    CAD_CHECK(std::fabs(c.frame.origin.x - xs[k]) < 1e-12 && std::fabs(c.frame.origin.y - ys[k]) < 1e-12);
    CAD_CHECK(std::fabs(s.body.planes[floor.surface.index].origin.z - 9.0) < 1e-12);
  }
}

CAD_TEST(drilled_and_ranges) {
  const Parsed p = parse(std::string(kHead) +
                         "  op hole \"pin\" {\n"
                         "    setup top\n"
                         "    type drilled\n"
                         "    diameter 6\n"
                         "    depth 5\n"
                         "    pattern grid(origin: (50, 30), pitch: (1, 1), count: (1, 1))\n"
                         "  }\n"
                         "  op hole \"h[3..4]\" {\n"
                         "    setup top\n"
                         "    type drilled\n"
                         "    diameter 4\n"
                         "    depth 2\n"
                         "    pattern grid(origin: (20, 20), pitch: (60, 1), count: (2, 1))\n"
                         "  }\n"
                         "}\n");
  CAD_REQUIRE(p.ok && p.ops.ops.size() == 3u);
  const m::OpContext ctx = context(p);
  m::PartState s = milled(p, ctx);
  CAD_REQUIRE(s.names == kMilled);
  CAD_REQUIRE(m::run_hole(s, ctx, p.ops.ops[1]).error == m::RunError::none);
  CAD_REQUIRE(m::run_hole(s, ctx, p.ops.ops[2]).error == m::RunError::none);
  CAD_CHECK(t::check_topology(s.body).empty());
  Names want = kMilled;
  for (const char* n : {"pin.bore", "pin.floor", "h[3].bore", "h[3].floor", "h[4].bore", "h[4].floor"})
    want.push_back(n);
  CAD_CHECK(s.names == want);
  CAD_REQUIRE(s.body.faces.size() == want.size());
  const t::Face& pin = s.body.faces[index_of(s.names, "pin.bore")];
  CAD_REQUIRE(pin.surface.kind == t::SurfaceKind::cylinder);
  CAD_CHECK(std::fabs(s.body.cylinders[pin.surface.index].radius - 3.0) < 1e-12);
  const t::Face& pin_floor = s.body.faces[index_of(s.names, "pin.floor")];
  CAD_CHECK(std::fabs(s.body.planes[pin_floor.surface.index].origin.z - 14.0) < 1e-12);
  const t::Face& h4 = s.body.faces[index_of(s.names, "h[4].bore")];
  CAD_REQUIRE(h4.surface.kind == t::SurfaceKind::cylinder);
  CAD_CHECK(std::fabs(s.body.cylinders[h4.surface.index].radius - 2.0) < 1e-12);
  CAD_CHECK(std::fabs(s.body.cylinders[h4.surface.index].frame.origin.x - 80.0) < 1e-12);
}

CAD_TEST(instance_name) {
  m::OpRecord op;
  op.name = "mount";
  op.pattern = true;
  op.first = 1;
  op.last = 4;
  CAD_CHECK(m::instance_name(op, 0) == "mount[1]");
  CAD_CHECK(m::instance_name(op, 3) == "mount[4]");
  op.first = 7;
  op.last = 12;
  CAD_CHECK(m::instance_name(op, 5) == "mount[12]");
  op.pattern = false;
  op.first = 0;
  op.last = 0;
  CAD_CHECK(m::instance_name(op, 0) == "mount");
}

CAD_TEST(errors) {
  const Parsed p = parse(std::string(kHead) +
                         "  op hole \"a[1..4]\" {\n"                                  // 9
                         "    type tapped \"M5x0.8\"\n"
                         "    depth 10\n"
                         "    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))\n"
                         "  }\n"
                         "  op hole \"b[1..4]\" {\n"                                  // 14
                         "    setup top\n"
                         "    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))\n"
                         "  }\n"
                         "  op hole \"c[1..4]\" {\n"                                  // 18
                         "    setup top\n"
                         "    type tapped \"M5x0.7\"\n"                               // 20
                         "    depth 10\n"
                         "    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))\n"
                         "  }\n"
                         "  op hole \"d[1..4]\" {\n"                                  // 24
                         "    setup top\n"
                         "    type tapped \"M5x0.8\"\n"
                         "  }\n"
                         "  op hole \"e[1..4]\" {\n"                                  // 28
                         "    setup top\n"
                         "    type tapped \"M5x0.8\"\n"
                         "    depth 10\n"
                         "  }\n"
                         "  op hole \"f[1..3]\" {\n"                                  // 33
                         "    setup top\n"
                         "    type tapped \"M5x0.8\"\n"
                         "    depth 10\n"
                         "    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))\n"   // 37
                         "  }\n"
                         "  op hole \"g\" {\n"                                        // 39
                         "    setup top\n"
                         "    type tapped \"M5x0.8\"\n"
                         "    depth 10\n"
                         "    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 1))\n"   // 43
                         "  }\n"
                         "  op hole \"q[5..6]\" {\n"                                  // 45
                         "    setup top\n"
                         "    type tapped \"M5x0.8\"\n"
                         "    depth 10\n"
                         "    pattern grid(origin: (10, 10), pitch: (95, 40), count: (2, 1))\n"
                         "  }\n"
                         "}\n");
  CAD_REQUIRE(p.ok && p.ops.ops.size() == 9u);
  const m::OpContext ctx = context(p);
  const m::PartState before = milled(p, ctx);
  CAD_REQUIRE(before.names == kMilled);
  auto run = [&](std::size_t k, m::PartState& s) { return m::run_hole(s, ctx, p.ops.ops[k]); };
  auto unchanged = [&](const m::PartState& s) {
    return s.names == before.names && s.body.faces.size() == before.body.faces.size() &&
           s.body.vertices.size() == before.body.vertices.size() && s.body.edges.size() == before.body.edges.size();
  };
  auto line = [&](l::StmtId id) { return p.tree.statements[id].line; };
  {  // a: no setup
    m::PartState s = before;
    const m::RunResult r = run(1, s);
    CAD_CHECK(r.error == m::RunError::setup && r.arg == m::ArgError::missing && r.stmt == p.ops.ops[1].stmt && unchanged(s));
  }
  {  // b: no type and no depth: the type is read first
    m::PartState s = before;
    const m::RunResult r = run(2, s);
    CAD_CHECK(r.error == m::RunError::hole_type && r.hole == m::HoleError::missing_type &&
              r.stmt == p.ops.ops[2].stmt && r.expr == 0u && unchanged(s));
  }
  {  // c: a thread the table does not have
    m::PartState s = before;
    const m::RunResult r = run(3, s);
    CAD_CHECK(r.error == m::RunError::hole_type && r.hole == m::HoleError::unknown_thread && unchanged(s));
    CAD_CHECK(line(r.stmt) == 20u && r.expr != 0u && p.tree.exprs[r.expr].kind == l::ExprKind::String);
  }
  {  // d: no depth and no pattern: the depth is read first
    m::PartState s = before;
    const m::RunResult r = run(4, s);
    CAD_CHECK(r.error == m::RunError::argument && r.arg == m::ArgError::missing && r.stmt == p.ops.ops[4].stmt &&
              unchanged(s));
  }
  {  // e: no pattern
    m::PartState s = before;
    const m::RunResult r = run(5, s);
    CAD_CHECK(r.error == m::RunError::pattern && r.pattern == m::PatternError::missing &&
              r.stmt == p.ops.ops[5].stmt && unchanged(s));
  }
  {  // f: three names, four points
    m::PartState s = before;
    const m::RunResult r = run(6, s);
    CAD_CHECK(r.error == m::RunError::count && line(r.stmt) == 37u && r.expr == 0u && r.instance == 0u && unchanged(s));
  }
  {  // g: no range, two points
    m::PartState s = before;
    const m::RunResult r = run(7, s);
    CAD_CHECK(r.error == m::RunError::count && line(r.stmt) == 43u && unchanged(s));
  }
  {  // q: the second instance (q[6], at x = 105) is off the part; q[5] is not kept either
    m::PartState s = before;
    const m::RunResult r = run(8, s);
    CAD_CHECK(r.error == m::RunError::recess &&
              r.op_error == static_cast<std::uint8_t>(ops::RecessOpError::no_face) && r.instance == 6u &&
              r.stmt == p.ops.ops[8].stmt && unchanged(s));
  }
}
