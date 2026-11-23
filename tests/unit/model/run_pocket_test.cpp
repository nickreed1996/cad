// run_pocket_test.cpp — acceptance tests for T-139: recess_names and run_pocket in
// cad/model/run_pocket.hpp.
//
// - bracket: SPEC §0's cable_slot (corner_radius 3, given by a parameter) after top_face: the floor at
//   z = 11, the walls and the corner cylinders of radius 3 named cable_slot.floor, .wall[-Y],
//   .corner[+X-Y], ... in the recess's face order; top_face.floor keeps its name;
// - the same pocket without corner_radius: the boolean pocket with square corners and its names;
// - a rounded pocket from -Y into a side face: corner names use the two axes other than the access
//   axis (corner[+X-Z]);
// - recess_names on its own;
// - errors, each with the statement (and expression) it names and the state unchanged: setup, profile
//   (missing, unknown shape), depth (missing, checked before corner_radius), corner_radius (zero,
//   twice), the boolean pocket (too deep), the recess (too round, crossing an edge).
#include "cad/model/run_pocket.hpp"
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
#include "cad/model/op_list.hpp"
#include "cad/model/params.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/model/setups.hpp"
#include "cad/model/units.hpp"
#include "cad/ops/pocket.hpp"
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
    "  param r = 3mm\n"                                       // 3
    "  process mill_3axis { stock block(100, 60, 20) }\n"     // 4
    "  setup top { access +Z }\n"                             // 5
    "  setup front { access -Y }\n"                           // 6
    "  op face_mill \"top_face\" {\n"                         // 7
    "    setup top\n"                                         // 8
    "    depth 1\n"                                           // 9
    "  }\n";                                                  // 10

const Names kMilled = {"stock.bottom", "stock.side[-Y]", "stock.side[+X]", "stock.side[+Y]", "stock.side[-X]",
                       "top_face.floor"};

}  // namespace

CAD_TEST(bracket_rounded) {
  const Parsed p = parse(std::string(kHead) +
                         "  op pocket \"cable_slot\" {\n"
                         "    setup top\n"
                         "    profile rect(center: (50, 30), size: (40, 12))\n"
                         "    depth 8\n"
                         "    corner_radius r\n"
                         "  }\n"
                         "}\n");
  CAD_REQUIRE(p.ok && p.ops.ops.size() == 2u);
  const m::OpContext ctx = context(p);
  m::PartState s = milled(p, ctx);
  CAD_REQUIRE(s.names == kMilled);
  const m::RunResult r = m::run_pocket(s, ctx, p.ops.ops[1]);
  CAD_REQUIRE(r.error == m::RunError::none);
  CAD_CHECK(r.op_error == 0u && r.stmt == 0u && r.expr == 0u && r.arg == m::ArgError::none &&
            r.profile == m::ProfileError::none);
  CAD_CHECK(t::check_topology(s.body).empty());
  const Names want = {"stock.bottom",           "stock.side[-Y]",          "stock.side[+X]",
                      "stock.side[+Y]",         "stock.side[-X]",          "top_face.floor",
                      "cable_slot.floor",       "cable_slot.wall[-Y]",     "cable_slot.corner[+X-Y]",
                      "cable_slot.wall[+X]",    "cable_slot.corner[+X+Y]", "cable_slot.wall[+Y]",
                      "cable_slot.corner[-X+Y]", "cable_slot.wall[-X]",    "cable_slot.corner[-X-Y]"};
  CAD_CHECK(s.names == want);
  CAD_REQUIRE(s.body.faces.size() == want.size());
  // The floor is 8 below the milled top; the corners are cylinders of radius r = 3.
  const t::Face& floor = s.body.faces[6];
  CAD_REQUIRE(floor.surface.kind == t::SurfaceKind::plane);
  CAD_CHECK(std::fabs(s.body.planes[floor.surface.index].origin.z - 11.0) < 1e-12);
  for (const std::size_t f : {std::size_t{8}, std::size_t{10}, std::size_t{12}, std::size_t{14}}) {
    const t::Face& c = s.body.faces[f];
    CAD_REQUIRE(c.surface.kind == t::SurfaceKind::cylinder);
    CAD_CHECK(std::fabs(s.body.cylinders[c.surface.index].radius - 3.0) < 1e-12);
  }
  for (const std::size_t f : {std::size_t{7}, std::size_t{9}, std::size_t{11}, std::size_t{13}})
    CAD_CHECK(s.body.faces[f].surface.kind == t::SurfaceKind::plane);
}

CAD_TEST(square_pocket) {
  const Parsed p = parse(std::string(kHead) +
                         "  op pocket \"sq\" {\n"
                         "    setup top\n"
                         "    profile rect(center: (50, 30), size: (40, 12))\n"
                         "    depth 8\n"
                         "  }\n"
                         "}\n");
  CAD_REQUIRE(p.ok && p.ops.ops.size() == 2u);
  const m::OpContext ctx = context(p);
  m::PartState s = milled(p, ctx);
  CAD_REQUIRE(s.names == kMilled);
  const m::RunResult r = m::run_pocket(s, ctx, p.ops.ops[1]);
  CAD_REQUIRE(r.error == m::RunError::none);
  CAD_CHECK(t::check_topology(s.body).empty());
  CAD_CHECK((s.names == Names{"stock.bottom", "stock.side[-Y]", "stock.side[+X]", "stock.side[+Y]", "stock.side[-X]",
                              "top_face.floor", "sq.floor", "sq.wall[-Y]", "sq.wall[+X]", "sq.wall[+Y]",
                              "sq.wall[-X]"}));
  // No cylinders: the boolean pocket has square corners.
  CAD_CHECK(s.body.cylinders.empty());
  const std::size_t f = index_of(s.names, "sq.floor");
  CAD_REQUIRE(f < s.body.faces.size());
  CAD_CHECK(std::fabs(s.body.planes[s.body.faces[f].surface.index].origin.z - 11.0) < 1e-12);
}

CAD_TEST(side_pocket) {
  // From -Y into stock.side[-Y]: the profile's u, v are part x, z (D-012), so the corners are named by
  // X and Z.
  const Parsed p = parse(std::string(kHead) +
                         "  op pocket \"side\" {\n"
                         "    setup front\n"
                         "    profile rect(center: (50, 10), size: (20, 8))\n"
                         "    depth 5\n"
                         "    corner_radius 2\n"
                         "  }\n"
                         "}\n");
  CAD_REQUIRE(p.ok && p.ops.ops.size() == 2u);
  const m::OpContext ctx = context(p);
  m::PartState s = milled(p, ctx);
  CAD_REQUIRE(s.names == kMilled);
  const m::RunResult r = m::run_pocket(s, ctx, p.ops.ops[1]);
  CAD_REQUIRE(r.error == m::RunError::none);
  CAD_CHECK(t::check_topology(s.body).empty());
  CAD_REQUIRE(s.names.size() == 15u);
  CAD_CHECK((Names(s.names.begin(), s.names.begin() + 6) == kMilled));
  for (const char* n : {"side.floor", "side.wall[+X]", "side.wall[-X]", "side.wall[+Z]", "side.wall[-Z]",
                        "side.corner[+X+Z]", "side.corner[+X-Z]", "side.corner[-X+Z]", "side.corner[-X-Z]"})
    CAD_CHECK(index_of(s.names, n) < s.names.size());
  // The floor is 5 into the body from y = 0.
  const std::size_t f = index_of(s.names, "side.floor");
  CAD_REQUIRE(f < s.body.faces.size());
  CAD_CHECK(std::fabs(s.body.planes[s.body.faces[f].surface.index].origin.y - 5.0) < 1e-12);
}

CAD_TEST(recess_names) {
  CAD_CHECK((m::recess_names(Names{"a", "b"}, "x", Names{"", "", "floor", "bore"}) ==
             Names{"a", "b", "x.floor", "x.bore"}));
  // Roles of the old faces are ignored: those faces keep their names.
  CAD_CHECK((m::recess_names(Names{"a", "b"}, "x", Names{"floor", "wall[+X]", "floor"}) == Names{"a", "b", "x.floor"}));
  CAD_CHECK((m::recess_names(Names{"a", "b"}, "x", Names{}) == Names{"a", "b"}));
  CAD_CHECK(m::recess_names(Names{}, "x", Names{}).empty());
}

CAD_TEST(errors) {
  const Parsed p = parse(std::string(kHead) +
                         "  op pocket \"a\" {\n"                                     // 11
                         "    profile rect(center: (50, 30), size: (40, 12))\n"
                         "    depth 8\n"
                         "  }\n"
                         "  op pocket \"b\" {\n"                                     // 15
                         "    setup top\n"
                         "    depth 8\n"
                         "  }\n"
                         "  op pocket \"c\" {\n"                                     // 19
                         "    setup top\n"
                         "    profile polygon(center: (50, 30), size: (40, 12))\n"  // 21
                         "    depth 8\n"
                         "  }\n"
                         "  op pocket \"d\" {\n"                                     // 24
                         "    setup top\n"
                         "    profile rect(center: (50, 30), size: (40, 12))\n"
                         "    corner_radius 0\n"
                         "  }\n"
                         "  op pocket \"e\" {\n"                                     // 29
                         "    setup top\n"
                         "    profile rect(center: (50, 30), size: (40, 12))\n"
                         "    depth 8\n"
                         "    corner_radius 0\n"                                     // 33
                         "  }\n"
                         "  op pocket \"f\" {\n"                                     // 35
                         "    setup top\n"
                         "    profile rect(center: (50, 30), size: (40, 12))\n"
                         "    depth 8\n"
                         "    corner_radius 3\n"
                         "    corner_radius 2\n"                                     // 40
                         "  }\n"
                         "  op pocket \"g\" {\n"                                     // 42
                         "    setup top\n"
                         "    profile rect(center: (50, 30), size: (40, 12))\n"
                         "    depth 25\n"
                         "  }\n"
                         "  op pocket \"h\" {\n"                                     // 47
                         "    setup top\n"
                         "    profile rect(center: (50, 30), size: (40, 12))\n"
                         "    depth 8\n"
                         "    corner_radius 6\n"
                         "  }\n"
                         "  op pocket \"i\" {\n"                                     // 53
                         "    setup top\n"
                         "    profile rect(center: (5, 30), size: (40, 12))\n"
                         "    depth 8\n"
                         "    corner_radius 3\n"
                         "  }\n"
                         "  op pocket \"j\" {\n"                                     // 59
                         "    setup top\n"
                         "  }\n"
                         "}\n");
  CAD_REQUIRE(p.ok && p.ops.ops.size() == 11u);
  const m::OpContext ctx = context(p);
  const m::PartState before = milled(p, ctx);
  CAD_REQUIRE(before.names == kMilled);
  auto run = [&](std::size_t k, m::PartState& s) { return m::run_pocket(s, ctx, p.ops.ops[k]); };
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
  {  // b: no profile (the profile is read before the depth)
    m::PartState s = before;
    const m::RunResult r = run(2, s);
    CAD_CHECK(r.error == m::RunError::profile && r.profile == m::ProfileError::missing &&
              r.stmt == p.ops.ops[2].stmt && r.expr == 0u && unchanged(s));
    CAD_CHECK(r.arg == m::ArgError::none);
  }
  {  // c: not a rect or a circle
    m::PartState s = before;
    const m::RunResult r = run(3, s);
    CAD_CHECK(r.error == m::RunError::profile && r.profile == m::ProfileError::unknown_shape && unchanged(s));
    CAD_CHECK(line(r.stmt) == 21u && r.expr != 0u && p.tree.exprs[r.expr].kind == l::ExprKind::Call);
  }
  {  // d: no depth, and a bad corner_radius: the depth is read first
    m::PartState s = before;
    const m::RunResult r = run(4, s);
    CAD_CHECK(r.error == m::RunError::argument && r.arg == m::ArgError::missing && r.stmt == p.ops.ops[4].stmt &&
              unchanged(s));
  }
  {  // e: corner_radius 0
    m::PartState s = before;
    const m::RunResult r = run(5, s);
    CAD_CHECK(r.error == m::RunError::argument && r.arg == m::ArgError::not_positive && unchanged(s));
    CAD_CHECK(line(r.stmt) == 33u && r.expr != 0u && p.tree.exprs[r.expr].line == 33u);
  }
  {  // f: corner_radius twice
    m::PartState s = before;
    const m::RunResult r = run(6, s);
    CAD_CHECK(r.error == m::RunError::argument && r.arg == m::ArgError::duplicate && line(r.stmt) == 40u &&
              unchanged(s));
  }
  {  // g: the boolean pocket fails
    m::PartState s = before;
    const m::RunResult r = run(7, s);
    CAD_CHECK(r.error == m::RunError::op && r.op_error == static_cast<std::uint8_t>(ops::PocketError::too_deep) &&
              r.stmt == p.ops.ops[7].stmt && r.expr == 0u && unchanged(s));
  }
  {  // h: corner_radius 6 on a 12 wide pocket: the ends would be full rounds
    m::PartState s = before;
    const m::RunResult r = run(8, s);
    CAD_CHECK(r.error == m::RunError::recess && r.op_error == static_cast<std::uint8_t>(ops::RecessOpError::ring) &&
              r.stmt == p.ops.ops[8].stmt && r.expr == 0u && unchanged(s));
  }
  {  // i: the rounded pocket runs off the -X side
    m::PartState s = before;
    const m::RunResult r = run(9, s);
    CAD_CHECK(r.error == m::RunError::recess &&
              r.op_error == static_cast<std::uint8_t>(ops::RecessOpError::placement) && r.stmt == p.ops.ops[9].stmt &&
              unchanged(s));
  }
  {  // j: no profile and no depth: the profile error comes first
    m::PartState s = before;
    const m::RunResult r = run(10, s);
    CAD_CHECK(r.error == m::RunError::profile && r.profile == m::ProfileError::missing && unchanged(s));
  }
}
