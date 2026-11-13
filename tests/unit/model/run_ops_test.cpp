// run_ops_test.cpp — acceptance tests for T-136: PartState, OpContext, stock_state, prefixed,
// name_boolean_result and run_face_mill in cad/model/run_ops.hpp.
//
// - stock_state: the stock's six names;
// - bracket: SPEC §0's top_face op on the 100 x 60 x 20 stock: the body is face milled to z = 19 and
//   the names are the stock's five untouched faces and top_face.floor; a second face mill renames the
//   floor; an op from -Z mills the bottom;
// - name_boolean_result on a split (a slot across the top) and its carry error;
// - errors: setup (missing, unknown), depth (missing, not a length), the op (too deep), each with the
//   statement it names and the state unchanged.
#include "cad/model/run_ops.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/op_list.hpp"
#include "cad/model/params.hpp"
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

m::PartState stock() { return m::stock_state(ops::make_stock({100.0, 60.0, 20.0}, kTol).body); }

double top_z(const t::Body& b) {
  double z = -1e300;
  for (const t::Vertex& v : b.vertices)
    if (v.alive && v.point.z > z) z = v.point.z;
  return z;
}
double bottom_z(const t::Body& b) {
  double z = 1e300;
  for (const t::Vertex& v : b.vertices)
    if (v.alive && v.point.z < z) z = v.point.z;
  return z;
}

const char* kBracket =
    "part \"bracket\" {\n"
    "  units mm\n"
    "  process mill_3axis { stock block(100, 60, 20) }\n"
    "  setup top { access +Z }\n"
    "  setup under { access -Z }\n"
    "  op face_mill \"top_face\" {\n"
    "    setup top\n"
    "    depth 1\n"
    "  }\n"
    "  op face_mill \"again\" {\n"
    "    setup top\n"
    "    depth 0.5\n"
    "  }\n"
    "  op face_mill \"base\" {\n"
    "    setup under\n"
    "    depth 2\n"
    "  }\n"
    "}\n";

}  // namespace

CAD_TEST(stock_state) {
  const m::PartState s = stock();
  CAD_CHECK((s.names == Names{"stock.top", "stock.bottom", "stock.side[-Y]", "stock.side[+X]", "stock.side[+Y]",
                              "stock.side[-X]"}));
  CAD_CHECK(s.body.faces.size() == 6u);
  CAD_CHECK((m::prefixed("slot", {"", "floor", "", "wall[+X]"}) == Names{"", "slot.floor", "", "slot.wall[+X]"}));
  CAD_CHECK(m::prefixed("x", {}).empty());
}

CAD_TEST(bracket) {
  const Parsed p = parse(kBracket);
  CAD_REQUIRE(p.ok && p.ops.ops.size() == 3u);
  const m::OpContext ctx = context(p);
  m::PartState s = stock();
  const m::RunResult r = m::run_face_mill(s, ctx, p.ops.ops[0]);
  CAD_REQUIRE(r.error == m::RunError::none);
  // The fields for the later runners keep their defaults.
  CAD_CHECK(r.profile == m::ProfileError::none && r.pattern == m::PatternError::none && r.hole == m::HoleError::none);
  CAD_CHECK(r.arg == m::ArgError::none && r.op_error == 0u && r.carry == cad::naming::CarryError::none && r.instance == 0u);
  CAD_CHECK(t::check_topology(s.body).empty());
  CAD_CHECK(std::fabs(top_z(s.body) - 19.0) < 1e-12);
  CAD_CHECK((s.names == Names{"stock.bottom", "stock.side[-Y]", "stock.side[+X]", "stock.side[+Y]", "stock.side[-X]",
                              "top_face.floor"}));
  // Face milling again replaces the floor: the new cut face is again.floor.
  CAD_REQUIRE(m::run_face_mill(s, ctx, p.ops.ops[1]).error == m::RunError::none);
  CAD_CHECK(std::fabs(top_z(s.body) - 18.5) < 1e-12);
  CAD_CHECK((s.names == Names{"stock.bottom", "stock.side[-Y]", "stock.side[+X]", "stock.side[+Y]", "stock.side[-X]",
                              "again.floor"}));
  // From below.
  CAD_REQUIRE(m::run_face_mill(s, ctx, p.ops.ops[2]).error == m::RunError::none);
  CAD_CHECK(std::fabs(bottom_z(s.body) - 2.0) < 1e-12);
  CAD_CHECK(s.names.size() == 6u);
  std::size_t base = 0, again = 0, bottom = 0;
  for (const std::string& n : s.names) {
    base += n == "base.floor" ? 1u : 0u;
    again += n == "again.floor" ? 1u : 0u;
    bottom += n == "stock.bottom" ? 1u : 0u;
  }
  CAD_CHECK(base == 1u && again == 1u && bottom == 0u);
}

CAD_TEST(name_boolean_result) {
  // A slot right across the top splits stock.top in two (T-128's rule): the pieces gain the walls.
  const m::PartState s = stock();
  const ops::PocketResult r = ops::pocket(s.body, cad::math::Vec3{0.0, 0.0, 1.0}, {50.0, 30.0}, {20.0, 80.0}, 5.0, kTol);
  CAD_REQUIRE(r.error == ops::PocketError::none);
  const Names tool = m::prefixed("slot", {"", "floor", "wall[-Y]", "wall[+X]", "wall[+Y]", "wall[-X]"});
  const cad::naming::CarryResult c = m::name_boolean_result(s, r.body, r.source, tool);
  CAD_REQUIRE(c.error == cad::naming::CarryError::none && c.names.size() == r.body.faces.size());
  std::size_t pieces = 0;
  for (const std::string& n : c.names) {
    if (n == "stock.top{slot.wall[+X]}" || n == "stock.top{slot.wall[-X]}") ++pieces;
    CAD_CHECK(n != "stock.top");
  }
  CAD_CHECK(pieces == 2u);
  // A tool face with no name in the list: carry_names' error comes back, with no names.
  const Names unnamed = {"", "slot.floor"};
  const cad::naming::CarryResult e = m::name_boolean_result(s, r.body, r.source, unnamed);
  CAD_CHECK(e.error != cad::naming::CarryError::none && e.names.empty());
}

CAD_TEST(errors) {
  const Parsed p = parse(
      "part p {\n"                       // 1
      "  units mm\n"                     // 2
      "  setup top { access +Z }\n"      // 3
      "  op face_mill \"a\" {\n"         // 4
      "    depth 1\n"                    // 5
      "  }\n"
      "  op face_mill \"b\" {\n"         // 7
      "    setup side\n"                 // 8
      "    depth 1\n"
      "  }\n"
      "  op face_mill \"c\" {\n"         // 11
      "    setup top\n"
      "  }\n"
      "  op face_mill \"d\" {\n"         // 14
      "    setup top\n"
      "    depth 3deg\n"                 // 16
      "  }\n"
      "  op face_mill \"e\" {\n"         // 18
      "    setup top\n"
      "    depth 25\n"
      "  }\n"
      "}\n");
  CAD_REQUIRE(p.ok && p.ops.ops.size() == 5u);
  const m::OpContext ctx = context(p);
  const m::PartState before = stock();
  auto run = [&](std::size_t k, m::PartState& s) { return m::run_face_mill(s, ctx, p.ops.ops[k]); };
  auto unchanged = [&](const m::PartState& s) {
    return s.names == before.names && s.body.faces.size() == before.body.faces.size() &&
           s.body.vertices.size() == before.body.vertices.size();
  };
  {
    m::PartState s = stock();
    const m::RunResult r = run(0, s);
    CAD_CHECK(r.error == m::RunError::setup && r.arg == m::ArgError::missing && r.stmt == p.ops.ops[0].stmt && unchanged(s));
  }
  {
    m::PartState s = stock();
    const m::RunResult r = run(1, s);
    CAD_CHECK(r.error == m::RunError::setup && r.arg == m::ArgError::unknown_setup && unchanged(s));
    CAD_CHECK(p.tree.statements[r.stmt].keyword == "setup" && p.tree.statements[r.stmt].line == 8u);
  }
  {
    m::PartState s = stock();
    const m::RunResult r = run(2, s);
    CAD_CHECK(r.error == m::RunError::argument && r.arg == m::ArgError::missing && r.stmt == p.ops.ops[2].stmt && unchanged(s));
  }
  {
    m::PartState s = stock();
    const m::RunResult r = run(3, s);
    CAD_CHECK(r.error == m::RunError::argument && r.arg == m::ArgError::not_length && unchanged(s));
    CAD_CHECK(p.tree.statements[r.stmt].line == 16u && r.expr < p.tree.exprs.size() && p.tree.exprs[r.expr].line == 16u);
  }
  {
    m::PartState s = stock();
    const m::RunResult r = run(4, s);
    CAD_CHECK(r.error == m::RunError::op && r.op_error == static_cast<std::uint8_t>(ops::FaceMillError::too_deep) &&
              r.stmt == p.ops.ops[4].stmt && unchanged(s));
    CAD_CHECK(r.arg == m::ArgError::none && r.expr == 0u);
  }
}
