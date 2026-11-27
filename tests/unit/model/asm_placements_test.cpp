// asm_placements_test.cpp — acceptance tests for T-340: where every instance of an assembly is
// (cad/model/asm_placements.hpp: place_instances, place_error_name, placements_message; SPEC §6.1,
// D-032, D-038).
//
// - an assembly with no `units` statement is in millimetres; with one, plain numbers are in it;
// - the assembly's params may be used in at(...) and rotate(...);
// - one transform per instance, in instance order;
// - the first failure — units, then params, then the instances in order — with its step, its
//   error, the statement and the expression at fault, and no transforms;
// - the names and the message of each failure.
#include "cad/model/asm_placements.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/ast.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/math/transform.hpp"
#include "cad/model/asm_instances.hpp"
#include "cad/model/asm_place.hpp"
#include "cad/model/asm_uses.hpp"
#include "cad/model/params.hpp"
#include "cad/model/units.hpp"

namespace l = cad::lang;
namespace m = cad::model;
using S = m::AsmPlaceStep;

namespace {

struct Got {
  l::SyntaxTree t;
  std::vector<m::InstanceRecord> instances;
  m::AsmPlacements p;
};

// `body` between the braces of an assembly that uses part b.
Got run(std::string_view body) {
  Got g;
  const std::string src = "assembly \"a\" {\n  use part b from \"b.part\"\n" + std::string(body) + "}\n";
  std::vector<l::Diagnostic> d;
  CAD_REQUIRE(l::parse_file(l::tokenize(src), g.t, d));
  const m::UsesResult u = m::collect_uses(g.t, g.t.root);
  const m::InstancesResult in = m::collect_instances(g.t, g.t.root, u.uses);
  CAD_REQUIRE(in.error == m::InstancesError::none);
  g.instances = in.instances;
  g.p = m::place_instances(g.t, g.t.root, g.instances);
  return g;
}

bool at(const cad::math::Transform& tr, double x, double y, double z) {
  return tr.translation.x == x && tr.translation.y == y && tr.translation.z == z;
}

// The line of statement s / expression e of the tree (the assembly line is 1, the use line 2).
std::size_t stmt_line(const Got& g) { return g.t.statements[static_cast<std::size_t>(g.p.stmt)].line; }
std::size_t expr_column(const Got& g) { return g.t.exprs[static_cast<std::size_t>(g.p.expr)].column; }

bool clean(const m::AsmPlacements& p) {
  return p.step == S::none && p.units == m::UnitsError::none && p.params == m::ParamError::none &&
         p.place == m::PlaceError::none && p.stmt == 0 && p.expr == 0;
}

}  // namespace

CAD_TEST(the_enum_and_the_default) {
  CAD_CHECK(static_cast<int>(S::none) == 0 && static_cast<int>(S::units) == 1 && static_cast<int>(S::params) == 2 &&
            static_cast<int>(S::place) == 3);
  const m::AsmPlacements p;
  CAD_CHECK(clean(p) && p.factor == 1.0 && p.at.empty());
}

CAD_TEST(no_units_is_millimetres) {
  const Got g = run("  instance b \"left\" at(0, 0, 0)\n"
                    "  instance b \"right\" at(200, 0, 0) rotate(Z, 180deg)\n"
                    "  instance b \"top\" at(1, 2cm, 1in)\n");
  CAD_CHECK(clean(g.p) && g.p.factor == 1.0);
  CAD_REQUIRE(g.p.at.size() == 3u);
  CAD_CHECK(at(g.p.at[0], 0, 0, 0) && g.p.at[0].linear.m[0][0] == 1.0);
  CAD_CHECK(at(g.p.at[1], 200, 0, 0) && g.p.at[1].linear.m[0][0] == -1.0 && g.p.at[1].linear.m[1][1] == -1.0 &&
            g.p.at[1].linear.m[2][2] == 1.0 && g.p.at[1].linear.m[0][1] == 0.0);
  CAD_CHECK(at(g.p.at[2], 1, 20, 25.4));

  const Got none = run("");
  CAD_CHECK(clean(none.p) && none.p.at.empty());
}

CAD_TEST(units_and_params) {
  // Plain numbers are in the file's unit; a number with its own unit is not scaled again.
  const Got g = run("  units cm\n  instance b \"i\" at(1, 2mm, 3)\n");
  CAD_CHECK(clean(g.p) && g.p.factor == 10.0);
  CAD_REQUIRE(g.p.at.size() == 1u);
  CAD_CHECK(at(g.p.at[0], 10, 2, 30));

  const Got p = run("  param gap = 40\n  param turn = 90deg\n  instance b \"i\" at(gap, 0, gap / 2) rotate(Z, turn)\n"
                    "  instance b \"j\" at(0, gap * 2, 0)\n");
  CAD_CHECK(clean(p.p));
  CAD_REQUIRE(p.p.at.size() == 2u);
  CAD_CHECK(at(p.p.at[0], 40, 0, 20) && p.p.at[0].linear.m[0][0] == 0.0 && p.p.at[0].linear.m[1][0] == 1.0 &&
            p.p.at[0].linear.m[0][1] == -1.0);
  CAD_CHECK(at(p.p.at[1], 0, 80, 0));
}

CAD_TEST(a_bad_units_statement) {
  const Got dup = run("  units mm\n  instance b \"i\" at(0, 0, 0)\n  units cm\n");   // lines 3, 4, 5
  CAD_CHECK(dup.p.step == S::units && dup.p.units == m::UnitsError::duplicate && stmt_line(dup) == 5u);
  CAD_CHECK(dup.p.at.empty() && dup.p.expr == 0 && dup.p.params == m::ParamError::none &&
            dup.p.place == m::PlaceError::none);
  CAD_CHECK(m::placements_message(dup.p) == "units: duplicate");

  const Got deg = run("  units deg\n  instance b \"i\" at(0, 0, 0)\n");
  CAD_CHECK(deg.p.step == S::units && deg.p.units == m::UnitsError::not_length && stmt_line(deg) == 3u &&
            deg.p.at.empty());
  CAD_CHECK(m::placements_message(deg.p) == "units: not_length");
  // Units are judged before params and instances.
  const Got both = run("  param w = q\n  instance b \"i\" at(zz, 0, 0)\n  units 5\n");
  CAD_CHECK(both.p.step == S::units && both.p.units == m::UnitsError::bad_form && stmt_line(both) == 5u);
}

CAD_TEST(a_bad_param) {
  const Got g = run("  param w = 2 * q\n  instance b \"i\" at(zz, 0, 0)\n");   // param on line 3
  CAD_CHECK(g.p.step == S::params && g.p.params == m::ParamError::eval && stmt_line(g) == 3u && g.p.at.empty());
  CAD_CHECK(g.p.expr != 0 && expr_column(g) == 17u);
  CAD_CHECK(g.p.units == m::UnitsError::none && g.p.place == m::PlaceError::none);
  CAD_CHECK(m::placements_message(g.p) == "param: eval");

  const Got dup = run("  param w = 1\n  param w = 2\n  instance b \"i\" at(0, 0, 0)\n");
  CAD_CHECK(dup.p.step == S::params && dup.p.params == m::ParamError::duplicate && stmt_line(dup) == 4u &&
            dup.p.expr == 0);
  CAD_CHECK(m::placements_message(dup.p) == "param: duplicate");
}

CAD_TEST(a_bad_instance) {
  // The second instance is at fault: nothing is returned, not the first one's transform either.
  const Got g = run("  instance b \"i\" at(1, 2, 3)\n"               // 3
                    "  instance b \"j\" at(0, 0, 0) rotate(Z, 90)\n"  // 4: a plain number is not an angle
                    "  instance b \"k\" at(zz, 0, 0)\n");             // 5
  CAD_CHECK(g.p.step == S::place && g.p.place == m::PlaceError::not_angle && stmt_line(g) == 4u && g.p.at.empty());
  CAD_CHECK(g.p.stmt == g.instances[1].stmt && g.p.expr == g.instances[1].angle);
  CAD_CHECK(g.p.units == m::UnitsError::none && g.p.params == m::ParamError::none);
  CAD_CHECK(m::placements_message(g.p) == "instance: not_angle");

  const Got e = run("  instance b \"i\" at(1, zz, 3)\n");
  CAD_CHECK(e.p.step == S::place && e.p.place == m::PlaceError::eval && e.p.expr == e.instances[0].at[1]);
  CAD_CHECK(m::placements_message(e.p) == "instance: eval");

  const Got n = run("  instance b \"i\" at(1, 2, 30deg)\n");
  CAD_CHECK(n.p.step == S::place && n.p.place == m::PlaceError::not_length && n.p.expr == n.instances[0].at[2]);
  CAD_CHECK(m::placements_message(n.p) == "instance: not_length");
}

CAD_TEST(the_names) {
  CAD_CHECK(m::place_error_name(m::PlaceError::none) == "none" && m::place_error_name(m::PlaceError::eval) == "eval");
  CAD_CHECK(m::place_error_name(m::PlaceError::not_length) == "not_length" &&
            m::place_error_name(m::PlaceError::not_angle) == "not_angle");
  CAD_CHECK(m::place_error_name(static_cast<m::PlaceError>(4)) == "unknown" &&
            m::place_error_name(static_cast<m::PlaceError>(255)) == "unknown");
  CAD_CHECK(m::placements_message(m::AsmPlacements{}) == "");
}
