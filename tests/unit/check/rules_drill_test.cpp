// rules_drill_test.cpp — acceptance tests for T-250: the project drill table (D-017, SPEC §5.4):
// RuleSet::drills and the `drill <diameter>` statement of apply_rules (cad/check/rules.hpp).
//
// - no table by default; each `drill` adds one size in millimetres, in the order written, in the
//   file's units, with parameters and arithmetic in the value;
// - a size already in the table (within 1e-6 mm) is not added again, across levels too;
// - a project file and then a part's process block add up; tools and rules beside them still work;
// - every error with the statement and expression it names, and the rule set left unchanged.
#include "cad/check/rules.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <string_view>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/params.hpp"
#include "cad/model/units.hpp"

namespace ck = cad::check;
namespace l = cad::lang;
namespace m = cad::model;

namespace {

struct File {
  l::SyntaxTree tree;
  m::ParamsResult params;
  double factor = 1.0;
  bool ok = false;
};

File parse(std::string_view src) {
  File f;
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(src), f.tree, d)) return f;
  f.params = m::collect_params(f.tree, f.tree.root);
  const m::FileUnits u = m::file_units(f.tree, f.tree.root);
  f.factor = u.error == m::UnitsError::none ? u.factor : 1.0;
  f.ok = f.params.error == m::ParamError::none;
  return f;
}

// apply_rules on the root block of a rule file.
ck::RuleResult apply(const File& f, ck::RuleSet& r) {
  return ck::apply_rules(f.tree, f.tree.root, f.params.params, f.factor, r);
}

// apply_rules on the process block of a part file.
ck::RuleResult apply_process(const File& f, ck::RuleSet& r) {
  for (const l::StmtId id : f.tree.statements[f.tree.root].body)
    if (f.tree.statements[id].keyword == "process") return ck::apply_rules(f.tree, id, f.params.params, f.factor, r);
  return ck::RuleResult{ck::RuleError::bad_rule, m::ArgError::none, 0, 0};
}

bool is(const std::vector<double>& got, const std::vector<double>& want) {
  if (got.size() != want.size()) return false;
  for (std::size_t i = 0; i < got.size(); ++i)
    if (std::fabs(got[i] - want[i]) > 1e-12) return false;
  return true;
}

// The failure names a `drill` statement on `line`, and the expression at `column` (0: none).
bool at(const File& f, const ck::RuleResult& r, std::uint32_t line, std::uint32_t column) {
  if (r.stmt >= f.tree.statements.size() || f.tree.statements[r.stmt].keyword != "drill") return false;
  if (f.tree.statements[r.stmt].line != line) return false;
  if (column == 0) return r.expr == 0;
  return r.expr != 0 && r.expr < f.tree.exprs.size() && f.tree.exprs[r.expr].line == line &&
         f.tree.exprs[r.expr].column == column;
}

}  // namespace

CAD_TEST(the_table) {
  CAD_CHECK(ck::RuleSet{}.drills.empty());
  {
    const File f = parse("rules mill_3axis {\n  units mm\n  drill 3.3\n  drill 4.2mm\n  drill 0.25in\n  drill 2.5\n}\n");
    CAD_REQUIRE(f.ok);
    ck::RuleSet r;
    CAD_CHECK(apply(f, r).error == ck::RuleError::none);
    CAD_CHECK(is(r.drills, {3.3, 4.2, 6.35, 2.5}));   // the order written, not sorted
    // Nothing else moved.
    const ck::RuleSet d;
    CAD_CHECK(r.tools.empty() && std::fabs(r.min_wall - d.min_wall) < 1e-12 &&
              std::fabs(r.max_drill_depth_ratio - d.max_drill_depth_ratio) < 1e-12);
  }
  {  // a plain number is in the file's unit; a parameter and arithmetic in the value
    const File f = parse("rules mill_3axis {\n  units in\n  param step = 0.125\n  drill 0.5\n  drill step * 3\n"
                         "  drill 6mm\n}\n");
    CAD_REQUIRE(f.ok);
    ck::RuleSet r;
    CAD_CHECK(apply(f, r).error == ck::RuleError::none);
    CAD_CHECK(is(r.drills, {12.7, 9.525, 6.0}));
  }
  {  // no drill statement: the table stays empty
    const File f = parse("rules mill_3axis {\n  units mm\n  rule min_wall = 2\n}\n");
    CAD_REQUIRE(f.ok);
    ck::RuleSet r;
    CAD_CHECK(apply(f, r).error == ck::RuleError::none && r.drills.empty());
  }
}

CAD_TEST(a_size_is_listed_once) {
  // 6.35mm and 0.25in are the same drill; 5.0000005 is within 1e-6 of 5, 5.000002 is not.
  const File f = parse("rules mill_3axis {\n  units mm\n  drill 6.35\n  drill 5\n  drill 0.25in\n  drill 5.0000005\n"
                       "  drill 5.000002\n  drill 6.35\n}\n");
  CAD_REQUIRE(f.ok);
  ck::RuleSet r;
  CAD_CHECK(apply(f, r).error == ck::RuleError::none);
  CAD_REQUIRE(r.drills.size() == 3u);
  CAD_CHECK(is(r.drills, {6.35, 5.0, 5.000002}));
}

CAD_TEST(levels_add_up) {
  const File project = parse("rules mill_3axis {\n  units mm\n  tool \"6mm endmill\" { diameter 6; reach 20 }\n"
                             "  drill 3.3\n  drill 4.2\n  rule min_wall = 2\n}\n");
  const File part = parse("part \"p\" {\n  units mm\n  process mill_3axis {\n    stock block(100, 60, 20)\n"
                          "    drill 5\n    drill 3.3\n    rule min_floor = 1.5\n    drill 6.8\n  }\n}\n");
  CAD_REQUIRE(project.ok && part.ok);
  ck::RuleSet r;
  CAD_CHECK(apply(project, r).error == ck::RuleError::none);
  CAD_CHECK(is(r.drills, {3.3, 4.2}) && r.tools.size() == 1u);
  CAD_CHECK(apply_process(part, r).error == ck::RuleError::none);
  CAD_CHECK(is(r.drills, {3.3, 4.2, 5.0, 6.8}));
  CAD_CHECK(r.tools.size() == 1u && std::fabs(r.min_wall - 2.0) < 1e-12 && std::fabs(r.min_floor - 1.5) < 1e-12);
  // A drill statement inside a tool block is the tool's business, not a table entry.
  const File nested = parse("rules mill_3axis {\n  units mm\n  tool \"t\" {\n    diameter 6\n    reach 20\n    drill 9\n  }\n}\n");
  CAD_REQUIRE(nested.ok);
  ck::RuleSet n;
  CAD_CHECK(apply(nested, n).error == ck::RuleError::none && n.drills.empty() && n.tools.size() == 1u);
}

CAD_TEST(errors) {
  using E = ck::RuleError;
  const auto fails = [](std::string_view body, E e, std::uint32_t line, std::uint32_t column) {
    const File f = parse("rules mill_3axis {\n  units mm\n  drill 3.3\n" + std::string(body) + "}\n");
    if (!f.ok) return false;
    ck::RuleSet r;
    r.drills = {9.0};
    r.min_wall = 7.0;
    const ck::RuleResult x = apply(f, r);
    // The rule set is exactly as it was: not even the good `drill 3.3` before the bad one is kept.
    return x.error == e && at(f, x, line, column) && is(r.drills, {9.0}) && std::fabs(r.min_wall - 7.0) < 1e-12 &&
           x.arg == m::ArgError::none;
  };
  // The form: exactly one value, no `=`, no block. No expression is named.
  CAD_CHECK(fails("  drill\n", E::bad_drill, 4, 0));
  CAD_CHECK(fails("  drill 3 4\n", E::bad_drill, 4, 0));
  CAD_CHECK(fails("  drill size = 3\n", E::bad_drill, 4, 0));
  CAD_CHECK(fails("  drill 3 { }\n", E::bad_drill, 4, 0));
  // The value: the expression is named (column 9 of line 4).
  CAD_CHECK(fails("  drill nosuch\n", E::eval, 4, 9));
  CAD_CHECK(fails("  drill 30deg\n", E::not_length, 4, 9));
  CAD_CHECK(fails("  drill \"M5\"\n", E::eval, 4, 9));
  CAD_CHECK(fails("  drill 0\n", E::not_positive, 4, 9));
  CAD_CHECK(fails("  drill 2 - 5\n", E::not_positive, 4, 9));
  CAD_CHECK(fails("  drill 1 / 0\n", E::eval, 4, 9));
  // The first failure is the one reported: line 5's bad value is never reached.
  CAD_CHECK(fails("  drill 0\n  drill nosuch\n", E::not_positive, 4, 9));
  // A good drill after a bad rule: the rule's error, and the table untouched.
  {
    const File f = parse("rules mill_3axis {\n  units mm\n  rule min_walls = 2\n  drill 3.3\n}\n");
    CAD_REQUIRE(f.ok);
    ck::RuleSet r;
    CAD_CHECK(apply(f, r).error == E::unknown_rule && r.drills.empty());
  }
  // bad_drill is a new enumerator after the old ones, whose values do not move.
  CAD_CHECK(static_cast<int>(E::not_positive) == 8 && static_cast<int>(E::bad_drill) == 9);
}
