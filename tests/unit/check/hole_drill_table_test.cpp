// hole_drill_table_test.cpp — acceptance tests for T-252: with a project drill table in the rule
// set (RuleSet::drills, D-017) hole_results checks a drilled hole's diameter against that table and
// not against the built-in sizes (cad/check/holes.hpp).
//
// - an empty table: the built-in check, as before;
// - a table: a listed size passes ("project table"), any other fails ("not in project table") even
//   when it is a standard metric or inch size, and `required` is the nearest listed size — the
//   first written when two are equally near;
// - a diameter within 1e-6 mm of a listed size is that size, one further off is not;
// - the depth ratio result and tapped holes are not affected.
#include "cad/check/holes.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <string>
#include <string_view>
#include <vector>

#include "cad/check/result.hpp"
#include "cad/check/rules.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/op_list.hpp"
#include "cad/model/params.hpp"
#include "cad/model/units.hpp"

namespace l = cad::lang;
namespace m = cad::model;
namespace ck = cad::check;
using Names = std::vector<std::string>;

namespace {

std::vector<ck::CheckResult> results(std::string_view body, const std::vector<double>& drills) {
  l::SyntaxTree tree;
  std::vector<l::Diagnostic> d;
  const std::string src = "part \"p\" {\n  units mm\n" + std::string(body) + "}\n";
  if (!l::parse_file(l::tokenize(src), tree, d)) return {};
  const m::ParamsResult params = m::collect_params(tree, tree.root);
  const m::FileUnits u = m::file_units(tree, tree.root);
  const m::OpsResult ops = m::collect_ops(tree, tree.root);
  if (params.error != m::ParamError::none || u.error != m::UnitsError::none || ops.error != m::OpsError::none) return {};
  ck::RuleSet rules;
  rules.drills = drills;
  return ck::hole_results(tree, ops.ops, params.params, u.factor, rules);
}

std::string hole(std::string_view name, std::string_view diameter) {
  return "  op hole \"" + std::string(name) + "\" {\n    type drilled\n    diameter " + std::string(diameter) +
         "\n    depth 3\n  }\n";
}

bool near(double a, double b) { return std::fabs(a - b) < 1e-9; }

bool size_is(const ck::CheckResult& r, double measured, double required, bool ok, std::string_view note) {
  return r.rule == "drill_size" && near(r.measured, measured) && near(r.required, required) && r.ok == ok && r.note == note;
}

}  // namespace

CAD_TEST(no_table_is_the_built_in_check) {
  const std::vector<ck::CheckResult> r = results(hole("a", "5") + hole("b", "5.05") + hole("c", "6.35"), {});
  CAD_REQUIRE(r.size() == 6u);
  CAD_CHECK(size_is(r[1], 5.0, 5.0, true, "metric") && size_is(r[3], 5.05, 5.1, false, "not standard") &&
            size_is(r[5], 6.35, 6.35, true, "inch"));
}

CAD_TEST(a_table_replaces_the_built_in_sizes) {
  const std::vector<double> table = {3.3, 4.2, 6.8, 5.05};
  const std::vector<ck::CheckResult> r =
      results(hole("a", "4.2") + hole("b", "5") + hole("c", "5.05") + hole("d", "6.35") + hole("e[1..2]", "20"), table);
  CAD_REQUIRE(r.size() == 10u);
  // Listed: passes, whatever the built-in table says about it (5.05 is not a standard size).
  CAD_CHECK(size_is(r[1], 4.2, 4.2, true, "project table") && r[1].entities == Names{"a.bore"});
  CAD_CHECK(size_is(r[5], 5.05, 5.05, true, "project table"));
  // Not listed: fails although 5 is a metric size and 6.35 an inch size; required is the nearest
  // listed size.
  CAD_CHECK(size_is(r[3], 5.0, 5.05, false, "not in project table"));
  CAD_CHECK(size_is(r[7], 6.35, 6.8, false, "not in project table"));
  CAD_CHECK(size_is(r[9], 20.0, 6.8, false, "not in project table") && r[9].entities == Names({"e[1].bore", "e[2].bore"}));
  // The depth ratio results are where they were and as they were.
  for (std::size_t i = 0; i < r.size(); i += 2) CAD_CHECK(r[i].rule == "drill_depth_ratio" && r[i].ok);
  CAD_CHECK(near(r[0].measured, 3.0 / 4.2) && r[0].note == "max_drill_depth_ratio");
}

CAD_TEST(nearest_and_ties) {
  // 5 is as far from 4 as from 6: the size written first wins, whichever it is.
  {
    const std::vector<ck::CheckResult> r = results(hole("a", "5"), {4.0, 6.0});
    CAD_REQUIRE(r.size() == 2u);
    CAD_CHECK(size_is(r[1], 5.0, 4.0, false, "not in project table"));
  }
  {
    const std::vector<ck::CheckResult> r = results(hole("a", "5"), {6.0, 4.0});
    CAD_REQUIRE(r.size() == 2u);
    CAD_CHECK(size_is(r[1], 5.0, 6.0, false, "not in project table"));
  }
  // The table need not be sorted: the nearest is found wherever it is.
  {
    const std::vector<ck::CheckResult> r = results(hole("a", "5.4") + hole("b", "1"), {10.0, 2.0, 5.5, 8.0, 5.0});
    CAD_REQUIRE(r.size() == 4u);
    CAD_CHECK(size_is(r[1], 5.4, 5.5, false, "not in project table") && size_is(r[3], 1.0, 2.0, false, "not in project table"));
  }
  // One size only.
  {
    const std::vector<ck::CheckResult> r = results(hole("a", "3") + hole("b", "3.3"), {3.3});
    CAD_REQUIRE(r.size() == 4u);
    CAD_CHECK(size_is(r[1], 3.0, 3.3, false, "not in project table") && size_is(r[3], 3.3, 3.3, true, "project table"));
  }
}

CAD_TEST(the_tolerance) {
  // Within 1e-6 mm of a listed size is that size; 2e-6 off is not.
  const std::vector<ck::CheckResult> r =
      results(hole("a", "6.3500005") + hole("b", "6.349998") + hole("c", "0.25in"), {6.35});
  CAD_REQUIRE(r.size() == 6u);
  CAD_CHECK(r[1].rule == "drill_size" && r[1].ok && r[1].note == "project table" && near(r[1].required, 6.35));
  CAD_CHECK(r[3].rule == "drill_size" && !r[3].ok && r[3].note == "not in project table" && near(r[3].required, 6.35));
  CAD_CHECK(size_is(r[5], 6.35, 6.35, true, "project table"));
}

CAD_TEST(tapped_holes_are_not_checked) {
  const std::vector<ck::CheckResult> r =
      results("  op hole \"t\" {\n    type tapped \"M5x0.8\"\n    depth 10\n  }\n" + hole("a", "4.2"), {4.2});
  CAD_REQUIRE(r.size() == 3u);
  CAD_CHECK(r[0].rule == "tap_depth_ratio" && r[1].rule == "drill_depth_ratio" && size_is(r[2], 4.2, 4.2, true, "project table"));
}
