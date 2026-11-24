// hole_tap_table_test.cpp — acceptance tests for T-269: with a project tap table in the rule set
// (RuleSet::taps, D-018) hole_results gives every tapped hole a `tap_size` result saying whether
// its thread is one the project lists (cad/check/holes.hpp).
//
// - an empty table: no tap_size result at all, as before;
// - a table: tap_depth_ratio is followed by tap_size, naming the same bores; a listed thread passes
//   ("<name> in project table"), any other fails ("<name> not in project table");
// - the name is the thread's full name even when the op writes the coarse one;
// - measured and required are both the thread's major diameter;
// - drilled holes are not affected, and the drill table and the tap table do not mix.
#include "cad/check/holes.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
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

std::vector<ck::CheckResult> results(std::string_view body, const Names& taps, const std::vector<double>& drills = {}) {
  l::SyntaxTree tree;
  std::vector<l::Diagnostic> d;
  const std::string src = "part \"p\" {\n  units mm\n" + std::string(body) + "}\n";
  if (!l::parse_file(l::tokenize(src), tree, d)) return {};
  const m::ParamsResult params = m::collect_params(tree, tree.root);
  const m::FileUnits u = m::file_units(tree, tree.root);
  const m::OpsResult ops = m::collect_ops(tree, tree.root);
  if (params.error != m::ParamError::none || u.error != m::UnitsError::none || ops.error != m::OpsError::none) return {};
  ck::RuleSet rules;
  rules.taps = taps;
  rules.drills = drills;
  return ck::hole_results(tree, ops.ops, params.params, u.factor, rules);
}

std::string tapped(std::string_view name, std::string_view thread, std::string_view depth = "6") {
  return "  op hole \"" + std::string(name) + "\" {\n    type tapped \"" + std::string(thread) + "\"\n    depth " +
         std::string(depth) + "\n  }\n";
}

std::string drilled(std::string_view name, std::string_view diameter) {
  return "  op hole \"" + std::string(name) + "\" {\n    type drilled\n    diameter " + std::string(diameter) +
         "\n    depth 3\n  }\n";
}

bool near(double a, double b) { return std::fabs(a - b) < 1e-12; }

bool tap_is(const ck::CheckResult& r, double major, bool ok, std::string_view note) {
  return r.rule == "tap_size" && near(r.measured, major) && near(r.required, major) && r.ok == ok && r.note == note;
}

}  // namespace

CAD_TEST(no_table_no_result) {
  const std::vector<ck::CheckResult> r = results(tapped("a", "M5x0.8") + tapped("b", "M10x1.25"), {});
  CAD_REQUIRE(r.size() == 2u);
  CAD_CHECK(r[0].rule == "tap_depth_ratio" && r[1].rule == "tap_depth_ratio");
  // A drill table alone does not make one either.
  const std::vector<ck::CheckResult> q = results(tapped("a", "M5x0.8"), {}, {4.2});
  CAD_REQUIRE(q.size() == 1u);
  CAD_CHECK(q[0].rule == "tap_depth_ratio");
}

CAD_TEST(a_table_checks_every_tapped_hole) {
  const Names table = {"M4x0.7", "M5x0.8", "M10x1.5"};
  const std::vector<ck::CheckResult> r =
      results(tapped("a", "M5x0.8") + tapped("b", "M10x1.25") + tapped("c", "M10x1.5") + tapped("d", "M6x1") +
                  tapped("e[1..3]", "M8x1"),
              table);
  CAD_REQUIRE(r.size() == 10u);
  CAD_CHECK(tap_is(r[1], 5.0, true, "M5x0.8 in project table") && r[1].entities == Names{"a.bore"});
  // The same size in another pitch is another tap.
  CAD_CHECK(tap_is(r[3], 10.0, false, "M10x1.25 not in project table") && r[3].entities == Names{"b.bore"});
  CAD_CHECK(tap_is(r[5], 10.0, true, "M10x1.5 in project table"));
  CAD_CHECK(tap_is(r[7], 6.0, false, "M6x1 not in project table"));
  CAD_CHECK(tap_is(r[9], 8.0, false, "M8x1 not in project table") &&
            r[9].entities == Names({"e[1].bore", "e[2].bore", "e[3].bore"}));
  // The depth ratio results are where they were and as they were, with the same bores.
  for (std::size_t i = 0; i < r.size(); i += 2) {
    CAD_CHECK(r[i].rule == "tap_depth_ratio" && r[i].entities == r[i + 1].entities);
  }
  CAD_CHECK(near(r[0].measured, 6.0 / 5.0) && r[0].ok && r[0].note == "M5x0.8" && near(r[0].required, 3.0));
  CAD_CHECK(near(r[8].measured, 6.0 / 8.0) && r[8].note == "M8x1");
}

CAD_TEST(the_coarse_name_is_the_same_thread) {
  // The op may write "M5"; the table holds full names, and the note prints the full name.
  const std::vector<ck::CheckResult> r = results(tapped("a", "M5") + tapped("b", "M8") + tapped("c", "M8x1"), {"M5x0.8", "M8x1"});
  CAD_REQUIRE(r.size() == 6u);
  CAD_CHECK(tap_is(r[1], 5.0, true, "M5x0.8 in project table"));
  CAD_CHECK(tap_is(r[3], 8.0, false, "M8x1.25 not in project table"));   // M8 is M8x1.25, not M8x1
  CAD_CHECK(tap_is(r[5], 8.0, true, "M8x1 in project table"));
  // The table is compared by full name, exactly: an entry that is no full name matches nothing.
  const std::vector<ck::CheckResult> q = results(tapped("a", "M5"), {"M5", "m5x0.8", "M5x0.80"});
  CAD_REQUIRE(q.size() == 2u);
  CAD_CHECK(tap_is(q[1], 5.0, false, "M5x0.8 not in project table"));
  // Found wherever it is in the table.
  const std::vector<ck::CheckResult> w = results(tapped("a", "M24x2"), {"M3x0.5", "M4x0.7", "M24x3", "M24x2"});
  CAD_REQUIRE(w.size() == 2u);
  CAD_CHECK(tap_is(w[1], 24.0, true, "M24x2 in project table"));
}

CAD_TEST(a_failing_depth_still_gets_its_size_result) {
  // 20 deep in M5 is 4 > 3: the ratio fails, the size passes; each is its own result.
  const std::vector<ck::CheckResult> r = results(tapped("a", "M5x0.8", "20"), {"M5x0.8"});
  CAD_REQUIRE(r.size() == 2u);
  CAD_CHECK(r[0].rule == "tap_depth_ratio" && !r[0].ok && near(r[0].measured, 4.0));
  CAD_CHECK(tap_is(r[1], 5.0, true, "M5x0.8 in project table"));
}

CAD_TEST(drilled_holes_and_the_drill_table) {
  // A drilled hole gets no tap_size, a tapped one no drill_size; the order follows the ops.
  const std::vector<ck::CheckResult> r =
      results(drilled("d", "4.2") + tapped("t", "M5x0.8") + drilled("e", "5"), {"M6x1"}, {4.2});
  CAD_REQUIRE(r.size() == 6u);
  CAD_CHECK(r[0].rule == "drill_depth_ratio" && r[1].rule == "drill_size" && r[1].ok && r[1].note == "project table");
  CAD_CHECK(r[2].rule == "tap_depth_ratio" && tap_is(r[3], 5.0, false, "M5x0.8 not in project table") &&
            r[3].entities == Names{"t.bore"});
  CAD_CHECK(r[4].rule == "drill_depth_ratio" && r[5].rule == "drill_size" && !r[5].ok && r[5].entities == Names{"e.bore"});
  // An unreadable tapped op gives nothing, with or without a table.
  const std::vector<ck::CheckResult> q = results("  op hole \"x\" {\n    type tapped \"M5x0.8\"\n  }\n", {"M5x0.8"});
  CAD_CHECK(q.empty());
}
