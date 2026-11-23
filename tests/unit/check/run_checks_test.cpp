// run_checks_test.cpp — acceptance tests for T-159: op_of, op_accesses and run_checks in
// cad/check/run_checks.hpp (docs/algorithms/checks.md).
//
// - SPEC §0's bracket with the default rules: 8 corner results, 18 thickness results and 1 hole result,
//   all passing, in that order;
// - SPEC §5.5's tool "1/4in endmill" in the process block: the corners fail (required 3.175);
// - a project rule file under the part's process block (the part wins);
// - rule errors in the part or the project: no results, which file is reported;
// - corners are checked only against the setups of the ops that cut them: a second setup from +X adds
//   nothing for a pocket cut from +Z, but a square pocket cut from +X gets its four corners;
// - two setups on one axis (+Z, -Z) check its corners once;
// - op_of and op_accesses on their own.
#include "cad/check/run_checks.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <string>
#include <string_view>
#include <vector>

#include "cad/check/result.hpp"
#include "cad/check/rules.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/build.hpp"
#include "cad/model/op_list.hpp"
#include "cad/model/setups.hpp"

namespace ck = cad::check;
namespace l = cad::lang;
namespace m = cad::model;
using Names = std::vector<std::string>;

namespace {

struct Built {
  l::SyntaxTree tree;
  m::BuildResult build;
  bool ok = false;
};

// more: ops placed after top_face (before the curved ops: the planar boolean of a square pocket cannot
// cut a body that already has cylinder faces, booleans.md phase 2).
Built build(std::string_view process_extra, std::string_view more = "") {
  Built b;
  const std::string src = std::string(
                              "part \"b\" {\n  units mm\n  process mill_3axis {\n    stock block(100, 60, 20)\n") +
                          std::string(process_extra) +
                          "  }\n  setup top { access +Z }\n  setup side { access +X }\n  setup under { access -Z }\n"
                          "  op face_mill \"top_face\" {\n    setup top\n    depth 1\n  }\n" +
                          std::string(more) +
                          "  op pocket \"cable_slot\" {\n    setup top\n"
                          "    profile rect(center: (50, 30), size: (40, 12))\n    depth 8\n    corner_radius 3\n  }\n"
                          "  op hole \"mount[1..4]\" {\n    setup top\n    type tapped \"M5x0.8\"\n    depth 10\n"
                          "    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))\n  }\n}\n";
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(src), b.tree, d)) return b;
  b.build = m::build_part(b.tree, b.tree.root, 1e-6);
  b.ok = b.build.error == m::BuildError::none;
  return b;
}

bool near(double a, double c) { return std::fabs(a - c) < 1e-9; }

}  // namespace

CAD_TEST(op_names) {
  CAD_CHECK(ck::op_of("mount[3].bore") == "mount" && ck::op_of("top_face.floor{slot.wall[+X]}#1") == "top_face");
  CAD_CHECK(ck::op_of("cable_slot.corner[+X+Y]") == "cable_slot" && ck::op_of("x") == "x" && ck::op_of("").empty());
  const Built b = build("");
  CAD_REQUIRE(b.ok);
  const m::SetupsResult s = m::collect_setups(b.tree, b.tree.root);
  const m::OpsResult o = m::collect_ops(b.tree, b.tree.root);
  const std::vector<ck::OpAccess> a = ck::op_accesses(b.tree, o.ops, s.setups);
  CAD_REQUIRE(a.size() == 3u);
  CAD_CHECK(a[0].op == "top_face" && a[1].op == "cable_slot" && a[2].op == "mount");
  CAD_CHECK(near(a[2].access.z, 1.0) && near(a[2].access.x, 0.0));
}

CAD_TEST(bracket_defaults) {
  const Built b = build("");
  CAD_REQUIRE(b.ok);
  const ck::ChecksRun r = ck::run_checks(b.tree, b.build.state, nullptr);
  CAD_REQUIRE(r.rules_ok);
  CAD_CHECK(r.ok && !r.project && r.rules.tools.empty() && near(r.rules.min_wall, 1.0));
  CAD_REQUIRE(r.results.size() == 45u);
  for (std::size_t k = 0; k < 8; ++k) CAD_CHECK(r.results[k].rule == (k % 2 == 0 ? "corner_radius" : "corner_depth_ratio"));
  // Check 2 (T-233): one reach result per face an op cut, in face index order, between the corner
  // rules and the thicknesses.
  for (std::size_t k = 8; k < 26; ++k) CAD_CHECK(r.results[k].rule == "reach" && r.results[k].note == "access");
  CAD_CHECK(r.results[8].entities == Names{"top_face.floor"} && r.results[25].entities == Names{"mount[4].floor"});
  for (std::size_t k = 26; k < 44; ++k) CAD_CHECK(r.results[k].rule.ends_with("_thickness"));
  CAD_CHECK(r.results[44].rule == "tap_depth_ratio");
  for (const ck::CheckResult& c : r.results) CAD_CHECK(c.ok);
}

CAD_TEST(spec_tool) {
  const Built b = build("    tool \"1/4in endmill\" { diameter 6.35mm; reach 25mm }\n");
  CAD_REQUIRE(b.ok);
  const ck::ChecksRun r = ck::run_checks(b.tree, b.build.state, nullptr);
  CAD_REQUIRE(r.rules_ok && r.results.size() == 45u);
  CAD_CHECK(!r.ok);
  CAD_CHECK(r.results[0].rule == "corner_radius" && !r.results[0].ok && near(r.results[0].required, 3.175));
  CAD_CHECK(r.results[0].entities == Names{"cable_slot.corner[+X-Y]"} && r.results[0].note == "tool \"1/4in endmill\"");
}

CAD_TEST(project_rules) {
  const Built b = build("    rule min_wall = 2mm\n");
  CAD_REQUIRE(b.ok);
  l::SyntaxTree project;
  std::vector<l::Diagnostic> d;
  CAD_REQUIRE(l::parse_file(l::tokenize("rules mill_3axis {\n  units in\n  rule min_wall = 1\n  rule min_floor = 0.5\n"
                                        "  tool \"t\" { diameter 0.25; reach 1 }\n}\n"),
                            project, d));
  const ck::ChecksRun r = ck::run_checks(b.tree, b.build.state, &project);
  CAD_REQUIRE(r.rules_ok);
  // The part's min_wall wins; the project's min_floor (in inches) and tool stay.
  CAD_CHECK(near(r.rules.min_wall, 2.0) && near(r.rules.min_floor, 12.7));
  CAD_REQUIRE(r.rules.tools.size() == 1u);
  CAD_CHECK(near(r.rules.tools[0].diameter, 6.35));
  // A floor needs 12.7 now: cable_slot.floor (11) and the hole floors (9) fail.
  CAD_CHECK(!r.ok);
}

CAD_TEST(rule_errors) {
  {
    const Built b = build("    rule min_walls = 2mm\n");
    CAD_REQUIRE(b.ok);
    const ck::ChecksRun r = ck::run_checks(b.tree, b.build.state, nullptr);
    CAD_CHECK(!r.rules_ok && !r.project && !r.ok && r.results.empty());
    CAD_CHECK(r.rules_error.error == ck::RuleError::unknown_rule && b.tree.statements[r.rules_error.stmt].line == 5u);
  }
  {
    const Built b = build("");
    CAD_REQUIRE(b.ok);
    l::SyntaxTree project;
    std::vector<l::Diagnostic> d;
    CAD_REQUIRE(l::parse_file(l::tokenize("rules mill_3axis {\n  rule min_floor = 0\n}\n"), project, d));
    const ck::ChecksRun r = ck::run_checks(b.tree, b.build.state, &project);
    CAD_CHECK(!r.rules_ok && r.project && !r.ok && r.results.empty());
    CAD_CHECK(r.rules_error.error == ck::RuleError::not_positive && project.statements[r.rules_error.stmt].line == 2u);
  }
}

CAD_TEST(setups_per_op) {
  // The +X setup adds nothing for cable_slot's floor edges (they run along X, but cable_slot is cut from
  // +Z). A square pocket cut from +X into the side at x = 100 gets its four corners, which fail.
  const Built b = build("", "  op pocket \"side_slot\" {\n    setup side\n"
                            "    profile rect(center: (30, 10), size: (10, 6))\n    depth 5\n  }\n");
  CAD_REQUIRE(b.ok);
  const ck::ChecksRun r = ck::run_checks(b.tree, b.build.state, nullptr);
  CAD_REQUIRE(r.rules_ok);
  std::size_t side_corners = 0;
  for (const ck::CheckResult& c : r.results) {
    if (c.rule != "corner_radius") continue;
    for (const std::string& e : c.entities) CAD_CHECK(e.starts_with("cable_slot.") || e.starts_with("side_slot."));
    if (c.entities[0].starts_with("side_slot.")) {
      ++side_corners;
      CAD_CHECK(!c.ok && near(c.measured, 0.0) && c.entities.size() == 2u);
    }
  }
  CAD_CHECK(side_corners == 4u);
  CAD_CHECK(!r.ok);
}
