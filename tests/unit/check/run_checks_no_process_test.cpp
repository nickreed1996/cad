// run_checks_no_process_test.cpp — acceptance tests for T-247: run_checks on a part that declares
// no process runs none of the manufacturing checks (D-016, SPEC §5.1), and ChecksRun::has_process
// says which case it was.
//
// The body is built from a part with a process; the checks are then run with that body against the
// same file with and without its `process` statement, so the only difference is the declaration.
//
// - with a process: has_process, and the results as before (failures included);
// - with none: no results, ok, the default rule set, has_process false — even for a body that
//   fails rules when a process is declared;
// - a project rule file is still read with no process: its values land in `rules`, its errors are
//   reported, and there are still no results;
// - a part's own bad rule is only an error when there is a process block to hold it.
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

namespace ck = cad::check;
namespace l = cad::lang;
namespace m = cad::model;

namespace {

const char* const kProcess = "  process mill_3axis {\n    stock block(100, 60, 20)\n  }\n";

// The part: `process` (kProcess, a block of its own, or nothing), then a pocket with corners sharper
// than the default tool allows and a hole deeper than ten diameters — two rules fail when checked.
std::string source(std::string_view process) {
  return "part \"b\" {\n  units mm\n" + std::string(process) +
         "  setup top { access +Z }\n"
         "  op pocket \"slot\" {\n    setup top\n    profile rect(center: (50, 30), size: (40, 12))\n"
         "    depth 8\n    corner_radius 1\n  }\n"
         "  op hole \"deep\" {\n    setup top\n    type drilled\n    diameter 1.5\n    depth 18\n"
         "    pattern grid(origin: (10, 10), pitch: (1, 1), count: (1, 1))\n  }\n}\n";
}

bool parse(const std::string& src, l::SyntaxTree& tree) {
  std::vector<l::Diagnostic> d;
  return l::parse_file(l::tokenize(src), tree, d) && !tree.statements.empty();
}

struct Fixture {
  l::SyntaxTree with, without;
  m::BuildResult build;
  bool ok = false;
};

Fixture fixture() {
  Fixture f;
  if (!parse(source(kProcess), f.with) || !parse(source(""), f.without)) return f;
  f.build = m::build_part(f.with, f.with.root, 1e-6);
  f.ok = f.build.error == m::BuildError::none;
  return f;
}

bool defaults(const ck::RuleSet& r) {
  const ck::RuleSet d;
  return std::fabs(r.min_tool_diameter - d.min_tool_diameter) < 1e-12 &&
         std::fabs(r.max_depth_to_radius - d.max_depth_to_radius) < 1e-12 && std::fabs(r.min_wall - d.min_wall) < 1e-12 &&
         std::fabs(r.min_floor - d.min_floor) < 1e-12 &&
         std::fabs(r.max_drill_depth_ratio - d.max_drill_depth_ratio) < 1e-12 &&
         std::fabs(r.max_tap_depth_ratio - d.max_tap_depth_ratio) < 1e-12 && r.tools.empty();
}

}  // namespace

CAD_TEST(with_a_process) {
  const Fixture f = fixture();
  CAD_REQUIRE(f.ok);
  const ck::ChecksRun r = ck::run_checks(f.with, f.build.state, nullptr);
  CAD_CHECK(r.has_process && r.rules_ok && !r.project);
  CAD_CHECK(!r.ok && !r.results.empty());
  std::size_t failed = 0;
  bool corner = false, drill = false;
  for (const ck::CheckResult& c : r.results) {
    if (c.ok) continue;
    ++failed;
    if (c.rule == "corner_radius") corner = true;
    if (c.rule == "drill_depth_ratio") drill = true;
  }
  CAD_CHECK(failed >= 2u && corner && drill);
  // A default-constructed ChecksRun says there is a process: the common case.
  CAD_CHECK(ck::ChecksRun{}.has_process);
}

CAD_TEST(with_no_process) {
  const Fixture f = fixture();
  CAD_REQUIRE(f.ok);
  const ck::ChecksRun r = ck::run_checks(f.without, f.build.state, nullptr);
  CAD_CHECK(!r.has_process);
  CAD_CHECK(r.rules_ok && !r.project && r.ok && r.results.empty());
  CAD_CHECK(r.rules_error.error == ck::RuleError::none && defaults(r.rules));
}

CAD_TEST(a_process_elsewhere_does_not_count) {
  const Fixture f = fixture();
  CAD_REQUIRE(f.ok);
  // Only a direct child of the part with the keyword `process` declares one: a parameter or an op
  // named "process" does not.
  l::SyntaxTree t;
  CAD_REQUIRE(parse("part \"b\" {\n  units mm\n  param process = 3mm\n  setup top { access +Z }\n"
                    "  op pocket \"process\" {\n    setup top\n    profile rect(center: (50, 30), size: (40, 12))\n"
                    "    depth 8\n    corner_radius 1\n  }\n}\n",
                    t));
  const ck::ChecksRun r = ck::run_checks(t, f.build.state, nullptr);
  CAD_CHECK(!r.has_process && r.ok && r.results.empty());
  // A process block with nothing but the stock is a process.
  const ck::ChecksRun w = ck::run_checks(f.with, f.build.state, nullptr);
  CAD_CHECK(w.has_process && !w.results.empty());
}

CAD_TEST(project_rules_without_a_process) {
  const Fixture f = fixture();
  CAD_REQUIRE(f.ok);
  {  // a good rule file: read into rules, still nothing checked
    l::SyntaxTree project;
    CAD_REQUIRE(parse("rules mill_3axis {\n  units mm\n  rule min_wall = 2.5\n  rule max_drill_depth_ratio = 20\n}\n", project));
    const ck::ChecksRun r = ck::run_checks(f.without, f.build.state, &project);
    CAD_CHECK(!r.has_process && r.rules_ok && r.ok && r.results.empty());
    CAD_CHECK(std::fabs(r.rules.min_wall - 2.5) < 1e-12 && std::fabs(r.rules.max_drill_depth_ratio - 20.0) < 1e-12);
    // The same file with a process: the deep hole now passes its ratio, the corner still fails.
    const ck::ChecksRun w = ck::run_checks(f.with, f.build.state, &project);
    CAD_CHECK(w.has_process && !w.ok);
    for (const ck::CheckResult& c : w.results)
      if (c.rule == "drill_depth_ratio") CAD_CHECK(c.ok);
  }
  {  // a bad rule file is an error whichever part is checked
    l::SyntaxTree project;
    CAD_REQUIRE(parse("rules mill_3axis {\n  rule min_floor = 0\n}\n", project));
    const ck::ChecksRun r = ck::run_checks(f.without, f.build.state, &project);
    CAD_CHECK(!r.has_process && !r.rules_ok && r.project && !r.ok && r.results.empty());
    CAD_CHECK(r.rules_error.error == ck::RuleError::not_positive && project.statements[r.rules_error.stmt].line == 2u);
    const ck::ChecksRun w = ck::run_checks(f.with, f.build.state, &project);
    CAD_CHECK(w.has_process && !w.rules_ok && w.project && !w.ok && w.results.empty());
  }
}

CAD_TEST(the_parts_own_rule_error) {
  const Fixture f = fixture();
  CAD_REQUIRE(f.ok);
  l::SyntaxTree bad;
  CAD_REQUIRE(parse(source("  process mill_3axis {\n    stock block(100, 60, 20)\n    rule min_walls = 2mm\n  }\n"), bad));
  const ck::ChecksRun r = ck::run_checks(bad, f.build.state, nullptr);
  CAD_CHECK(r.has_process && !r.rules_ok && !r.project && !r.ok && r.results.empty());
  CAD_CHECK(r.rules_error.error == ck::RuleError::unknown_rule);
}
