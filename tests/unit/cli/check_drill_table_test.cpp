// check_drill_table_test.cpp — acceptance tests for T-254: a part's process block may hold `drill`
// statements (cad/model/part_statements.hpp), and `cad check` names a malformed one
// (cad/cli/check_cmd.hpp, detail::rule_error_name) — the project drill table of D-017, end to end.
//
// - block_takes: a process block takes `drill`; a part block and a setup block do not;
// - a part with `drill` statements in its process block builds, and `cad check` checks its drilled
//   holes against them: a listed size passes, a standard size that is not listed fails;
// - a rule file's table and the part's add up;
// - a malformed `drill` statement, in the part or in the rule file: status 2 and the line
//   "<file>:<line>:<column>: error: rule: bad_drill"; a bad value keeps its own word;
// - rule_error_name: every enumerator by its spelling.
#include "cad/cli/check_cmd.hpp"
#include "cad_test.hpp"

#include <string>
#include <string_view>

#include "cad/check/rules.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/build.hpp"
#include "cad/model/part_statements.hpp"

namespace c = cad::cli;
namespace m = cad::model;

namespace {

// A plate with one drilled hole of `diameter`; `process` goes inside the process block (line 4 on).
std::string part(std::string_view process, std::string_view diameter) {
  return "part \"p\" {\n  units mm\n  process mill_3axis {\n" + std::string(process) +
         "    stock block(100, 60, 20)\n  }\n  setup top { access +Z }\n"
         "  op hole \"m\" {\n    setup top\n    type drilled\n    diameter " + std::string(diameter) +
         "\n    depth 10\n    pattern grid(origin: (50, 30), pitch: (1, 1), count: (1, 1))\n  }\n}\n";
}

c::CheckOptions options() {
  c::CheckOptions o;
  o.file = "p.part";
  o.all = true;
  return o;
}

bool has(const std::string& text, std::string_view line) { return text.find(line) != std::string::npos; }

}  // namespace

CAD_TEST(a_process_block_takes_drill) {
  CAD_CHECK(m::block_takes(m::BlockKind::process, "drill"));
  CAD_CHECK(m::block_takes(m::BlockKind::process, "stock") && m::block_takes(m::BlockKind::process, "tool") &&
            m::block_takes(m::BlockKind::process, "rule"));
  CAD_CHECK(!m::block_takes(m::BlockKind::process, "drills") && !m::block_takes(m::BlockKind::process, "Drill") &&
            !m::block_takes(m::BlockKind::process, "coolant"));
  CAD_CHECK(!m::block_takes(m::BlockKind::part, "drill") && !m::block_takes(m::BlockKind::setup, "drill"));
  // The build: accepted in the process block, still refused at part level.
  {
    cad::lang::SyntaxTree tree;
    std::vector<cad::lang::Diagnostic> d;
    CAD_REQUIRE(cad::lang::parse_file(cad::lang::tokenize(part("    drill 5.05\n", "5.05")), tree, d));
    CAD_CHECK(m::build_part(tree, tree.root, 1e-6).error == m::BuildError::none);
  }
  {
    cad::lang::SyntaxTree tree;
    std::vector<cad::lang::Diagnostic> d;
    CAD_REQUIRE(cad::lang::parse_file(
        cad::lang::tokenize("part \"p\" {\n  units mm\n  drill 5\n  process mill_3axis { stock block(100, 60, 20) }\n}\n"), tree, d));
    const m::BuildResult b = m::build_part(tree, tree.root, 1e-6);
    CAD_CHECK(b.error == m::BuildError::part_statement && tree.statements[b.stmt].line == 3u);
  }
}

CAD_TEST(the_parts_own_table) {
  {  // 5.05 is no standard size, but the part lists it
    const c::CheckRun r = c::run_check(part("    drill 3.3\n    drill 5.05\n", "5.05"), options(), nullptr);
    CAD_CHECK(r.status == 0 && r.err.empty());
    CAD_CHECK(has(r.out, "ok   m.bore: drill_size 5.05 = 5.05 (project table)\n"));
  }
  {  // 5 is a standard metric size, but the part's table does not list it
    const c::CheckRun r = c::run_check(part("    drill 3.3\n    drill 5.05\n", "5"), options(), nullptr);
    CAD_CHECK(r.status == 1 && r.err.empty());
    CAD_CHECK(has(r.out, "FAIL m.bore: drill_size 5 != 5.05 (not in project table)\n"));
  }
  {  // no drill statement: the built-in sizes
    const c::CheckRun r = c::run_check(part("", "5"), options(), nullptr);
    CAD_CHECK(r.status == 0 && has(r.out, "ok   m.bore: drill_size 5 = 5 (metric)\n"));
  }
}

CAD_TEST(the_rule_file_and_the_part_add_up) {
  c::CheckOptions o = options();
  o.rules = "shop.rules";
  const std::string rules = "rules mill_3axis {\n  units mm\n  drill 3.3\n  drill 4.2\n}\n";
  {  // listed by the rule file
    const c::CheckRun r = c::run_check(part("", "4.2"), o, &rules);
    CAD_CHECK(r.status == 0 && has(r.out, "ok   m.bore: drill_size 4.2 = 4.2 (project table)\n"));
  }
  {  // listed by the part, on top of the rule file's
    const c::CheckRun r = c::run_check(part("    drill 6.8\n", "6.8"), o, &rules);
    CAD_CHECK(r.status == 0 && has(r.out, "ok   m.bore: drill_size 6.8 = 6.8 (project table)\n"));
  }
  {  // listed by neither
    const c::CheckRun r = c::run_check(part("    drill 6.8\n", "5"), o, &rules);
    CAD_CHECK(r.status == 1 && has(r.out, "FAIL m.bore: drill_size 5 != 4.2 (not in project table)\n"));
  }
}

CAD_TEST(a_malformed_drill_statement) {
  {  // in the part: line 4, the statement's own place
    const c::CheckRun r = c::run_check(part("    drill 3 4\n", "5"), options(), nullptr);
    CAD_CHECK(r.status == 2 && r.out.empty() && r.err == "p.part:4:5: error: rule: bad_drill\n");
  }
  {  // in the rule file
    c::CheckOptions o = options();
    o.rules = "shop.rules";
    const std::string rules = "rules mill_3axis {\n  units mm\n  drill\n}\n";
    const c::CheckRun r = c::run_check(part("", "5"), o, &rules);
    CAD_CHECK(r.status == 2 && r.out.empty() && r.err == "shop.rules:3:3: error: rule: bad_drill\n");
  }
  {  // a bad value keeps its own word and names the value
    const c::CheckRun r = c::run_check(part("    drill 0\n", "5"), options(), nullptr);
    CAD_CHECK(r.status == 2 && r.err == "p.part:4:11: error: rule: not_positive\n");
  }
}

CAD_TEST(rule_error_names) {
  using E = cad::check::RuleError;
  CAD_CHECK(c::detail::rule_error_name(E::bad_drill) == "bad_drill");
  CAD_CHECK(c::detail::rule_error_name(E::none) == "none" && c::detail::rule_error_name(E::bad_tool) == "bad_tool");
  CAD_CHECK(c::detail::rule_error_name(E::tool_value) == "tool_value" && c::detail::rule_error_name(E::bad_rule) == "bad_rule");
  CAD_CHECK(c::detail::rule_error_name(E::unknown_rule) == "unknown_rule" && c::detail::rule_error_name(E::eval) == "eval");
  CAD_CHECK(c::detail::rule_error_name(E::not_length) == "not_length" && c::detail::rule_error_name(E::not_number) == "not_number");
  CAD_CHECK(c::detail::rule_error_name(E::not_positive) == "not_positive");
  CAD_CHECK(c::detail::rule_error_name(static_cast<E>(13)) == "unknown" && c::detail::rule_error_name(static_cast<E>(255)) == "unknown");
}
