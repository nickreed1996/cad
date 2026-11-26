// check_tap_table_test.cpp — acceptance tests for T-270: a part's process block may hold `tap`
// statements (cad/model/part_statements.hpp), and `cad check` names a malformed one
// (cad/cli/check_cmd.hpp, detail::rule_error_name) — the project tap table of D-018, end to end.
//
// - block_takes: a process block takes `tap`; a part block and a setup block do not;
// - a part with `tap` statements in its process block builds, and `cad check` checks its tapped
//   holes against them: a listed thread passes, another fails; with no `tap` there is no line;
// - a rule file's table and the part's add up;
// - a malformed `tap` statement, in the part or in the rule file: status 2 and the line
//   "<file>:<line>:<column>: error: rule: bad_tap" or "... unknown_thread";
// - rule_error_name: every enumerator by its spelling.
#include "cad/cli/check_cmd.hpp"
#include "cad_test.hpp"

#include <string>
#include <string_view>
#include <vector>

#include "cad/check/rules.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/build.hpp"
#include "cad/model/part_statements.hpp"

namespace c = cad::cli;
namespace m = cad::model;

namespace {

// A plate with one tapped hole of `thread`; `process` goes inside the process block (line 4 on).
std::string part(std::string_view process, std::string_view thread) {
  return "part \"p\" {\n  units mm\n  process mill_3axis {\n" + std::string(process) +
         "    stock block(100, 60, 20)\n  }\n  setup top { access +Z }\n"
         "  op hole \"m\" {\n    setup top\n    type tapped \"" + std::string(thread) +
         "\"\n    depth 10\n    pattern grid(origin: (50, 30), pitch: (1, 1), count: (1, 1))\n  }\n}\n";
}

c::CheckOptions options() {
  c::CheckOptions o;
  o.file = "p.part";
  o.all = true;
  return o;
}

bool has(const std::string& text, std::string_view line) { return text.find(line) != std::string::npos; }

}  // namespace

CAD_TEST(a_process_block_takes_tap) {
  CAD_CHECK(m::block_takes(m::BlockKind::process, "tap"));
  CAD_CHECK(m::block_takes(m::BlockKind::process, "stock") && m::block_takes(m::BlockKind::process, "tool") &&
            m::block_takes(m::BlockKind::process, "rule") && m::block_takes(m::BlockKind::process, "drill"));
  CAD_CHECK(!m::block_takes(m::BlockKind::process, "taps") && !m::block_takes(m::BlockKind::process, "Tap") &&
            !m::block_takes(m::BlockKind::process, "thread") && !m::block_takes(m::BlockKind::process, "ta"));
  CAD_CHECK(!m::block_takes(m::BlockKind::part, "tap") && !m::block_takes(m::BlockKind::setup, "tap"));
  // The build: accepted in the process block, still refused at part level.
  {
    cad::lang::SyntaxTree tree;
    std::vector<cad::lang::Diagnostic> d;
    CAD_REQUIRE(cad::lang::parse_file(cad::lang::tokenize(part("    tap \"M5\"\n", "M5x0.8")), tree, d));
    CAD_CHECK(m::build_part(tree, tree.root, 1e-6).error == m::BuildError::none);
  }
  {
    cad::lang::SyntaxTree tree;
    std::vector<cad::lang::Diagnostic> d;
    CAD_REQUIRE(cad::lang::parse_file(
        cad::lang::tokenize("part \"p\" {\n  units mm\n  tap \"M5\"\n  process mill_3axis { stock block(100, 60, 20) }\n}\n"), tree, d));
    const m::BuildResult b = m::build_part(tree, tree.root, 1e-6);
    CAD_CHECK(b.error == m::BuildError::part_statement && tree.statements[b.stmt].line == 3u);
  }
}

CAD_TEST(the_parts_own_table) {
  {  // listed, by its coarse name; the line prints the full name
    const c::CheckRun r = c::run_check(part("    tap \"M4\"\n    tap \"M5\"\n", "M5x0.8"), options(), nullptr);
    CAD_CHECK(r.status == 0 && r.err.empty());
    CAD_CHECK(has(r.out, "ok   m.bore: tap_size M5x0.8 in project table\n"));
    CAD_CHECK(has(r.out, "ok   m.bore: tap_depth_ratio 2 <= 3 (M5x0.8)\n"));
  }
  {  // M10x1.25 builds (it is in the built-in table) but the part lists only M10x1.5
    const c::CheckRun r = c::run_check(part("    tap \"M10\"\n", "M10x1.25"), options(), nullptr);
    CAD_CHECK(r.status == 1 && r.err.empty());
    CAD_CHECK(has(r.out, "FAIL m.bore: tap_size M10x1.25 not in project table\n"));
  }
  {  // no tap statement: no tap_size line at all
    const c::CheckRun r = c::run_check(part("", "M5x0.8"), options(), nullptr);
    CAD_CHECK(r.status == 0 && !has(r.out, "tap_size") && has(r.out, "tap_depth_ratio"));
  }
  {  // a drill table is not a tap table
    const c::CheckRun r = c::run_check(part("    drill 4.2\n", "M5x0.8"), options(), nullptr);
    CAD_CHECK(r.status == 0 && !has(r.out, "tap_size"));
  }
}

CAD_TEST(the_rule_file_and_the_part_add_up) {
  c::CheckOptions o = options();
  o.rules = "shop.rules";
  const std::string rules = "rules mill_3axis {\n  units mm\n  tap \"M3\"\n  tap \"M4\"\n}\n";
  {  // listed by the rule file
    const c::CheckRun r = c::run_check(part("", "M4x0.7"), o, &rules);
    CAD_CHECK(r.status == 0 && has(r.out, "ok   m.bore: tap_size M4x0.7 in project table\n"));
  }
  {  // listed by the part, on top of the rule file's
    const c::CheckRun r = c::run_check(part("    tap \"M6x1\"\n", "M6"), o, &rules);
    CAD_CHECK(r.status == 0 && has(r.out, "ok   m.bore: tap_size M6x1 in project table\n"));
  }
  {  // listed by neither
    const c::CheckRun r = c::run_check(part("    tap \"M6\"\n", "M5"), o, &rules);
    CAD_CHECK(r.status == 1 && has(r.out, "FAIL m.bore: tap_size M5x0.8 not in project table\n"));
  }
}

CAD_TEST(a_malformed_tap_statement) {
  {  // in the part: line 4, the statement's own place
    const c::CheckRun r = c::run_check(part("    tap M5\n", "M5"), options(), nullptr);
    CAD_CHECK(r.status == 2 && r.out.empty() && r.err == "p.part:4:5: error: rule: bad_tap\n");
  }
  {  // in the rule file
    c::CheckOptions o = options();
    o.rules = "shop.rules";
    const std::string rules = "rules mill_3axis {\n  units mm\n  tap\n}\n";
    const c::CheckRun r = c::run_check(part("", "M5"), o, &rules);
    CAD_CHECK(r.status == 2 && r.out.empty() && r.err == "shop.rules:3:3: error: rule: bad_tap\n");
  }
  {  // a thread the built-in table does not have: its own word, and the string's place
    const c::CheckRun r = c::run_check(part("    tap \"M7\"\n", "M5"), options(), nullptr);
    CAD_CHECK(r.status == 2 && r.out.empty() && r.err == "p.part:4:9: error: rule: unknown_thread\n");
  }
}

CAD_TEST(rule_error_names) {
  using E = cad::check::RuleError;
  CAD_CHECK(c::detail::rule_error_name(E::bad_tap) == "bad_tap");
  CAD_CHECK(c::detail::rule_error_name(E::unknown_thread) == "unknown_thread");
  CAD_CHECK(c::detail::rule_error_name(E::none) == "none" && c::detail::rule_error_name(E::bad_tool) == "bad_tool");
  CAD_CHECK(c::detail::rule_error_name(E::tool_value) == "tool_value" && c::detail::rule_error_name(E::bad_rule) == "bad_rule");
  CAD_CHECK(c::detail::rule_error_name(E::unknown_rule) == "unknown_rule" && c::detail::rule_error_name(E::eval) == "eval");
  CAD_CHECK(c::detail::rule_error_name(E::not_length) == "not_length" && c::detail::rule_error_name(E::not_number) == "not_number");
  CAD_CHECK(c::detail::rule_error_name(E::not_positive) == "not_positive" && c::detail::rule_error_name(E::bad_drill) == "bad_drill");
  CAD_CHECK(c::detail::rule_error_name(static_cast<E>(13)) == "unknown" && c::detail::rule_error_name(static_cast<E>(255)) == "unknown");
}
