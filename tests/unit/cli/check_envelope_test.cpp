// check_envelope_test.cpp — acceptance tests for T-320: the machine envelope end to end (D-029):
// a process block takes `envelope` (cad/model/part_statements.hpp), run_checks adds one
// machine_envelope result per setup (cad/check/run_checks.hpp), the report prints it as an upper
// limit (cad/check/report.hpp), and `cad check` names a malformed statement (cad/cli/check_cmd.hpp).
//
// - block_takes: a process block takes `envelope`; a part block and a setup block do not;
// - with an envelope: one result per setup, in the order the setups are written, after every other
//   result; a stock that does not fit fails the check (status 1);
// - with none: no machine_envelope result; a rule file's envelope applies, the part's replaces it;
// - a part with no setup has no result; a setup no op uses still has one;
// - a malformed statement: status 2 and "<file>:<line>:<column>: error: rule: bad_envelope";
// - rule_error_name and is_upper_limit know the new names.
#include "cad/cli/check_cmd.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <string>
#include <string_view>
#include <vector>

#include "cad/check/report.hpp"
#include "cad/check/result.hpp"
#include "cad/check/rules.hpp"
#include "cad/check/run_checks.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/build.hpp"
#include "cad/model/part_statements.hpp"

namespace c = cad::cli;
namespace ck = cad::check;
namespace m = cad::model;

namespace {

// A 100 x 60 x 20 plate, face-milled from the top (setup `top`, +Z) with one hole drilled from the
// side (setup `side`, -X). `process` goes inside the process block (line 4 on).
std::string part(std::string_view process) {
  return "part \"p\" {\n  units mm\n  process mill_3axis {\n" + std::string(process) +
         "    stock block(100, 60, 20)\n  }\n  setup top { access +Z }\n  setup side { access -X }\n"
         "  op face_mill \"f\" { setup top; depth 1 }\n"
         "  op hole \"m\" {\n    setup side\n    type drilled\n    diameter 5\n    depth 10\n"
         "    pattern grid(origin: (30, 10), pitch: (1, 1), count: (1, 1))\n  }\n}\n";
}

c::CheckOptions options() {
  c::CheckOptions o;
  o.file = "p.part";
  o.all = true;
  return o;
}

bool has(const std::string& text, std::string_view line) { return text.find(line) != std::string::npos; }

bool ends_with(const std::string& text, std::string_view tail) {
  return text.size() >= tail.size() && std::string_view(text).substr(text.size() - tail.size()) == tail;
}

}  // namespace

CAD_TEST(a_process_block_takes_envelope) {
  CAD_CHECK(m::block_takes(m::BlockKind::process, "envelope"));
  CAD_CHECK(m::block_takes(m::BlockKind::process, "stock") && m::block_takes(m::BlockKind::process, "tool") &&
            m::block_takes(m::BlockKind::process, "rule") && m::block_takes(m::BlockKind::process, "drill") &&
            m::block_takes(m::BlockKind::process, "tap"));
  CAD_CHECK(!m::block_takes(m::BlockKind::process, "envelopes") && !m::block_takes(m::BlockKind::process, "Envelope") &&
            !m::block_takes(m::BlockKind::process, "machine"));
  CAD_CHECK(!m::block_takes(m::BlockKind::part, "envelope") && !m::block_takes(m::BlockKind::setup, "envelope"));
  {  // the build accepts it in the process block
    cad::lang::SyntaxTree tree;
    std::vector<cad::lang::Diagnostic> d;
    CAD_REQUIRE(cad::lang::parse_file(cad::lang::tokenize(part("    envelope block(400, 300, 250)\n")), tree, d));
    CAD_CHECK(m::build_part(tree, tree.root, 1e-6).error == m::BuildError::none);
  }
  {  // and still refuses it at part level (line 3)
    cad::lang::SyntaxTree tree;
    std::vector<cad::lang::Diagnostic> d;
    CAD_REQUIRE(cad::lang::parse_file(
        cad::lang::tokenize("part \"p\" {\n  units mm\n  envelope block(4, 3, 2)\n  process mill_3axis { stock block(100, 60, 20) }\n}\n"),
        tree, d));
    const m::BuildResult b = m::build_part(tree, tree.root, 1e-6);
    CAD_CHECK(b.error == m::BuildError::part_statement && tree.statements[b.stmt].line == 3u);
  }
}

CAD_TEST(one_result_per_setup) {
  {  // everything fits: top stands 20 tall with 100 x 60 on the table, side stands 100 tall with 60 x 20
    const c::CheckRun r = c::run_check(part("    envelope block(400, 300, 250)\n"), options(), nullptr);
    CAD_CHECK(r.status == 0 && r.err.empty());
    // The two results are the last ones, in the order the setups are written.
    CAD_CHECK(ends_with(r.out, "ok   top: machine_envelope 20 <= 250 (Z travel)\n"
                               "ok   side: machine_envelope 100 <= 250 (Z travel)\n"
                               "10 checks, 0 failed\n"));
  }
  {  // a low machine: the plate fits flat but not standing on its end
    const c::CheckRun r = c::run_check(part("    envelope block(400, 300, 80)\n"), options(), nullptr);
    CAD_CHECK(r.status == 1 && r.err.empty());
    CAD_CHECK(ends_with(r.out, "ok   top: machine_envelope 20 <= 80 (Z travel)\n"
                               "FAIL side: machine_envelope 100 > 80 (Z travel)\n"
                               "10 checks, 1 failed\n"));
  }
  {  // a narrow table: 100 x 60 does not fit 90 x 50 either way round; 60 x 20 does
    const c::CheckRun r = c::run_check(part("    envelope block(50, 90, 250)\n"), options(), nullptr);
    CAD_CHECK(r.status == 1);
    CAD_CHECK(has(r.out, "FAIL top: machine_envelope 100 > 90 (long side)\n"));
    CAD_CHECK(has(r.out, "ok   side: machine_envelope 60 <= 90 (long side)\n"));
  }
  {  // a travel may carry its own unit: 4 x 12 x 10 in = 101.6 x 304.8 x 254 mm
    const c::CheckRun r = c::run_check(part("    envelope block(4in, 12in, 10in)\n"), options(), nullptr);
    CAD_CHECK(r.status == 0 && has(r.out, "ok   top: machine_envelope 60 <= 101.6 (short side)\n"));
  }
  {  // without --all only the failure is printed
    c::CheckOptions o = options();
    o.all = false;
    const c::CheckRun r = c::run_check(part("    envelope block(400, 300, 80)\n"), o, nullptr);
    CAD_CHECK(r.status == 1 && r.out == "FAIL side: machine_envelope 100 > 80 (Z travel)\n10 checks, 1 failed\n");
  }
}

CAD_TEST(where_the_envelope_comes_from) {
  {  // none: no machine_envelope result, eight checks as before
    const c::CheckRun r = c::run_check(part(""), options(), nullptr);
    CAD_CHECK(r.status == 0 && !has(r.out, "machine_envelope") && ends_with(r.out, "\n8 checks, 0 failed\n"));
  }
  c::CheckOptions o = options();
  o.rules = "shop.rules";
  const std::string rules = "rules mill_3axis {\n  units mm\n  envelope block(400, 300, 80)\n}\n";
  {  // the rule file's
    const c::CheckRun r = c::run_check(part(""), o, &rules);
    CAD_CHECK(r.status == 1 && has(r.out, "FAIL side: machine_envelope 100 > 80 (Z travel)\n"));
  }
  {  // the part's own replaces it
    const c::CheckRun r = c::run_check(part("    envelope block(400, 300, 120)\n"), o, &rules);
    CAD_CHECK(r.status == 0 && has(r.out, "ok   side: machine_envelope 100 <= 120 (Z travel)\n") &&
              has(r.out, "ok   top: machine_envelope 20 <= 120 (Z travel)\n"));
  }
}

CAD_TEST(setups) {
  {  // no setup: no result
    const c::CheckRun r = c::run_check(
        "part \"p\" {\n  units mm\n  process mill_3axis {\n    envelope block(10, 10, 10)\n    stock block(100, 60, 20)\n  }\n}\n",
        options(), nullptr);
    CAD_CHECK(r.status == 0 && r.out == "0 checks, 0 failed\n");
  }
  {  // a setup no op uses is still a way the part is meant to be held
    const c::CheckRun r = c::run_check(
        "part \"p\" {\n  units mm\n  process mill_3axis {\n    envelope block(400, 300, 50)\n    stock block(100, 60, 20)\n  }\n"
        "  setup a { access +Y }\n  setup b { access -Z }\n  setup c { access +Y }\n}\n",
        options(), nullptr);
    CAD_CHECK(r.status == 1);
    CAD_CHECK(r.out == "FAIL a: machine_envelope 60 > 50 (Z travel)\n"
                       "ok   b: machine_envelope 20 <= 50 (Z travel)\n"
                       "FAIL c: machine_envelope 60 > 50 (Z travel)\n"
                       "3 checks, 2 failed\n");
  }
  {  // the data behind the lines: run_checks' results
    cad::lang::SyntaxTree tree;
    std::vector<cad::lang::Diagnostic> d;
    CAD_REQUIRE(cad::lang::parse_file(cad::lang::tokenize(part("    envelope block(50, 90, 250)\n")), tree, d));
    const m::BuildResult b = m::build_part(tree, tree.root, 1e-6);
    CAD_REQUIRE(b.error == m::BuildError::none);
    const ck::ChecksRun run = ck::run_checks(tree, b.state, nullptr);
    CAD_REQUIRE(run.rules_ok && run.results.size() == 10u);
    const ck::CheckResult& top = run.results[8];
    const ck::CheckResult& side = run.results[9];
    CAD_CHECK(top.rule == "machine_envelope" && top.entities == std::vector<std::string>{"top"} && !top.ok &&
              top.measured == 100.0 && top.required == 90.0 && top.note == "long side");
    CAD_CHECK(side.rule == "machine_envelope" && side.entities == std::vector<std::string>{"side"} && side.ok &&
              side.measured == 60.0 && side.required == 90.0 && side.note == "long side");
    CAD_CHECK(!run.ok && run.rules.has_envelope);
  }
}

CAD_TEST(a_malformed_envelope_statement) {
  {  // in the part: line 4, the statement's own place
    const c::CheckRun r = c::run_check(part("    envelope block(400, 300)\n"), options(), nullptr);
    CAD_CHECK(r.status == 2 && r.out.empty() && r.err == "p.part:4:5: error: rule: bad_envelope\n");
  }
  {  // in the rule file
    c::CheckOptions o = options();
    o.rules = "shop.rules";
    const std::string rules = "rules mill_3axis {\n  units mm\n  envelope\n}\n";
    const c::CheckRun r = c::run_check(part(""), o, &rules);
    CAD_CHECK(r.status == 2 && r.out.empty() && r.err == "shop.rules:3:3: error: rule: bad_envelope\n");
  }
  {  // a bad value keeps its own word and names the value
    const c::CheckRun r = c::run_check(part("    envelope block(400, 0, 250)\n"), options(), nullptr);
    CAD_CHECK(r.status == 2 && r.err == "p.part:4:25: error: rule: not_positive\n");
  }
}

CAD_TEST(the_names) {
  using E = ck::RuleError;
  CAD_CHECK(c::detail::rule_error_name(E::bad_envelope) == "bad_envelope");
  CAD_CHECK(c::detail::rule_error_name(E::none) == "none" && c::detail::rule_error_name(E::bad_drill) == "bad_drill" &&
            c::detail::rule_error_name(E::bad_tap) == "bad_tap" && c::detail::rule_error_name(E::unknown_thread) == "unknown_thread");
  CAD_CHECK(c::detail::rule_error_name(static_cast<E>(13)) == "unknown" && c::detail::rule_error_name(static_cast<E>(255)) == "unknown");
  CAD_CHECK(ck::is_upper_limit("machine_envelope"));
  CAD_CHECK(ck::is_upper_limit("tool_reach") && ck::is_upper_limit("drill_depth_ratio") && !ck::is_upper_limit("wall_thickness") &&
            !ck::is_upper_limit("machine") && !ck::is_upper_limit("envelope"));
}
