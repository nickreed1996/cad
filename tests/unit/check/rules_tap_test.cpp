// rules_tap_test.cpp — acceptance tests for T-267: the project tap table (D-018, SPEC §5.4):
// RuleSet::taps and the `tap "<thread>"` statement of apply_rules (cad/check/rules.hpp).
//
// - no table by default; each `tap` adds one thread by its full name, in the order written;
// - a coarse name ("M5") is stored as the full name ("M5x0.8"), and a thread is listed once, across
//   levels too;
// - a project file and then a part's process block add up; tools, rules and drills beside them
//   still work;
// - every error with the statement and expression it names, and the rule set left unchanged.
#include "cad/check/rules.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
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

using Names = std::vector<std::string>;

// The failure names a `tap` statement on `line`, and the expression at `column` (0: none).
bool at(const File& f, const ck::RuleResult& r, std::uint32_t line, std::uint32_t column) {
  if (r.stmt >= f.tree.statements.size() || f.tree.statements[r.stmt].keyword != "tap") return false;
  if (f.tree.statements[r.stmt].line != line) return false;
  if (column == 0) return r.expr == 0;
  return r.expr != 0 && r.expr < f.tree.exprs.size() && f.tree.exprs[r.expr].line == line &&
         f.tree.exprs[r.expr].column == column;
}

}  // namespace

CAD_TEST(the_table) {
  CAD_CHECK(ck::RuleSet{}.taps.empty());
  {
    const File f = parse("rules mill_3axis {\n  units mm\n  tap \"M5x0.8\"\n  tap \"M3x0.5\"\n  tap \"M10x1.25\"\n"
                         "  tap \"M4x0.7\"\n}\n");
    CAD_REQUIRE(f.ok);
    ck::RuleSet r;
    CAD_CHECK(apply(f, r).error == ck::RuleError::none);
    CAD_CHECK(r.taps == Names({"M5x0.8", "M3x0.5", "M10x1.25", "M4x0.7"}));   // the order written, not sorted
    // Nothing else moved.
    const ck::RuleSet d;
    CAD_CHECK(r.tools.empty() && r.drills.empty() && std::fabs(r.min_wall - d.min_wall) < 1e-12 &&
              std::fabs(r.max_tap_depth_ratio - d.max_tap_depth_ratio) < 1e-12);
  }
  {  // a coarse name is stored as the thread's full name; the file's unit plays no part
    const File f = parse("rules mill_3axis {\n  units in\n  tap \"M6\"\n  tap \"M24\"\n  tap \"M8x1\"\n  tap \"M1.6\"\n}\n");
    CAD_REQUIRE(f.ok);
    ck::RuleSet r;
    CAD_CHECK(apply(f, r).error == ck::RuleError::none);
    CAD_CHECK(r.taps == Names({"M6x1", "M24x3", "M8x1", "M1.6x0.35"}));
  }
  {  // no tap statement: the table stays empty
    const File f = parse("rules mill_3axis {\n  units mm\n  rule min_wall = 2\n  drill 4.2\n}\n");
    CAD_REQUIRE(f.ok);
    ck::RuleSet r;
    CAD_CHECK(apply(f, r).error == ck::RuleError::none && r.taps.empty() && r.drills.size() == 1u);
  }
}

CAD_TEST(a_thread_is_listed_once) {
  // "M5" and "M5x0.8" are the same tap; M8x1 is not M8 (M8x1.25).
  const File f = parse("rules mill_3axis {\n  units mm\n  tap \"M5\"\n  tap \"M8\"\n  tap \"M5x0.8\"\n  tap \"M8x1\"\n"
                       "  tap \"M8x1.25\"\n  tap \"M5\"\n}\n");
  CAD_REQUIRE(f.ok);
  ck::RuleSet r;
  CAD_CHECK(apply(f, r).error == ck::RuleError::none);
  CAD_CHECK(r.taps == Names({"M5x0.8", "M8x1.25", "M8x1"}));
}

CAD_TEST(levels_add_up) {
  const File project = parse("rules mill_3axis {\n  units mm\n  tool \"6mm endmill\" { diameter 6; reach 20 }\n"
                             "  tap \"M4\"\n  drill 3.3\n  tap \"M5\"\n  rule min_wall = 2\n}\n");
  const File part = parse("part \"p\" {\n  units mm\n  process mill_3axis {\n    stock block(100, 60, 20)\n"
                          "    tap \"M6\"\n    tap \"M4x0.7\"\n    rule min_floor = 1.5\n    tap \"M10x1\"\n  }\n}\n");
  CAD_REQUIRE(project.ok && part.ok);
  ck::RuleSet r;
  CAD_CHECK(apply(project, r).error == ck::RuleError::none);
  CAD_CHECK(r.taps == Names({"M4x0.7", "M5x0.8"}) && r.tools.size() == 1u && r.drills.size() == 1u);
  CAD_CHECK(apply_process(part, r).error == ck::RuleError::none);
  CAD_CHECK(r.taps == Names({"M4x0.7", "M5x0.8", "M6x1", "M10x1"}));
  CAD_CHECK(r.tools.size() == 1u && r.drills.size() == 1u && std::fabs(r.min_wall - 2.0) < 1e-12 &&
            std::fabs(r.min_floor - 1.5) < 1e-12);
  // A tap statement inside a tool block is the tool's business, not a table entry.
  const File nested = parse("rules mill_3axis {\n  units mm\n  tool \"t\" {\n    diameter 6\n    reach 20\n    tap \"M5\"\n  }\n}\n");
  CAD_REQUIRE(nested.ok);
  ck::RuleSet n;
  CAD_CHECK(apply(nested, n).error == ck::RuleError::none && n.taps.empty() && n.tools.size() == 1u);
}

CAD_TEST(errors) {
  using E = ck::RuleError;
  const auto fails = [](std::string_view body, E e, std::uint32_t line, std::uint32_t column) {
    const File f = parse("rules mill_3axis {\n  units mm\n  tap \"M3\"\n" + std::string(body) + "}\n");
    if (!f.ok) return false;
    ck::RuleSet r;
    r.taps = {"M12x1.75"};
    r.min_wall = 7.0;
    const ck::RuleResult x = apply(f, r);
    // The rule set is exactly as it was: not even the good `tap "M3"` before the bad one is kept.
    return x.error == e && at(f, x, line, column) && r.taps == Names({"M12x1.75"}) &&
           std::fabs(r.min_wall - 7.0) < 1e-12 && x.arg == m::ArgError::none;
  };
  // The form: exactly one string, no `=`, no block. No expression is named.
  CAD_CHECK(fails("  tap\n", E::bad_tap, 4, 0));
  CAD_CHECK(fails("  tap \"M5\" \"M6\"\n", E::bad_tap, 4, 0));
  CAD_CHECK(fails("  tap size = \"M5\"\n", E::bad_tap, 4, 0));
  CAD_CHECK(fails("  tap \"M5\" = 5\n", E::bad_tap, 4, 0));
  CAD_CHECK(fails("  tap \"M5\" { }\n", E::bad_tap, 4, 0));
  CAD_CHECK(fails("  tap M5\n", E::bad_tap, 4, 0));     // a name, not a string
  CAD_CHECK(fails("  tap 5\n", E::bad_tap, 4, 0));
  CAD_CHECK(fails("  tap 5mm\n", E::bad_tap, 4, 0));
  // The thread: exact bytes of a name in the built-in table; the string is named (column 7).
  CAD_CHECK(fails("  tap \"M7\"\n", E::unknown_thread, 4, 7));
  CAD_CHECK(fails("  tap \"m5\"\n", E::unknown_thread, 4, 7));
  CAD_CHECK(fails("  tap \"M10x1.0\"\n", E::unknown_thread, 4, 7));
  CAD_CHECK(fails("  tap \" M5\"\n", E::unknown_thread, 4, 7));
  CAD_CHECK(fails("  tap \"\"\n", E::unknown_thread, 4, 7));
  CAD_CHECK(fails("  tap \"1/4-20\"\n", E::unknown_thread, 4, 7));
  // The first failure is the one reported: line 5's is never reached.
  CAD_CHECK(fails("  tap \"M7\"\n  tap 5\n", E::unknown_thread, 4, 7));
  CAD_CHECK(fails("  tap 5\n  tap \"M7\"\n", E::bad_tap, 4, 0));
  // A good tap after a bad rule: the rule's error, and the table untouched.
  {
    const File f = parse("rules mill_3axis {\n  units mm\n  rule min_walls = 2\n  tap \"M5\"\n}\n");
    CAD_REQUIRE(f.ok);
    ck::RuleSet r;
    CAD_CHECK(apply(f, r).error == E::unknown_rule && r.taps.empty());
  }
  // The new enumerators come after the old ones, whose values do not move.
  CAD_CHECK(static_cast<int>(E::bad_drill) == 9 && static_cast<int>(E::bad_tap) == 10 &&
            static_cast<int>(E::unknown_thread) == 11);
}
