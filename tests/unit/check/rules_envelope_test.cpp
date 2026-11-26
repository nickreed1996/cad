// rules_envelope_test.cpp — acceptance tests for T-319: the machine envelope (D-029, SPEC §5.2):
// RuleSet::has_envelope / RuleSet::envelope and the `envelope block(x, y, z)` statement of apply_rules
// (cad/check/rules.hpp).
//
// - no envelope by default; the statement gives the three travels in millimetres, in the file's
//   units, with parameters and arithmetic in the values;
// - a later statement replaces an earlier one, in one block and across levels (rule file, then part);
// - the other statements beside it still work;
// - every error with the statement and expression it names, and the rule set left unchanged.
#include "cad/check/rules.hpp"
#include "cad_test.hpp"

#include <array>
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

bool is(const std::array<double, 3>& got, const std::array<double, 3>& want) {
  for (std::size_t i = 0; i < 3; ++i)
    if (std::fabs(got[i] - want[i]) > 1e-9) return false;
  return true;
}

// The failure names an `envelope` statement on `line`, and the expression at `column` (0: none).
bool at(const File& f, const ck::RuleResult& r, std::uint32_t line, std::uint32_t column) {
  if (r.stmt >= f.tree.statements.size() || f.tree.statements[r.stmt].keyword != "envelope") return false;
  if (f.tree.statements[r.stmt].line != line) return false;
  if (column == 0) return r.expr == 0;
  return r.expr != 0 && r.expr < f.tree.exprs.size() && f.tree.exprs[r.expr].line == line &&
         f.tree.exprs[r.expr].column == column;
}

}  // namespace

CAD_TEST(the_statement) {
  {
    const ck::RuleSet d;
    CAD_CHECK(!d.has_envelope && is(d.envelope, {0.0, 0.0, 0.0}));
  }
  {
    const File f = parse("rules mill_3axis {\n  units mm\n  envelope block(400, 300, 250)\n}\n");
    CAD_REQUIRE(f.ok);
    ck::RuleSet r;
    CAD_CHECK(apply(f, r).error == ck::RuleError::none);
    CAD_CHECK(r.has_envelope && is(r.envelope, {400.0, 300.0, 250.0}));
    // Nothing else moved.
    const ck::RuleSet d;
    CAD_CHECK(r.tools.empty() && r.drills.empty() && r.taps.empty() && std::fabs(r.min_wall - d.min_wall) < 1e-12);
  }
  {  // a plain number is in the file's unit; a parameter, arithmetic and a written unit in the values
    const File f = parse("rules mill_3axis {\n  units in\n  param x = 10\n  envelope block(x * 2, 300mm, 8)\n}\n");
    CAD_REQUIRE(f.ok);
    ck::RuleSet r;
    CAD_CHECK(apply(f, r).error == ck::RuleError::none);
    CAD_CHECK(r.has_envelope && is(r.envelope, {508.0, 300.0, 203.2}));
  }
  {  // the order written is kept: X, Y, Z are not sorted
    const File f = parse("rules mill_3axis {\n  units mm\n  envelope block(100, 300, 200)\n}\n");
    CAD_REQUIRE(f.ok);
    ck::RuleSet r;
    CAD_CHECK(apply(f, r).error == ck::RuleError::none && is(r.envelope, {100.0, 300.0, 200.0}));
  }
  {  // no envelope statement: none
    const File f = parse("rules mill_3axis {\n  units mm\n  rule min_wall = 2\n  drill 5\n}\n");
    CAD_REQUIRE(f.ok);
    ck::RuleSet r;
    CAD_CHECK(apply(f, r).error == ck::RuleError::none && !r.has_envelope && is(r.envelope, {0.0, 0.0, 0.0}));
  }
}

CAD_TEST(a_later_statement_replaces) {
  {  // in one block
    const File f = parse("rules mill_3axis {\n  units mm\n  envelope block(400, 300, 250)\n  envelope block(200, 150, 100)\n}\n");
    CAD_REQUIRE(f.ok);
    ck::RuleSet r;
    CAD_CHECK(apply(f, r).error == ck::RuleError::none && r.has_envelope && is(r.envelope, {200.0, 150.0, 100.0}));
  }
  // across levels: the part's process block after the project's rule file
  const File project = parse("rules mill_3axis {\n  units mm\n  tool \"6mm endmill\" { diameter 6; reach 20 }\n"
                             "  envelope block(400, 300, 250)\n  drill 3.3\n  rule min_wall = 2\n}\n");
  const File part = parse("part \"p\" {\n  units mm\n  param travel = 760mm\n  process mill_3axis {\n"
                          "    stock block(100, 60, 20)\n    drill 5\n    envelope block(travel, 400, 500)\n"
                          "    rule min_floor = 1.5\n  }\n}\n");
  const File plain = parse("part \"p\" {\n  units mm\n  process mill_3axis {\n    stock block(100, 60, 20)\n    drill 5\n  }\n}\n");
  CAD_REQUIRE(project.ok && part.ok && plain.ok);
  {
    ck::RuleSet r;
    CAD_CHECK(apply(project, r).error == ck::RuleError::none && is(r.envelope, {400.0, 300.0, 250.0}));
    CAD_CHECK(apply_process(part, r).error == ck::RuleError::none);
    CAD_CHECK(r.has_envelope && is(r.envelope, {760.0, 400.0, 500.0}));
    // The statements beside it were read too.
    CAD_CHECK(r.tools.size() == 1u && r.drills.size() == 2u && std::fabs(r.min_wall - 2.0) < 1e-12 &&
              std::fabs(r.min_floor - 1.5) < 1e-12);
  }
  {  // a part with no envelope keeps the project's
    ck::RuleSet r;
    CAD_CHECK(apply(project, r).error == ck::RuleError::none);
    CAD_CHECK(apply_process(plain, r).error == ck::RuleError::none);
    CAD_CHECK(r.has_envelope && is(r.envelope, {400.0, 300.0, 250.0}) && r.drills.size() == 2u);
  }
  {  // an envelope statement inside a tool block is the tool's business
    const File nested = parse("rules mill_3axis {\n  units mm\n  tool \"t\" {\n    diameter 6\n    reach 20\n"
                              "    envelope block(1, 2, 3)\n  }\n}\n");
    CAD_REQUIRE(nested.ok);
    ck::RuleSet n;
    CAD_CHECK(apply(nested, n).error == ck::RuleError::none && !n.has_envelope && n.tools.size() == 1u);
  }
}

CAD_TEST(errors) {
  using E = ck::RuleError;
  const auto fails = [](std::string_view body, E e, std::uint32_t line, std::uint32_t column) {
    const File f = parse("rules mill_3axis {\n  units mm\n  envelope block(1, 2, 3)\n  drill 3.3\n" + std::string(body) + "}\n");
    if (!f.ok) return false;
    ck::RuleSet r;
    r.has_envelope = true;
    r.envelope = {7.0, 8.0, 9.0};
    r.min_wall = 7.0;
    const ck::RuleResult x = apply(f, r);
    // The rule set is exactly as it was: not even the good statements before the bad one are kept.
    return x.error == e && at(f, x, line, column) && r.has_envelope && is(r.envelope, {7.0, 8.0, 9.0}) &&
           r.drills.empty() && std::fabs(r.min_wall - 7.0) < 1e-12 && x.arg == m::ArgError::none;
  };
  // The form: exactly one `block(x, y, z)`, no `=`, no block of statements, no named arguments. No
  // expression is named.
  CAD_CHECK(fails("  envelope\n", E::bad_envelope, 5, 0));
  CAD_CHECK(fails("  envelope block(400, 300, 250) block(1, 2, 3)\n", E::bad_envelope, 5, 0));
  CAD_CHECK(fails("  envelope size = block(400, 300, 250)\n", E::bad_envelope, 5, 0));
  CAD_CHECK(fails("  envelope block(400, 300, 250) { }\n", E::bad_envelope, 5, 0));
  CAD_CHECK(fails("  envelope block(400, 300, 250) = 5\n", E::bad_envelope, 5, 0));
  CAD_CHECK(fails("  envelope 400\n", E::bad_envelope, 5, 0));
  CAD_CHECK(fails("  envelope block\n", E::bad_envelope, 5, 0));
  CAD_CHECK(fails("  envelope block(400, 300)\n", E::bad_envelope, 5, 0));
  CAD_CHECK(fails("  envelope block(400, 300, 250, 100)\n", E::bad_envelope, 5, 0));
  CAD_CHECK(fails("  envelope box(400, 300, 250)\n", E::bad_envelope, 5, 0));
  CAD_CHECK(fails("  envelope Block(400, 300, 250)\n", E::bad_envelope, 5, 0));
  CAD_CHECK(fails("  envelope block(x: 400, y: 300, z: 250)\n", E::bad_envelope, 5, 0));
  CAD_CHECK(fails("  envelope block(400, 300, z: 250)\n", E::bad_envelope, 5, 0));
  // The form is judged before any value.
  CAD_CHECK(fails("  envelope block(nosuch, 300)\n", E::bad_envelope, 5, 0));
  // A value: the expression is named. `  envelope block(` is 17 characters, so x is at column 18.
  CAD_CHECK(fails("  envelope block(nosuch, 300, 250)\n", E::eval, 5, 18));
  CAD_CHECK(fails("  envelope block(400, nosuch, 250)\n", E::eval, 5, 23));
  CAD_CHECK(fails("  envelope block(400, 300, nosuch)\n", E::eval, 5, 28));
  CAD_CHECK(fails("  envelope block(400, 300, 1 / 0)\n", E::eval, 5, 28));
  CAD_CHECK(fails("  envelope block(30deg, 300, 250)\n", E::not_length, 5, 18));
  CAD_CHECK(fails("  envelope block(400, 30deg, 250)\n", E::not_length, 5, 23));
  CAD_CHECK(fails("  envelope block(400, 300, 30deg)\n", E::not_length, 5, 28));
  CAD_CHECK(fails("  envelope block(0, 300, 250)\n", E::not_positive, 5, 18));
  CAD_CHECK(fails("  envelope block(400, 2 - 5, 250)\n", E::not_positive, 5, 23));
  CAD_CHECK(fails("  envelope block(400, 300, 0)\n", E::not_positive, 5, 28));
  // Left to right, each value fully before the next: x's sign before y's name.
  CAD_CHECK(fails("  envelope block(0, nosuch, 250)\n", E::not_positive, 5, 18));
  CAD_CHECK(fails("  envelope block(400, 30deg, nosuch)\n", E::not_length, 5, 23));
  // The first failing statement is the one reported.
  CAD_CHECK(fails("  envelope block(0, 300, 250)\n  envelope nosuch\n", E::not_positive, 5, 18));
  // A good envelope after a bad rule: the rule's error, and no envelope.
  {
    const File f = parse("rules mill_3axis {\n  units mm\n  rule min_walls = 2\n  envelope block(400, 300, 250)\n}\n");
    CAD_REQUIRE(f.ok);
    ck::RuleSet r;
    CAD_CHECK(apply(f, r).error == E::unknown_rule && !r.has_envelope);
  }
  // bad_envelope is a new enumerator after the old ones, whose values do not move.
  CAD_CHECK(static_cast<int>(E::bad_drill) == 9 && static_cast<int>(E::bad_tap) == 10 &&
            static_cast<int>(E::unknown_thread) == 11 && static_cast<int>(E::bad_envelope) == 12);
}
