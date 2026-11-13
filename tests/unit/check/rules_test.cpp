// rules_test.cpp — acceptance tests for T-153: RuleSet, Tool and apply_rules in cad/check/rules.hpp
// (docs/algorithms/checks.md, "Rules and tools").
//
// - the built-in defaults;
// - a part's process block: tools in order, rules set, other statements (stock) ignored, lengths in the
//   file's units (inches), ratios as plain numbers, parameters in values;
// - precedence: a project rule file, then the part: a tool of the same name replaced in place, new
//   tools appended, a rule set twice keeps the last value;
// - every error, with the statement (and expression, and op_length's error) it names, and the rule set
//   unchanged.
#include "cad/check/rules.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/op_args.hpp"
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

// The first direct child of the root with this keyword (the root itself for "").
l::StmtId find(const File& f, std::string_view keyword) {
  if (keyword.empty()) return f.tree.root;
  for (const l::StmtId id : f.tree.statements[f.tree.root].body)
    if (f.tree.statements[id].keyword == keyword) return id;
  return f.tree.root;
}

ck::RuleResult apply(const File& f, std::string_view keyword, ck::RuleSet& r) {
  return ck::apply_rules(f.tree, find(f, keyword), f.params.params, f.factor, r);
}

bool near(double a, double b) { return std::fabs(a - b) < 1e-12; }

bool same(const ck::RuleSet& a, const ck::RuleSet& b) {
  if (a.tools.size() != b.tools.size()) return false;
  for (std::size_t i = 0; i < a.tools.size(); ++i)
    if (a.tools[i].name != b.tools[i].name || !near(a.tools[i].diameter, b.tools[i].diameter) ||
        !near(a.tools[i].reach, b.tools[i].reach))
      return false;
  return near(a.min_tool_diameter, b.min_tool_diameter) && near(a.max_depth_to_radius, b.max_depth_to_radius) &&
         near(a.min_wall, b.min_wall) && near(a.min_floor, b.min_floor) &&
         near(a.max_drill_depth_ratio, b.max_drill_depth_ratio) && near(a.max_tap_depth_ratio, b.max_tap_depth_ratio);
}

}  // namespace

CAD_TEST(defaults) {
  const ck::RuleSet r;
  CAD_CHECK(near(r.min_tool_diameter, 3.0) && near(r.max_depth_to_radius, 8.0) && near(r.min_wall, 1.0) &&
            near(r.min_floor, 1.0) && near(r.max_drill_depth_ratio, 10.0) && near(r.max_tap_depth_ratio, 3.0));
  CAD_CHECK(r.tools.empty());
}

CAD_TEST(part_block) {
  const File f = parse(
      "part \"p\" {\n"
      "  units mm\n"
      "  param w = 1.5mm\n"
      "  process mill_3axis {\n"
      "    stock block(100, 60, 20)\n"
      "    tool \"1/4in endmill\" { diameter 6.35mm\n reach 25 }\n"
      "    tool \"3mm endmill\" {\n      reach 12mm\n      diameter 3\n    }\n"
      "    rule min_wall = w\n"
      "    rule max_depth_to_radius = 6\n"
      "    foo 1\n"
      "  }\n"
      "}\n");
  CAD_REQUIRE(f.ok);
  ck::RuleSet r;
  const ck::RuleResult res = apply(f, "process", r);
  CAD_REQUIRE(res.error == ck::RuleError::none);
  CAD_CHECK(res.stmt == 0u && res.expr == 0u && res.arg == m::ArgError::none);
  CAD_REQUIRE(r.tools.size() == 2u);
  CAD_CHECK(r.tools[0].name == "1/4in endmill" && near(r.tools[0].diameter, 6.35) && near(r.tools[0].reach, 25.0));
  CAD_CHECK(r.tools[1].name == "3mm endmill" && near(r.tools[1].diameter, 3.0) && near(r.tools[1].reach, 12.0));
  CAD_CHECK(near(r.min_wall, 1.5) && near(r.max_depth_to_radius, 6.0));
  CAD_CHECK(near(r.min_floor, 1.0) && near(r.min_tool_diameter, 3.0));
}

CAD_TEST(inches) {
  const File f = parse(
      "part \"p\" {\n  units in\n  process mill_3axis {\n"
      "    tool \"t\" { diameter 0.25\n reach 1 }\n"
      "    rule min_floor = 0.04\n    rule min_tool_diameter = 2mm\n    rule max_drill_depth_ratio = 12\n"
      "    rule min_wall = 0.05in\n    rule max_tap_depth_ratio = 2.5\n  }\n}\n");
  CAD_REQUIRE(f.ok);
  ck::RuleSet r;
  CAD_REQUIRE(apply(f, "process", r).error == ck::RuleError::none);
  CAD_REQUIRE(r.tools.size() == 1u);
  CAD_CHECK(near(r.tools[0].diameter, 6.35) && near(r.tools[0].reach, 25.4));
  CAD_CHECK(near(r.min_floor, 0.04 * 25.4) && near(r.min_tool_diameter, 2.0) && near(r.max_drill_depth_ratio, 12.0));
  CAD_CHECK(near(r.min_wall, 0.05 * 25.4) && near(r.max_tap_depth_ratio, 2.5));
}

CAD_TEST(precedence) {
  const File project = parse(
      "rules mill_3axis {\n"
      "  tool \"a\" { diameter 6\n reach 20 }\n"
      "  tool \"b\" { diameter 3\n reach 10 }\n"
      "  rule min_wall = 2mm\n"
      "  rule min_floor = 2mm\n"
      "}\n");
  const File part = parse(
      "part \"p\" {\n  units mm\n  process mill_3axis {\n"
      "    tool \"c\" { diameter 1\n reach 4 }\n"
      "    tool \"a\" { diameter 8\n reach 30 }\n"
      "    rule min_wall = 1.2mm\n    rule min_wall = 1.4mm\n  }\n}\n");
  CAD_REQUIRE(project.ok && part.ok);
  ck::RuleSet r;
  CAD_REQUIRE(apply(project, "", r).error == ck::RuleError::none);
  CAD_REQUIRE(apply(part, "process", r).error == ck::RuleError::none);
  CAD_REQUIRE(r.tools.size() == 3u);
  CAD_CHECK(r.tools[0].name == "a" && near(r.tools[0].diameter, 8.0) && near(r.tools[0].reach, 30.0));
  CAD_CHECK(r.tools[1].name == "b" && near(r.tools[1].diameter, 3.0));
  CAD_CHECK(r.tools[2].name == "c" && near(r.tools[2].diameter, 1.0) && near(r.tools[2].reach, 4.0));
  CAD_CHECK(near(r.min_wall, 1.4) && near(r.min_floor, 2.0));
}

CAD_TEST(errors) {
  const char* head = "part \"p\" {\n  units mm\n  param w = 2mm\n  process mill_3axis {\n";  // lines 1-4
  // Each case: the process block's body (starting on line 5), the error, the line of the statement it
  // names, and whether an expression is named.
  struct Case {
    const char* body;
    ck::RuleError error;
    std::uint32_t line;
    bool expr;
    m::ArgError arg;
  };
  const Case cases[] = {
      {"    tool \"t\"\n", ck::RuleError::bad_tool, 5, false, m::ArgError::none},
      {"    tool t { diameter 3\n reach 4 }\n", ck::RuleError::bad_tool, 5, false, m::ArgError::none},
      {"    tool \"t\" { diameter 3 }\n", ck::RuleError::tool_value, 5, false, m::ArgError::missing},
      {"    tool \"t\" {\n      diameter 0\n      reach 4\n    }\n", ck::RuleError::tool_value, 6, true,
       m::ArgError::not_positive},
      {"    tool \"t\" {\n      diameter 3\n      reach 4deg\n    }\n", ck::RuleError::tool_value, 7, true,
       m::ArgError::not_length},
      {"    rule min_wall 2\n", ck::RuleError::bad_rule, 5, false, m::ArgError::none},
      {"    rule min_wall\n", ck::RuleError::bad_rule, 5, false, m::ArgError::none},
      {"    rule \"min_wall\" = 2\n", ck::RuleError::bad_rule, 5, false, m::ArgError::none},
      {"    rule min_walls = 2\n", ck::RuleError::unknown_rule, 5, true, m::ArgError::none},
      {"    rule min_wall = q\n", ck::RuleError::eval, 5, true, m::ArgError::none},
      {"    rule min_wall = 3deg\n", ck::RuleError::not_length, 5, true, m::ArgError::none},
      {"    rule max_depth_to_radius = 4mm\n", ck::RuleError::not_number, 5, true, m::ArgError::none},
      {"    rule max_tap_depth_ratio = w\n", ck::RuleError::not_number, 5, true, m::ArgError::none},
      {"    rule min_floor = 0\n", ck::RuleError::not_positive, 5, true, m::ArgError::none},
      {"    rule max_drill_depth_ratio = -1\n", ck::RuleError::not_positive, 5, true, m::ArgError::none},
      // The first failure wins, and nothing before it is kept.
      {"    rule min_wall = 5mm\n    tool \"t\" { diameter 3\n reach 4 }\n    rule min_floor = 0\n",
       ck::RuleError::not_positive, 8, true, m::ArgError::none},
  };
  for (const Case& c : cases) {
    const File f = parse(std::string(head) + c.body + "  }\n}\n");
    CAD_REQUIRE(f.ok);
    ck::RuleSet r;
    r.tools.push_back(ck::Tool{"keep", 1.0, 2.0});
    const ck::RuleSet before = r;
    const ck::RuleResult res = apply(f, "process", r);
    CAD_CHECK(res.error == c.error && res.arg == c.arg);
    CAD_CHECK(f.tree.statements[res.stmt].line == c.line);
    CAD_CHECK((res.expr != 0u) == c.expr);
    if (c.expr) CAD_CHECK(f.tree.exprs[res.expr].line == c.line);
    CAD_CHECK(same(r, before));
  }
  // unknown_rule names the rule's name; eval and the value errors name the value.
  const File f = parse(std::string(head) + "    rule min_walls = 2\n  }\n}\n");
  ck::RuleSet r;
  const ck::RuleResult res = apply(f, "process", r);
  CAD_CHECK(res.error == ck::RuleError::unknown_rule && f.tree.exprs[res.expr].kind == l::ExprKind::Name &&
            f.tree.exprs[res.expr].text == "min_walls");
}
