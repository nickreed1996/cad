// hole_reamed_test.cpp — acceptance tests for T-290: `type reamed` (SPEC §4.1, D-024).
//
// - read_hole_type (cad/model/hole.hpp): `type reamed` with a `diameter` is read exactly like a
//   drilled hole, with kind reamed; the same errors as drilled;
// - hole_results (cad/check/holes.hpp): a reamed hole gets drill_depth_ratio and NO drill_size
//   result, with or without a project drill table; drilled and tapped holes are as before;
// - end to end: a part with a reamed hole of a size no drill has builds and passes `cad check`.
#include "cad/check/holes.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/check/result.hpp"
#include "cad/check/rules.hpp"
#include "cad/cli/check_cmd.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/build.hpp"
#include "cad/model/hole.hpp"
#include "cad/model/op_list.hpp"
#include "cad/model/params.hpp"
#include "cad/model/units.hpp"

namespace l = cad::lang;
namespace m = cad::model;
namespace ck = cad::check;
using Names = std::vector<std::string>;

namespace {

bool near(double a, double b) { return std::fabs(a - b) < 1e-12; }

std::string hole(std::string_view name, std::string_view type_and_size, std::string_view depth = "12") {
  return "  op hole \"" + std::string(name) + "\" {\n    type " + std::string(type_and_size) + "\n    depth " +
         std::string(depth) + "\n  }\n";
}

struct Parsed {
  l::SyntaxTree tree;
  m::ParamsResult params;
  m::FileUnits units;
  m::OpsResult ops;
  bool ok = false;
};

Parsed parse(std::string_view body, std::string_view units = "mm") {
  Parsed p;
  std::vector<l::Diagnostic> d;
  const std::string src = "part \"p\" {\n  units " + std::string(units) + "\n" + std::string(body) + "}\n";
  if (!l::parse_file(l::tokenize(src), p.tree, d)) return p;
  p.params = m::collect_params(p.tree, p.tree.root);
  p.units = m::file_units(p.tree, p.tree.root);
  p.ops = m::collect_ops(p.tree, p.tree.root);
  p.ok = p.params.error == m::ParamError::none && p.units.error == m::UnitsError::none && p.ops.error == m::OpsError::none;
  return p;
}

m::HoleSpec spec(const Parsed& p, std::size_t op = 0) {
  return m::read_hole_type(p.tree, p.ops.ops[op].stmt, p.params.params, p.units.factor);
}

std::vector<ck::CheckResult> results(std::string_view body, const std::vector<double>& drills = {}, const Names& taps = {}) {
  const Parsed p = parse(body);
  if (!p.ok) return {};
  ck::RuleSet rules;
  rules.drills = drills;
  rules.taps = taps;
  return ck::hole_results(p.tree, p.ops.ops, p.params.params, p.units.factor, rules);
}

}  // namespace

CAD_TEST(reamed_is_read_like_drilled) {
  {
    const Parsed p = parse(hole("a", "reamed\n    diameter 6") + hole("b", "drilled\n    diameter 6") +
                           hole("c", "tapped \"M6\""));
    CAD_REQUIRE(p.ok && p.ops.ops.size() == 3u);
    const m::HoleSpec a = spec(p, 0);
    const m::HoleSpec b = spec(p, 1);
    const m::HoleSpec c = spec(p, 2);
    CAD_CHECK(a.error == m::HoleError::none && a.kind == m::HoleKind::reamed && near(a.drill_diameter, 6.0) &&
              a.thread == nullptr);
    CAD_CHECK(b.error == m::HoleError::none && b.kind == m::HoleKind::drilled && near(b.drill_diameter, 6.0));
    CAD_CHECK(c.kind == m::HoleKind::tapped && c.thread != nullptr);
    // stmt is the type statement, diameter op_length's result — as for drilled.
    CAD_CHECK(p.tree.statements[a.stmt].keyword == "type" && a.expr == 0u && a.diameter.error == m::ArgError::none &&
              near(a.diameter.mm, 6.0));
    // The enumerators keep their values: reamed is appended.
    CAD_CHECK(static_cast<int>(m::HoleKind::drilled) == 0 && static_cast<int>(m::HoleKind::tapped) == 1 &&
              static_cast<int>(m::HoleKind::reamed) == 2);
  }
  {  // an expression, a parameter and an inch file
    const Parsed p = parse("  param d = 4\n" + hole("a", "reamed\n    diameter d * 2"));
    CAD_REQUIRE(p.ok);
    CAD_CHECK(spec(p).kind == m::HoleKind::reamed && near(spec(p).drill_diameter, 8.0));
    const Parsed q = parse(hole("a", "reamed\n    diameter 0.25"), "in");
    CAD_REQUIRE(q.ok);
    CAD_CHECK(spec(q).kind == m::HoleKind::reamed && near(spec(q).drill_diameter, 6.35));
  }
}

CAD_TEST(reamed_errors_are_drilleds) {
  {  // an extra argument
    const Parsed p = parse(hole("a", "reamed 6\n    diameter 6"));
    CAD_REQUIRE(p.ok);
    const m::HoleSpec s = spec(p);
    CAD_CHECK(s.error == m::HoleError::bad_type && s.kind == m::HoleKind::drilled && p.tree.statements[s.stmt].keyword == "type");
  }
  {  // no diameter
    const Parsed p = parse(hole("a", "reamed"));
    CAD_REQUIRE(p.ok);
    const m::HoleSpec s = spec(p);
    CAD_CHECK(s.error == m::HoleError::diameter && s.diameter.error == m::ArgError::missing && s.kind == m::HoleKind::drilled &&
              near(s.drill_diameter, 0.0));
  }
  {  // a diameter that is no length
    const Parsed p = parse(hole("a", "reamed\n    diameter \"six\""));
    CAD_REQUIRE(p.ok);
    CAD_CHECK(spec(p).error == m::HoleError::diameter && spec(p).kind == m::HoleKind::drilled);
  }
  {  // other names are still unknown, byte for byte
    for (const char* name : {"Reamed", "ream", "reamed_", "bored"}) {
      const Parsed p = parse(hole("a", std::string(name) + "\n    diameter 6"));
      CAD_REQUIRE(p.ok);
      CAD_CHECK(spec(p).error == m::HoleError::unknown_type);
    }
  }
}

CAD_TEST(a_reamed_hole_gets_the_depth_ratio_only) {
  // 6.02 is no drill size; a reamer cuts the finished size, so there is no drill_size result.
  const std::string body = hole("r[1..2]", "reamed\n    diameter 6.02") + hole("d", "drilled\n    diameter 6.02") +
                           hole("t", "tapped \"M6\"") + hole("deep", "reamed\n    diameter 4", "48");
  const std::vector<ck::CheckResult> r = results(body);
  CAD_REQUIRE(r.size() == 5u);
  CAD_CHECK(r[0].rule == "drill_depth_ratio" && r[0].entities == Names({"r[1].bore", "r[2].bore"}) &&
            near(r[0].measured, 12.0 / 6.02) && near(r[0].required, 10.0) && r[0].ok && r[0].note == "max_drill_depth_ratio");
  CAD_CHECK(r[1].rule == "drill_depth_ratio" && r[1].entities == Names{"d.bore"});
  CAD_CHECK(r[2].rule == "drill_size" && !r[2].ok && r[2].entities == Names{"d.bore"});
  CAD_CHECK(r[3].rule == "tap_depth_ratio" && r[3].note == "M6x1");
  // The depth limit still holds for a reamed hole: 48 / 4 = 12 > 10.
  CAD_CHECK(r[4].rule == "drill_depth_ratio" && r[4].entities == Names{"deep.bore"} && near(r[4].measured, 12.0) && !r[4].ok);
}

CAD_TEST(the_project_tables_do_not_touch_a_reamed_hole) {
  const std::string body = hole("r", "reamed\n    diameter 6.02") + hole("d", "drilled\n    diameter 5") + hole("t", "tapped \"M6\"");
  const std::vector<ck::CheckResult> r = results(body, {3.3, 5.0}, {"M6x1"});
  CAD_REQUIRE(r.size() == 5u);
  CAD_CHECK(r[0].rule == "drill_depth_ratio" && r[0].entities == Names{"r.bore"});
  CAD_CHECK(r[1].rule == "drill_depth_ratio" && r[2].rule == "drill_size" && r[2].ok && r[2].note == "project table");
  CAD_CHECK(r[3].rule == "tap_depth_ratio" && r[4].rule == "tap_size" && r[4].ok);
  // Only a reamed hole: one result, whatever the tables hold.
  const std::vector<ck::CheckResult> q = results(hole("r", "reamed\n    diameter 6.02"), {1.0}, {"M3x0.5"});
  CAD_REQUIRE(q.size() == 1u);
  CAD_CHECK(q[0].rule == "drill_depth_ratio" && q[0].ok);
}

CAD_TEST(end_to_end) {
  const auto part = [](std::string_view type) {
    return "part \"p\" {\n  units mm\n  process mill_3axis {\n    stock block(100, 60, 20)\n  }\n  setup top { access +Z }\n"
           "  op hole \"m\" {\n    setup top\n    type " + std::string(type) +
           "\n    diameter 6.02\n    depth 10\n    pattern grid(origin: (50, 30), pitch: (1, 1), count: (1, 1))\n  }\n}\n";
  };
  // The same body as a drilled hole of that diameter.
  std::size_t faces[2] = {0, 0};
  int k = 0;
  for (const char* type : {"reamed", "drilled"}) {
    l::SyntaxTree tree;
    std::vector<l::Diagnostic> d;
    CAD_REQUIRE(l::parse_file(l::tokenize(part(type)), tree, d));
    const m::BuildResult b = m::build_part(tree, tree.root, 1e-6);
    CAD_REQUIRE(b.error == m::BuildError::none);
    faces[k++] = b.state.body.faces.size();
  }
  CAD_CHECK(faces[0] == faces[1] && faces[0] > 6u);
  cad::cli::CheckOptions o;
  o.file = "p.part";
  o.all = true;
  const cad::cli::CheckRun reamed = cad::cli::run_check(part("reamed"), o, nullptr);
  CAD_CHECK(reamed.status == 0 && reamed.err.empty());
  CAD_CHECK(reamed.out.find("m.bore: drill_depth_ratio") != std::string::npos &&
            reamed.out.find("drill_size") == std::string::npos);
  const cad::cli::CheckRun drilled = cad::cli::run_check(part("drilled"), o, nullptr);
  CAD_CHECK(drilled.status == 1 && drilled.out.find("FAIL m.bore: drill_size") != std::string::npos);
}
