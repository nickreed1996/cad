// holes_test.cpp — acceptance tests for T-158: hole_results in cad/check/holes.hpp
// (docs/algorithms/checks.md, check 5).
//
// - SPEC §0's mount[1..4]: tapped M5x0.8, 10 deep: depth / major = 2 <= 3, one result naming the four
//   bores, the note the thread's name;
// - drilled holes: depth / drill diameter against max_drill_depth_ratio, at and over the limit; a hole
//   without a range names one bore; a range not starting at 1;
// - ops that are not holes, and holes whose type or depth cannot be read, give no result;
// - thresholds from the rule set.
#include "cad/check/holes.hpp"
#include "cad_test.hpp"

#include <cmath>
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

namespace ck = cad::check;
namespace l = cad::lang;
namespace m = cad::model;
using Names = std::vector<std::string>;

namespace {

struct File {
  l::SyntaxTree tree;
  m::ParamsResult params;
  m::FileUnits units;
  m::OpsResult ops;
  bool ok = false;
};

File parse(std::string_view body) {
  File f;
  std::vector<l::Diagnostic> d;
  const std::string src = "part \"p\" {\n  units mm\n  param deep = 50mm\n" + std::string(body) + "}\n";
  if (!l::parse_file(l::tokenize(src), f.tree, d)) return f;
  f.params = m::collect_params(f.tree, f.tree.root);
  f.units = m::file_units(f.tree, f.tree.root);
  f.ops = m::collect_ops(f.tree, f.tree.root);
  f.ok = f.params.error == m::ParamError::none && f.units.error == m::UnitsError::none &&
         f.ops.error == m::OpsError::none;
  return f;
}

std::vector<ck::CheckResult> run(const File& f, const ck::RuleSet& rules) {
  return ck::hole_results(f.tree, f.ops.ops, f.params.params, f.units.factor, rules);
}

bool near(double a, double b) { return std::fabs(a - b) < 1e-12; }

}  // namespace

CAD_TEST(bracket) {
  const File f = parse(
      "  op face_mill \"top_face\" {\n    setup top\n    depth 1\n  }\n"
      "  op hole \"mount[1..4]\" {\n    setup top\n    type tapped \"M5x0.8\"\n    depth 10\n"
      "    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))\n  }\n");
  CAD_REQUIRE(f.ok);
  const std::vector<ck::CheckResult> r = run(f, ck::RuleSet{});
  CAD_REQUIRE(r.size() == 1u);
  CAD_CHECK(r[0].rule == "tap_depth_ratio" && near(r[0].measured, 2.0) && near(r[0].required, 3.0) && r[0].ok);
  CAD_CHECK((r[0].entities == Names{"mount[1].bore", "mount[2].bore", "mount[3].bore", "mount[4].bore"}));
  CAD_CHECK(r[0].note == "M5x0.8");
  ck::RuleSet strict;
  strict.max_tap_depth_ratio = 1.5;
  const std::vector<ck::CheckResult> s = run(f, strict);
  CAD_REQUIRE(s.size() == 1u);
  CAD_CHECK(!s[0].ok && near(s[0].required, 1.5));
}

CAD_TEST(drilled) {
  const File f = parse(
      "  op hole \"pin\" {\n    type drilled\n    diameter 5\n    depth deep\n  }\n"
      "  op hole \"h[3..4]\" {\n    type drilled\n    diameter 4\n    depth 40\n  }\n"
      "  op hole \"c\" {\n    type tapped \"M10\"\n    depth 31\n  }\n");
  CAD_REQUIRE(f.ok);
  const std::vector<ck::CheckResult> r = run(f, ck::RuleSet{});
  // A drilled hole also gives a drill_size result after its ratio (T-243).
  CAD_REQUIRE(r.size() == 5u);
  CAD_CHECK(r[1].rule == "drill_size" && r[3].rule == "drill_size" && r[1].ok && r[3].ok);
  // 50 / 5 = 10: at the limit passes.
  CAD_CHECK(r[0].rule == "drill_depth_ratio" && r[0].entities == Names{"pin.bore"} && near(r[0].measured, 10.0) &&
            near(r[0].required, 10.0) && r[0].ok && r[0].note == "max_drill_depth_ratio");
  CAD_CHECK((r[2].entities == Names{"h[3].bore", "h[4].bore"}) && near(r[2].measured, 10.0) && r[2].ok);
  // M10 is M10x1.5 (major 10): 31 / 10 = 3.1 > 3.
  CAD_CHECK(r[4].rule == "tap_depth_ratio" && near(r[4].measured, 3.1) && !r[4].ok && r[4].note == "M10x1.5");
  ck::RuleSet rules;
  rules.max_drill_depth_ratio = 9.0;
  const std::vector<ck::CheckResult> s = run(f, rules);
  CAD_CHECK(!s[0].ok && !s[2].ok && near(s[0].required, 9.0));
}

CAD_TEST(skipped) {
  const File f = parse(
      "  op pocket \"p\" {\n    depth 3\n  }\n"
      "  op hole \"no_type\" {\n    depth 3\n  }\n"
      "  op hole \"bad_thread\" {\n    type tapped \"M5x0.7\"\n    depth 3\n  }\n"
      "  op hole \"no_depth\" {\n    type drilled\n    diameter 3\n  }\n"
      "  op hole \"bad_depth\" {\n    type drilled\n    diameter 3\n    depth 3deg\n  }\n"
      "  op hole \"ok\" {\n    type drilled\n    diameter 2\n    depth 3\n  }\n");
  CAD_REQUIRE(f.ok);
  const std::vector<ck::CheckResult> r = run(f, ck::RuleSet{});
  CAD_REQUIRE(r.size() == 2u);
  CAD_CHECK(r[0].entities == Names{"ok.bore"} && near(r[0].measured, 1.5));
  CAD_CHECK(r[1].rule == "drill_size" && r[1].entities == Names{"ok.bore"});
  CAD_CHECK(ck::hole_results(f.tree, {}, f.params.params, f.units.factor, ck::RuleSet{}).empty());
}
