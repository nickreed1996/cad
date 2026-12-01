// holes_skip_test.cpp — acceptance tests for T-438: the hole check results name only the instances the
// op makes (cad/check/holes.hpp; SPEC §3.4.2 skip, SPEC §5.5 entities).
//
// - a pattern with `skip [2]`: drill_depth_ratio and drill_size name instances 1, 3 and 4, not 2;
//   a tapped pattern with two skipped: the others;
// - no skip: every instance, as before; a skip list that cannot be read: no result (the build reports
//   it).
#include "cad/check/holes.hpp"
#include "cad_test.hpp"

#include <string>
#include <vector>

#include "cad/check/rules.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/op_list.hpp"
#include "cad/model/params.hpp"

namespace l = cad::lang;
namespace md = cad::model;
namespace ck = cad::check;

namespace {

std::vector<ck::CheckResult> holes(const std::string& src) {
  l::SyntaxTree tree;
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(src), tree, d)) return {};
  const md::OpsResult ops = md::collect_ops(tree, tree.root);
  const md::ParamsResult params = md::collect_params(tree, tree.root);
  const ck::RuleSet rules{};
  return ck::hole_results(tree, ops.ops, params.params, 1.0, rules);
}

std::string part(const std::string& type, const std::string& skip) {
  return "part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n  setup top { access +Z }\n"
         "  op hole \"m[1..4]\" {\n    setup top\n    type " + type + "\n    depth 10\n"
         "    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))\n" + skip + "  }\n}\n";
}

using Names = std::vector<std::string>;

}  // namespace

CAD_TEST(skipped_instances_are_not_named) {
  const std::vector<ck::CheckResult> v = holes(part("drilled\n    diameter 5", "    skip [2]\n"));
  CAD_REQUIRE(v.size() == 2u);
  CAD_CHECK(v[0].rule == "drill_depth_ratio" && v[0].entities == (Names{"m[1].bore", "m[3].bore", "m[4].bore"}));
  CAD_CHECK(v[1].rule == "drill_size" && v[1].entities == (Names{"m[1].bore", "m[3].bore", "m[4].bore"}));
  const std::vector<ck::CheckResult> t = holes(part("tapped \"M5x0.8\"", "    skip [1, 4]\n"));
  CAD_REQUIRE(t.size() == 1u);
  CAD_CHECK(t[0].rule == "tap_depth_ratio" && t[0].entities == (Names{"m[2].bore", "m[3].bore"}));
}

CAD_TEST(unchanged_otherwise) {
  const std::vector<ck::CheckResult> v = holes(part("drilled\n    diameter 5", ""));
  CAD_REQUIRE(v.size() == 2u);
  CAD_CHECK(v[0].entities == (Names{"m[1].bore", "m[2].bore", "m[3].bore", "m[4].bore"}));
  // A skip list that cannot be read (an instance out of the range): the op gives no result.
  CAD_CHECK(holes(part("drilled\n    diameter 5", "    skip [9]\n")).empty());
}
