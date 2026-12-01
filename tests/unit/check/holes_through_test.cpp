// holes_through_test.cpp — acceptance tests for T-437: the hole checks of a `depth through` hole use the
// depth the build found (cad/check/holes.hpp, cad/check/run_checks.hpp; D-065 point 9).
//
// - a drilled and a tapped hole through a 4 mm lid: drill_depth_ratio 4 / 5.5, tap_depth_ratio 4 / 5;
// - a pattern whose instances go through different depths: the deepest;
// - without the built part (the five-argument hole_results) a through hole gives no result, as before;
//   blind holes give what they gave.
#include "cad/check/holes.hpp"
#include "cad_test.hpp"

#include <string>
#include <vector>

#include "cad/check/rules.hpp"
#include "cad/check/run_checks.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/build.hpp"
#include "cad/model/op_list.hpp"
#include "cad/model/params.hpp"
#include "cad/model/units.hpp"

namespace l = cad::lang;
namespace md = cad::model;
namespace ck = cad::check;

namespace {

struct Built {
  l::SyntaxTree tree;
  md::BuildResult r;
  md::OpsResult ops;
  md::ParamsResult params;
  bool ok = false;
};

Built build(const std::string& src) {
  Built b;
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(src), b.tree, d)) return b;
  b.r = md::build_part(b.tree, b.tree.root, 1e-6);
  b.ops = md::collect_ops(b.tree, b.tree.root);
  b.params = md::collect_params(b.tree, b.tree.root);
  b.ok = b.r.error == md::BuildError::none;
  return b;
}

std::vector<ck::CheckResult> holes(const Built& b, bool with_state) {
  const ck::RuleSet rules{};
  return with_state ? ck::hole_results(b.tree, b.ops.ops, b.params.params, 1.0, rules, &b.r.state)
                    : ck::hole_results(b.tree, b.ops.ops, b.params.params, 1.0, rules);
}

const ck::CheckResult* find(const std::vector<ck::CheckResult>& v, const std::string& rule, const std::string& first) {
  for (const ck::CheckResult& r : v)
    if (r.rule == rule && !r.entities.empty() && r.entities[0] == first) return &r;
  return nullptr;
}

bool same(double a, double b) { return !(a < b) && !(a > b); }

const std::string kLid =
    "part \"lid\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 4) }\n  setup top { access +Z }\n"
    "  op hole \"h\" {\n    setup top\n    type drilled\n    diameter 5.5\n    depth through\n"
    "    pattern grid(origin: (10, 10), pitch: (1, 1), count: (1, 1))\n  }\n"
    "  op hole \"t\" {\n    setup top\n    type tapped \"M5x0.8\"\n    depth through\n"
    "    pattern grid(origin: (50, 30), pitch: (1, 1), count: (1, 1))\n  }\n"
    "  op hole \"b\" {\n    setup top\n    type drilled\n    diameter 5\n    depth 2\n"
    "    pattern grid(origin: (80, 30), pitch: (1, 1), count: (1, 1))\n  }\n}\n";

}  // namespace

CAD_TEST(a_lid) {
  const Built b = build(kLid);
  CAD_REQUIRE(b.ok);
  const std::vector<ck::CheckResult> v = holes(b, true);
  const ck::CheckResult* h = find(v, "drill_depth_ratio", "h.bore");
  const ck::CheckResult* t = find(v, "tap_depth_ratio", "t.bore");
  const ck::CheckResult* bl = find(v, "drill_depth_ratio", "b.bore");
  CAD_REQUIRE(h != nullptr && t != nullptr && bl != nullptr);
  CAD_CHECK(same(h->measured, 4.0 / 5.5) && h->ok);
  CAD_CHECK(same(t->measured, 4.0 / 5.0) && t->ok);
  CAD_CHECK(same(bl->measured, 2.0 / 5.0));
  // drill_size follows the ratio for the drilled through hole as for any drilled hole.
  CAD_CHECK(find(v, "drill_size", "h.bore") != nullptr);
  // Without the part: the through holes give nothing, the blind one what it gave.
  const std::vector<ck::CheckResult> w = holes(b, false);
  CAD_CHECK(find(w, "drill_depth_ratio", "h.bore") == nullptr && find(w, "tap_depth_ratio", "t.bore") == nullptr);
  const ck::CheckResult* bw = find(w, "drill_depth_ratio", "b.bore");
  CAD_CHECK(bw != nullptr && same(bw->measured, 2.0 / 5.0));
  // run_checks passes the part: its results hold the through ratio.
  const ck::ChecksRun run = ck::run_checks(b.tree, b.r.state, nullptr);
  CAD_CHECK(find(run.results, "drill_depth_ratio", "h.bore") != nullptr);
}

CAD_TEST(the_deepest_instance) {
  // A 20 mm block with a 10 mm recess cut 5 deep from below under the first instance: it goes through
  // 15, the second 20. The ratio is the deeper one's, 20 / 4.
  const Built b = build(
      "part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n"
      "  setup top { access +Z }\n  setup under { access -Z }\n"
      "  op hole \"u\" {\n    setup under\n    type drilled\n    diameter 20\n    depth 5\n"
      "    pattern grid(origin: (25, 30), pitch: (1, 1), count: (1, 1))\n  }\n"
      "  op hole \"h[1..2]\" {\n    setup top\n    type drilled\n    diameter 4\n    depth through\n"
      "    pattern grid(origin: (25, 30), pitch: (50, 1), count: (2, 1))\n  }\n}\n");
  CAD_REQUIRE(b.ok);
  const std::vector<ck::CheckResult> v = holes(b, true);
  const ck::CheckResult* h = find(v, "drill_depth_ratio", "h[1].bore");
  CAD_REQUIRE(h != nullptr);
  CAD_CHECK(same(h->measured, 20.0 / 4.0));
  CAD_CHECK(h->entities.size() == 2u && h->entities[1] == "h[2].bore");
}
