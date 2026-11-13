// corner_rules_test.cpp — acceptance tests for T-155: CheckResult (cad/check/result.hpp) and
// corner_results (cad/check/corner_rules.hpp), docs/algorithms/checks.md check 1.
//
// - SPEC §0's bracket with no tool table: the required radius is min_tool_diameter / 2 and every corner
//   passes both rules;
// - with SPEC §5.5's tool "1/4in endmill" (radius 3.175): every corner_radius result fails, naming the
//   tool;
// - the smallest tool that reaches the corner's depth is used (a short small tool is skipped); ties in
//   diameter keep the first in table order;
// - no tool reaches: one tool_reach result per corner, nothing else for it;
// - max_depth_to_radius;
// - square corners: radius 0 fails, the edge named by its two faces in byte order, no ratio result.
#include "cad/check/corner_rules.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <string>
#include <string_view>
#include <vector>

#include "cad/check/result.hpp"
#include "cad/check/rules.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/math/vec3.hpp"
#include "cad/model/build.hpp"

namespace ck = cad::check;
namespace l = cad::lang;
namespace m = cad::model;
using cad::math::Vec3;
using Names = std::vector<std::string>;

namespace {

const Vec3 kZ{0.0, 0.0, 1.0};

m::PartState build(std::string_view corner) {
  const std::string src = std::string(
                              "part \"b\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n"
                              "  setup top { access +Z }\n"
                              "  op face_mill \"top_face\" {\n    setup top\n    depth 1\n  }\n"
                              "  op pocket \"cable_slot\" {\n    setup top\n"
                              "    profile rect(center: (50, 30), size: (40, 12))\n    depth 8\n") +
                          std::string(corner) +
                          "  }\n  op hole \"mount[1..4]\" {\n    setup top\n    type tapped \"M5x0.8\"\n"
                          "    depth 10\n    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))\n  }\n}\n";
  l::SyntaxTree tree;
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(src), tree, d)) return {};
  m::BuildResult r = m::build_part(tree, tree.root, 1e-6);
  return r.error == m::BuildError::none ? std::move(r.state) : m::PartState{};
}

bool near(double a, double b) { return std::fabs(a - b) < 1e-12; }

const char* kCorners[4] = {"cable_slot.corner[+X-Y]", "cable_slot.corner[+X+Y]", "cable_slot.corner[-X+Y]",
                           "cable_slot.corner[-X-Y]"};

}  // namespace

CAD_TEST(result_defaults) {
  const ck::CheckResult r;
  CAD_CHECK(r.rule.empty() && r.entities.empty() && r.ok && r.note.empty() && near(r.measured, 0.0) &&
            near(r.required, 0.0));
}

CAD_TEST(no_tool_table) {
  const m::PartState s = build("    corner_radius 3\n");
  CAD_REQUIRE(s.names.size() == 23u);
  const std::vector<ck::CheckResult> r = ck::corner_results(s.body, s.names, kZ, ck::RuleSet{});
  CAD_REQUIRE(r.size() == 8u);
  for (std::size_t k = 0; k < 4; ++k) {
    const ck::CheckResult& a = r[2 * k];
    const ck::CheckResult& b = r[2 * k + 1];
    CAD_CHECK(a.rule == "corner_radius" && a.entities == Names{kCorners[k]} && near(a.measured, 3.0) &&
              near(a.required, 1.5) && a.ok && a.note == "min_tool_diameter");
    CAD_CHECK(b.rule == "corner_depth_ratio" && b.entities == Names{kCorners[k]} && near(b.measured, 8.0 / 3.0) &&
              near(b.required, 8.0) && b.ok && b.note == "max_depth_to_radius");
  }
}

CAD_TEST(tool_table) {
  const m::PartState s = build("    corner_radius 3\n");
  CAD_REQUIRE(s.names.size() == 23u);
  ck::RuleSet rules;
  rules.tools = {ck::Tool{"1/4in endmill", 6.35, 25.0}};
  {
    const std::vector<ck::CheckResult> r = ck::corner_results(s.body, s.names, kZ, rules);
    CAD_REQUIRE(r.size() == 8u);
    CAD_CHECK(r[0].rule == "corner_radius" && !r[0].ok && near(r[0].measured, 3.0) && near(r[0].required, 3.175) &&
              r[0].note == "tool \"1/4in endmill\"");
    CAD_CHECK(r[1].rule == "corner_depth_ratio" && r[1].ok);
  }
  // The 2mm tool reaches only 5 (the corners are 8 deep): the 6mm one is the smallest that reaches.
  rules.tools = {ck::Tool{"10mm", 10.0, 50.0}, ck::Tool{"2mm", 2.0, 5.0}, ck::Tool{"6mm a", 6.0, 8.0},
                 ck::Tool{"6mm b", 6.0, 30.0}};
  {
    const std::vector<ck::CheckResult> r = ck::corner_results(s.body, s.names, kZ, rules);
    CAD_REQUIRE(r.size() == 8u);
    CAD_CHECK(r[2].rule == "corner_radius" && r[2].ok && near(r[2].required, 3.0) && r[2].note == "tool \"6mm a\"");
  }
  // Nothing reaches 8: one tool_reach failure per corner, with the longest reach.
  rules.tools = {ck::Tool{"short", 2.0, 5.0}, ck::Tool{"stub", 6.0, 7.5}};
  {
    const std::vector<ck::CheckResult> r = ck::corner_results(s.body, s.names, kZ, rules);
    CAD_REQUIRE(r.size() == 4u);
    for (std::size_t k = 0; k < 4; ++k)
      CAD_CHECK(r[k].rule == "tool_reach" && !r[k].ok && near(r[k].measured, 8.0) && near(r[k].required, 7.5) &&
                r[k].note == "no tool reaches" && r[k].entities == Names{kCorners[k]});
  }
  // A reach equal to the depth reaches.
  rules.tools = {ck::Tool{"exact", 4.0, 8.0}};
  CAD_CHECK(ck::corner_results(s.body, s.names, kZ, rules)[0].note == "tool \"exact\"");
}

CAD_TEST(depth_ratio) {
  const m::PartState s = build("    corner_radius 3\n");
  CAD_REQUIRE(s.names.size() == 23u);
  ck::RuleSet rules;
  rules.max_depth_to_radius = 2.0;
  const std::vector<ck::CheckResult> r = ck::corner_results(s.body, s.names, kZ, rules);
  CAD_REQUIRE(r.size() == 8u);
  CAD_CHECK(r[0].ok && !r[1].ok && near(r[1].required, 2.0));
  // Exactly at the limit passes.
  rules.max_depth_to_radius = 8.0 / 3.0;
  CAD_CHECK(ck::corner_results(s.body, s.names, kZ, rules)[1].ok);
}

CAD_TEST(square_corners) {
  const m::PartState s = build("");
  CAD_REQUIRE(s.names.size() == 19u);
  const std::vector<ck::CheckResult> r = ck::corner_results(s.body, s.names, kZ, ck::RuleSet{});
  CAD_REQUIRE(r.size() == 4u);
  const Names pairs[4] = {{"cable_slot.wall[+X]", "cable_slot.wall[-Y]"},
                          {"cable_slot.wall[-X]", "cable_slot.wall[-Y]"},
                          {"cable_slot.wall[+X]", "cable_slot.wall[+Y]"},
                          {"cable_slot.wall[+Y]", "cable_slot.wall[-X]"}};
  for (std::size_t k = 0; k < 4; ++k)
    CAD_CHECK(r[k].rule == "corner_radius" && !r[k].ok && near(r[k].measured, 0.0) && near(r[k].required, 1.5) &&
              r[k].entities == pairs[k]);
  // Nothing along X is checked from a Z setup; from X, the floor's long edges.
  CAD_CHECK(ck::corner_results(s.body, s.names, Vec3{1.0, 0.0, 0.0}, ck::RuleSet{}).size() == 2u);
}
