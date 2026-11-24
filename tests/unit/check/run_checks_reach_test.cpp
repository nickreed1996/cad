// run_checks_reach_test.cpp — acceptance tests for T-233: run_checks runs check 2, reachability
// (reach_results of T-232), with each face's access direction taken from the setup of the op that
// cut it (face_accesses, cad/check/run_checks.hpp).
//
// - face_accesses: a name's op is looked up among the ops' access directions; a stock face, an op
//   with no entry and an empty name give the zero vector; the first entry of an op wins;
// - the bracket: one passing reach result per cut face, in face index order, after the corner
//   rules and before the thicknesses;
// - a part cut from two setups: each op's faces are judged from its own setup;
// - a rule error still ends the run with no results.
#include "cad/check/run_checks.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <string>
#include <string_view>
#include <vector>

#include "cad/check/result.hpp"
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

struct Built {
  l::SyntaxTree tree;
  m::BuildResult build;
  bool ok = false;
};

// SPEC §0's bracket with two holes; `extra` goes into the process block, `more` after the hole op.
Built build(std::string_view extra, std::string_view more = "") {
  Built b;
  const std::string src = std::string("part \"b\" {\n  units mm\n  process mill_3axis {\n    stock block(100, 60, 20)\n") +
                          std::string(extra) +
                          "  }\n  setup top { access +Z }\n  setup front { access -Y }\n"
                          "  op face_mill \"top_face\" {\n    setup top\n    depth 1\n  }\n"
                          "  op pocket \"cable_slot\" {\n    setup top\n"
                          "    profile rect(center: (50, 30), size: (40, 12))\n    depth 8\n    corner_radius 3\n  }\n"
                          "  op hole \"mount[1..2]\" {\n    setup top\n    type drilled\n    diameter 5\n    depth 10\n"
                          "    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 1))\n  }\n" +
                          std::string(more) + "}\n";
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(src), b.tree, d)) return b;
  b.build = m::build_part(b.tree, b.tree.root, 1e-6);
  b.ok = b.build.error == m::BuildError::none;
  return b;
}

bool is(Vec3 a, double x, double y, double z) {
  return std::fabs(a.x - x) < 1e-12 && std::fabs(a.y - y) < 1e-12 && std::fabs(a.z - z) < 1e-12;
}

// The results with rule "reach", in order.
std::vector<ck::CheckResult> reach_of(const ck::ChecksRun& r) {
  std::vector<ck::CheckResult> out;
  for (const ck::CheckResult& c : r.results)
    if (c.rule == "reach") out.push_back(c);
  return out;
}

}  // namespace

CAD_TEST(face_accesses_by_op) {
  const std::vector<ck::OpAccess> acc = {{"top_face", {0.0, 0.0, 1.0}},
                                         {"window", {0.0, -1.0, 0.0}},
                                         {"mount", {1.0, 0.0, 0.0}},
                                         {"window", {0.0, 0.0, -1.0}}};
  const Names names = {"stock.bottom", "top_face.floor",  "window.wall[+X]", "mount[3].bore", "mount[12].floor",
                       "other.floor",  "",                "window",          "top_face.floor{slot.wall[+X]}#1",
                       "mounting.floor", "Mount[1].bore"};
  const std::vector<Vec3> a = ck::face_accesses(acc, names);
  CAD_REQUIRE(a.size() == names.size());
  CAD_CHECK(is(a[0], 0.0, 0.0, 0.0));    // a stock face: no op cut it
  CAD_CHECK(is(a[1], 0.0, 0.0, 1.0));
  CAD_CHECK(is(a[2], 0.0, -1.0, 0.0));   // the first entry of an op wins
  CAD_CHECK(is(a[3], 1.0, 0.0, 0.0) && is(a[4], 1.0, 0.0, 0.0));   // a pattern instance: the op's base name
  CAD_CHECK(is(a[5], 0.0, 0.0, 0.0) && is(a[6], 0.0, 0.0, 0.0));   // an op with no entry; an empty name
  CAD_CHECK(is(a[7], 0.0, -1.0, 0.0));   // a name that is only the op
  CAD_CHECK(is(a[8], 0.0, 0.0, 1.0));    // a split face keeps its op
  CAD_CHECK(is(a[9], 0.0, 0.0, 0.0) && is(a[10], 0.0, 0.0, 0.0));  // exact names only
  for (const Vec3 v : a) CAD_CHECK(!std::signbit(v.x) || v.x < 0.0);
  // No ops: every face is left out. No names: nothing.
  const std::vector<Vec3> none = ck::face_accesses(std::vector<ck::OpAccess>{}, names);
  CAD_REQUIRE(none.size() == names.size());
  for (const Vec3 v : none) CAD_CHECK(is(v, 0.0, 0.0, 0.0));
  CAD_CHECK(ck::face_accesses(acc, Names{}).empty());
}

CAD_TEST(the_bracket) {
  const Built b = build("");
  CAD_REQUIRE(b.ok);
  const Names& names = b.build.state.names;
  CAD_REQUIRE(names.size() == 19u);
  const ck::ChecksRun r = ck::run_checks(b.tree, b.build.state, nullptr);
  CAD_REQUIRE(r.rules_ok && r.ok);
  // 8 corner results, 14 reach results (every face but the 5 stock faces), 14 thickness results,
  // 2 hole results (the depth ratio and the drill size) — in that order.
  CAD_REQUIRE(r.results.size() == 38u);
  for (std::size_t k = 0; k < 8; ++k) CAD_CHECK(r.results[k].rule.rfind("corner_", 0) == 0);
  std::size_t k = 8;
  for (std::size_t f = 0; f < names.size(); ++f) {
    if (names[f].rfind("stock.", 0) == 0) continue;
    CAD_REQUIRE(k < 22u);
    const ck::CheckResult& c = r.results[k];
    CAD_CHECK(c.rule == "reach" && c.entities == Names{names[f]} && c.ok && c.note == "access");
    ++k;
  }
  CAD_CHECK(k == 22u);
  for (std::size_t i = 22; i < 36; ++i) CAD_CHECK(r.results[i].rule.ends_with("_thickness"));
  CAD_CHECK(r.results[36].rule == "drill_depth_ratio" && r.results[37].rule == "drill_size" && r.results[37].ok);
  CAD_CHECK(reach_of(r).size() == 14u);
}

CAD_TEST(two_setups) {
  // A pocket cut from the front: its faces are judged from -Y, the others from +Z. Seen from +Z
  // its upper wall would be an undercut and its corners would lie across the tool — from its own
  // setup everything is reachable.
  const Built b = build("", "  op pocket \"window\" {\n    setup front\n    profile rect(center: (50, 6), size: (20, 6))\n"
                            "    depth 4\n    corner_radius 1\n  }\n");
  CAD_REQUIRE(b.ok);
  CAD_REQUIRE(b.build.state.names.size() == 28u);
  const ck::ChecksRun r = ck::run_checks(b.tree, b.build.state, nullptr);
  CAD_REQUIRE(r.rules_ok);
  const std::vector<ck::CheckResult> reach = reach_of(r);
  CAD_REQUIRE(reach.size() == 23u);
  std::size_t window = 0;
  for (const ck::CheckResult& c : reach) {
    CAD_CHECK(c.ok && c.note == "access");
    if (c.entities[0].rfind("window.", 0) != 0) continue;
    ++window;
    if (c.entities[0] == "window.floor") CAD_CHECK(std::fabs(c.measured - 1.0) < 1e-12);
    if (c.entities[0] == "window.wall[+Z]") CAD_CHECK(std::fabs(c.measured) < 1e-12);
    if (c.entities[0].rfind("window.corner[", 0) == 0)
      CAD_CHECK(std::fabs(c.measured - 1.0) < 1e-12 && std::fabs(c.required - 1.0) < 1e-12);
  }
  CAD_CHECK(window == 9u);
  // The reach results are together, after every corner result and before every thickness result.
  std::size_t first = r.results.size(), last = 0;
  for (std::size_t i = 0; i < r.results.size(); ++i) {
    if (r.results[i].rule != "reach") continue;
    if (first == r.results.size()) first = i;
    last = i;
  }
  CAD_REQUIRE(first < r.results.size());
  CAD_CHECK(last - first + 1 == 23u);
  for (std::size_t i = 0; i < first; ++i) CAD_CHECK(r.results[i].rule.rfind("corner_", 0) == 0);
  for (std::size_t i = last + 1; i < r.results.size(); ++i) CAD_CHECK(r.results[i].rule.rfind("corner_", 0) != 0);
  CAD_CHECK(r.results[last + 1].rule.ends_with("_thickness"));
}

CAD_TEST(a_rule_error_runs_nothing) {
  const Built b = build("    rule min_walls = 2mm\n");
  CAD_REQUIRE(b.ok);
  const ck::ChecksRun r = ck::run_checks(b.tree, b.build.state, nullptr);
  CAD_CHECK(!r.rules_ok && !r.ok && r.results.empty());
}
