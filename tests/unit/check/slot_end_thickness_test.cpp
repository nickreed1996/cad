// slot_end_thickness_test.cpp — acceptance tests for T-215: a slot pocket's round ends
// (`<op>.end[<side>]`, T-213) are walls for the thickness check (cad/check/thickness.hpp;
// docs/algorithms/checks.md check 4).
//
// - face_role: a role that starts with "end[" is a wall; other text that only starts with "end" is
//   not; every other answer is as it was;
// - thickness_results: a slot pocket gives a wall_thickness result for each wall and each end, in
//   face index order, measured to the nearest face behind it;
// - a slot whose end is close to the side of the stock fails min_wall at that end only.
#include "cad/check/thickness.hpp"
#include "cad_test.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <string>
#include <string_view>
#include <vector>

#include "cad/check/result.hpp"
#include "cad/check/rules.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/math/vec3.hpp"
#include "cad/model/build.hpp"
#include "cad/model/run_pocket.hpp"
#include "cad/ops/recess_op.hpp"
#include "cad/ops/roles.hpp"

namespace ck = cad::check;
namespace l = cad::lang;
namespace m = cad::model;
namespace o = cad::ops;
using Names = std::vector<std::string>;

namespace {

// A plate 100 x 60 x 20, 1 milled off the top, with a slot pocket "key" 40 long (along X) and 12
// wide, 8 deep, centred at (`u`, 30). The slot is cut with the ops directly (slot_pocket, slot_roles),
// as the pocket op does it, so this test does not depend on the statement that reads a slot.
m::PartState build(double u) {
  const std::string src = "part \"b\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n"
                          "  setup top { access +Z }\n"
                          "  op face_mill \"top_face\" {\n    setup top\n    depth 1\n  }\n}\n";
  l::SyntaxTree tree;
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(src), tree, d)) return {};
  m::BuildResult r = m::build_part(tree, tree.root, 1e-6);
  if (r.error != m::BuildError::none) return {};
  o::RecessOpResult rs = o::slot_pocket(r.state.body, cad::math::Vec3{0.0, 0.0, 1.0}, std::array<double, 2>{u, 30.0},
                                        std::array<double, 2>{40.0, 12.0}, 8.0, 1e-6);
  if (rs.error != o::RecessOpError::none) return {};
  m::PartState s;
  s.names = m::recess_names(r.state.names, "key", o::slot_roles(rs.body, rs.topo));
  s.body = std::move(rs.body);
  return s;
}

bool near(double a, double b) { return std::fabs(a - b) < 1e-9; }

const ck::CheckResult* find(const std::vector<ck::CheckResult>& r, std::string_view name) {
  for (const ck::CheckResult& c : r) {
    if (c.entities.size() == 1u && c.entities[0] == name) return &c;
  }
  return nullptr;
}

}  // namespace

CAD_TEST(roles) {
  using R = ck::FaceRole;
  CAD_CHECK(ck::face_role("key.end[+X]") == R::wall && ck::face_role("key.end[-Y]") == R::wall);
  CAD_CHECK(ck::face_role("ring[2].end[+Z]") == R::wall && ck::face_role(".end[") == R::wall);
  CAD_CHECK(ck::face_role("a.end") == R::other && ck::face_role("a.ends[1]") == R::other);
  CAD_CHECK(ck::face_role("a.en") == R::other && ck::face_role("a.end_[+X]") == R::other);
  CAD_CHECK(ck::face_role("end[+X]") == R::other && ck::face_role("a.b.end[+X]") == R::other);
  CAD_CHECK(ck::face_role("a.xend[+X]") == R::other && ck::face_role("a.End[+X]") == R::other);
  // As before.
  CAD_CHECK(ck::face_role("seat.wall") == R::wall && ck::face_role("a.walls") == R::other);
  CAD_CHECK(ck::face_role("cable_slot.wall[-Y]") == R::wall && ck::face_role("cable_slot.corner[+X+Y]") == R::wall);
  CAD_CHECK(ck::face_role("mount[3].bore") == R::wall && ck::face_role("mount[3].floor") == R::floor);
  CAD_CHECK(ck::face_role("stock.top") == R::other && ck::face_role("a.tip") == R::other);
  CAD_CHECK(ck::face_role("nodot") == R::other && ck::face_role("") == R::other);
}

CAD_TEST(slot_pocket) {
  const m::PartState s = build(50.0);
  CAD_REQUIRE(s.names.size() == 11u);
  CAD_REQUIRE(s.names[6] == "key.floor");
  const std::vector<ck::CheckResult> r = ck::thickness_results(s.body, s.names, ck::RuleSet{});
  // top_face.floor, key.floor, two walls, two ends — one result each, in face index order.
  CAD_REQUIRE(r.size() == 6u);
  CAD_CHECK(r[0].entities == Names{"top_face.floor"} && r[1].entities == Names{"key.floor"});
  for (std::size_t k = 2; k < 6; ++k) {
    CAD_CHECK(r[k].entities == Names{s.names[k + 5]});
    CAD_CHECK(r[k].rule == "wall_thickness" && r[k].ok && near(r[k].required, 1.0) && r[k].note == "min_wall");
  }
  const ck::CheckResult* wy0 = find(r, "key.wall[-Y]");
  const ck::CheckResult* wy1 = find(r, "key.wall[+Y]");
  const ck::CheckResult* ex0 = find(r, "key.end[-X]");
  const ck::CheckResult* ex1 = find(r, "key.end[+X]");
  CAD_REQUIRE(wy0 != nullptr && wy1 != nullptr && ex0 != nullptr && ex1 != nullptr);
  // The plane walls are 24 from the sides of the stock. An end's thickness is the smallest over its
  // whole half circle, and next to a plane wall its normal points almost along Y, at the same side of
  // the stock the wall faces: a little more than 24 (the chords sit inside the half circle), not the
  // 30 from the tip of the end to the +X or -X side.
  CAD_CHECK(near(wy0->measured, 24.0) && near(wy1->measured, 24.0));
  CAD_CHECK(ex0->measured > 24.0 && ex0->measured < 24.1);
  CAD_CHECK(ex1->measured > 24.0 && ex1->measured < 24.1);
}

CAD_TEST(thin_end) {
  // Centre at x = 79.5: the +X end reaches x = 99.5, 0.5 from the stock's +X side.
  const m::PartState s = build(79.5);
  CAD_REQUIRE(s.names.size() == 11u);
  const std::vector<ck::CheckResult> r = ck::thickness_results(s.body, s.names, ck::RuleSet{});
  CAD_REQUIRE(r.size() == 6u);
  const ck::CheckResult* ex0 = find(r, "key.end[-X]");
  const ck::CheckResult* ex1 = find(r, "key.end[+X]");
  CAD_REQUIRE(ex0 != nullptr && ex1 != nullptr);
  CAD_CHECK(ex1->rule == "wall_thickness" && !ex1->ok && ex1->note == "min_wall");
  CAD_CHECK(ex1->measured > 0.5 && ex1->measured < 0.6);
  CAD_CHECK(ex0->ok && ex0->measured > 24.0 && ex0->measured < 24.1);
  std::size_t failed = 0;
  for (const ck::CheckResult& c : r) {
    if (!c.ok) ++failed;
  }
  CAD_CHECK(failed == 1u);
  ck::RuleSet rules;
  rules.min_wall = 0.5;
  for (const ck::CheckResult& c : ck::thickness_results(s.body, s.names, rules)) CAD_CHECK(c.ok);
}
