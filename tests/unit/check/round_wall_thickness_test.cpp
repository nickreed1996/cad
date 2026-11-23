// round_wall_thickness_test.cpp — acceptance tests for T-209: a round pocket's wall (`<op>.wall`,
// T-207) is a wall for the thickness check (cad/check/thickness.hpp; docs/algorithms/checks.md
// check 4).
//
// - face_role: the role "wall" exactly is a wall; other text that only starts with "wall" is not;
//   every other answer is as it was;
// - thickness_results: a round pocket gives a wall_thickness result for its wall, in face index order
//   (the wall before the floor), measured to the nearest face behind it;
// - a round pocket close to the side of the stock fails min_wall.
#include "cad/check/thickness.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <string>
#include <string_view>
#include <vector>

#include "cad/check/result.hpp"
#include "cad/check/rules.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/build.hpp"

namespace ck = cad::check;
namespace l = cad::lang;
namespace m = cad::model;
using Names = std::vector<std::string>;

namespace {

// A plate 100 x 60 x 20, 1 milled off the top, with a round pocket "seat" of diameter 12, 8 deep,
// centred at (50, `v`).
m::PartState build(std::string_view v) {
  const std::string src = std::string("part \"b\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n"
                                      "  setup top { access +Z }\n"
                                      "  op face_mill \"top_face\" {\n    setup top\n    depth 1\n  }\n"
                                      "  op pocket \"seat\" {\n    setup top\n    profile circle(center: (50, ") +
                          std::string(v) + "), diameter: 12)\n    depth 8\n  }\n}\n";
  l::SyntaxTree tree;
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(src), tree, d)) return {};
  m::BuildResult r = m::build_part(tree, tree.root, 1e-6);
  return r.error == m::BuildError::none ? std::move(r.state) : m::PartState{};
}

bool near(double a, double b) { return std::fabs(a - b) < 1e-9; }

}  // namespace

CAD_TEST(roles) {
  using R = ck::FaceRole;
  CAD_CHECK(ck::face_role("seat.wall") == R::wall && ck::face_role("ring[2].wall") == R::wall);
  CAD_CHECK(ck::face_role("a.walls") == R::other && ck::face_role("a.wallx[1]") == R::other);
  CAD_CHECK(ck::face_role("a.wall.b") == R::other && ck::face_role("a.wall ") == R::other);
  CAD_CHECK(ck::face_role("a.wal") == R::other && ck::face_role("wall") == R::other);
  CAD_CHECK(ck::face_role("a.b.wall") == R::other && ck::face_role(".wall") == R::wall);
  // As before.
  CAD_CHECK(ck::face_role("cable_slot.wall[-Y]") == R::wall && ck::face_role("cable_slot.corner[+X+Y]") == R::wall);
  CAD_CHECK(ck::face_role("mount[3].bore") == R::wall && ck::face_role("mount[3].floor") == R::floor);
  CAD_CHECK(ck::face_role("stock.top") == R::other && ck::face_role("a.tip") == R::other);
  CAD_CHECK(ck::face_role("nodot") == R::other && ck::face_role("") == R::other);
}

CAD_TEST(round_pocket) {
  const m::PartState s = build("30");
  CAD_REQUIRE(s.names.size() == 8u);
  CAD_REQUIRE(s.names[6] == "seat.wall" && s.names[7] == "seat.floor");
  const std::vector<ck::CheckResult> r = ck::thickness_results(s.body, s.names, ck::RuleSet{});
  CAD_REQUIRE(r.size() == 3u);
  CAD_CHECK(r[0].rule == "floor_thickness" && r[0].entities == Names{"top_face.floor"} && near(r[0].measured, 19.0));
  // The wall: 30 from the centre to the nearest side less the radius 6; the chords sit a little
  // inside the circle, so a little more than 24.
  CAD_CHECK(r[1].rule == "wall_thickness" && r[1].entities == Names{"seat.wall"} && r[1].ok &&
            near(r[1].required, 1.0) && r[1].note == "min_wall");
  CAD_CHECK(r[1].measured > 24.0 && r[1].measured < 24.1);
  CAD_CHECK(r[2].rule == "floor_thickness" && r[2].entities == Names{"seat.floor"} && near(r[2].measured, 11.0) &&
            r[2].ok);
}

CAD_TEST(thin_wall) {
  // Centre 6.5 from the side: 0.5 of material between the pocket and the stock's -Y side.
  const m::PartState s = build("6.5");
  CAD_REQUIRE(s.names.size() == 8u);
  const std::vector<ck::CheckResult> r = ck::thickness_results(s.body, s.names, ck::RuleSet{});
  CAD_REQUIRE(r.size() == 3u);
  CAD_CHECK(r[1].rule == "wall_thickness" && r[1].entities == Names{"seat.wall"} && !r[1].ok &&
            r[1].note == "min_wall");
  CAD_CHECK(r[1].measured > 0.5 && r[1].measured < 0.6);
  CAD_CHECK(r[0].ok && r[2].ok);
  ck::RuleSet rules;
  rules.min_wall = 0.5;
  CAD_CHECK(ck::thickness_results(s.body, s.names, rules)[1].ok);
}
