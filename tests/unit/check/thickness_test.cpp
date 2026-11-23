// thickness_test.cpp — acceptance tests for T-157: face_role and thickness_results in
// cad/check/thickness.hpp (docs/algorithms/checks.md, checks 3 and 4).
//
// - face_role on names of every shape (stock faces, floors with split braces, walls, corners, bores,
//   other roles);
// - SPEC §0's bracket: one result per floor and wall face in face order; exact thicknesses for the
//   planar faces (19 under top_face.floor, 11 under cable_slot.floor, 24 and 30 behind the walls, 9
//   under the hole floors); the curved faces within the range their chords allow, and equal by
//   symmetry; all pass the defaults;
// - thresholds: min_wall 25 fails the thin walls only; a hole 18.5 deep leaves 0.5 under its floor;
// - a face that cannot be meshed: one "mesh" result naming it.
#include "cad/check/thickness.hpp"
#include "cad_test.hpp"

#include <cmath>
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

m::PartState build(std::string_view hole_depth) {
  const std::string src = std::string(
                              "part \"b\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n"
                              "  setup top { access +Z }\n"
                              "  op face_mill \"top_face\" {\n    setup top\n    depth 1\n  }\n"
                              "  op pocket \"cable_slot\" {\n    setup top\n"
                              "    profile rect(center: (50, 30), size: (40, 12))\n    depth 8\n    corner_radius 3\n"
                              "  }\n  op hole \"mount[1..4]\" {\n    setup top\n    type tapped \"M5x0.8\"\n    depth ") +
                          std::string(hole_depth) +
                          "\n    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))\n  }\n}\n";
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
  CAD_CHECK(ck::face_role("stock.top") == R::other && ck::face_role("stock.side[-Y]") == R::other);
  CAD_CHECK(ck::face_role("top_face.floor") == R::floor && ck::face_role("cable_slot.floor") == R::floor);
  CAD_CHECK(ck::face_role("top_face.floor{slot.wall[+X]}#1") == R::floor);
  CAD_CHECK(ck::face_role("cable_slot.wall[-Y]") == R::wall && ck::face_role("cable_slot.corner[+X+Y]") == R::wall);
  CAD_CHECK(ck::face_role("mount[3].bore") == R::wall && ck::face_role("mount[3].floor") == R::floor);
  CAD_CHECK(ck::face_role("a.walls") == R::other && ck::face_role("a.tip") == R::other);
  CAD_CHECK(ck::face_role("nodot") == R::other && ck::face_role("") == R::other);
  CAD_CHECK(ck::face_role("stocky.floor") == R::floor && ck::face_role("x.stock.floor") == R::other);
}

CAD_TEST(bracket) {
  const m::PartState s = build("10");
  CAD_REQUIRE(s.names.size() == 23u);
  const std::vector<ck::CheckResult> r = ck::thickness_results(s.body, s.names, ck::RuleSet{});
  const Names faces = {"top_face.floor",          "cable_slot.floor",       "cable_slot.wall[-Y]",
                       "cable_slot.corner[+X-Y]", "cable_slot.wall[+X]",    "cable_slot.corner[+X+Y]",
                       "cable_slot.wall[+Y]",     "cable_slot.corner[-X+Y]", "cable_slot.wall[-X]",
                       "cable_slot.corner[-X-Y]", "mount[1].bore",          "mount[1].floor",
                       "mount[2].bore",           "mount[2].floor",         "mount[3].bore",
                       "mount[3].floor",          "mount[4].bore",          "mount[4].floor"};
  CAD_REQUIRE(r.size() == faces.size());
  for (std::size_t k = 0; k < r.size(); ++k) {
    CAD_CHECK(r[k].entities == Names{faces[k]} && r[k].ok);
    const bool floor = ck::face_role(faces[k]) == ck::FaceRole::floor;
    CAD_CHECK(r[k].rule == (floor ? "floor_thickness" : "wall_thickness"));
    CAD_CHECK(r[k].note == (floor ? "min_floor" : "min_wall") && near(r[k].required, 1.0));
  }
  CAD_CHECK(near(r[0].measured, 19.0) && near(r[1].measured, 11.0));
  CAD_CHECK(near(r[2].measured, 24.0) && near(r[4].measured, 30.0) && near(r[6].measured, 24.0) && near(r[8].measured, 30.0));
  for (std::size_t k : {11u, 13u, 15u, 17u}) CAD_CHECK(near(r[k].measured, 9.0));
  // A bore: 10 from the sides, less a radius of 2.1 (the chords sit a little inside the circle).
  for (std::size_t k : {10u, 12u, 14u, 16u}) {
    CAD_CHECK(r[k].measured > 7.9 && r[k].measured < 7.95);
    CAD_CHECK(near(r[k].measured, r[10].measured));
  }
  for (std::size_t k : {3u, 5u, 7u, 9u}) {
    CAD_CHECK(r[k].measured > 23.0 && r[k].measured < 24.0);
    CAD_CHECK(near(r[k].measured, r[3].measured));
  }
}

CAD_TEST(thresholds) {
  const m::PartState s = build("10");
  CAD_REQUIRE(s.names.size() == 23u);
  ck::RuleSet rules;
  rules.min_wall = 25.0;
  rules.min_floor = 9.0;
  const std::vector<ck::CheckResult> r = ck::thickness_results(s.body, s.names, rules);
  CAD_REQUIRE(r.size() == 18u);
  // Walls of 24 and the corners and bores fail; walls of 30 pass. Floors of exactly 9 pass.
  CAD_CHECK(!r[2].ok && !r[3].ok && r[4].ok && !r[6].ok && r[8].ok && !r[10].ok);
  CAD_CHECK(r[0].ok && r[1].ok && r[11].ok && near(r[11].required, 9.0) && near(r[2].required, 25.0));

  const m::PartState deep = build("18.5");
  CAD_REQUIRE(deep.names.size() == 23u);
  const std::vector<ck::CheckResult> d = ck::thickness_results(deep.body, deep.names, ck::RuleSet{});
  CAD_REQUIRE(d.size() == 18u);
  CAD_CHECK(d[11].entities == Names{"mount[1].floor"} && near(d[11].measured, 0.5) && !d[11].ok);
  CAD_CHECK(d[1].ok && d[10].ok);
}

CAD_TEST(cannot_mesh) {
  m::PartState s = build("10");
  CAD_REQUIRE(s.names.size() == 23u);
  s.body.faces[3].surface.kind = cad::topo::SurfaceKind::none;
  const std::vector<ck::CheckResult> r = ck::thickness_results(s.body, s.names, ck::RuleSet{});
  CAD_REQUIRE(r.size() == 1u);
  CAD_CHECK(r[0].rule == "mesh" && r[0].entities == Names{s.names[3]} && !r[0].ok && r[0].note == "cannot mesh");
  CAD_CHECK(ck::kThicknessStart > 0.0 && ck::kThicknessStart < 1e-6);
}
