// round_wall_test.cpp — acceptance tests for T-208: round_walls and the round walls in
// corner_results (cad/check/corner_rules.hpp; docs/algorithms/checks.md check 1).
//
// A round pocket (`profile circle`, T-207) is milled, so its wall — one reversed cylinder face that
// runs all the way round, named <op>.wall — must fit a tool like any inside corner. A hole's bore is
// the same geometry and is drilled: only the name tells them apart.
//
// - round_walls: the pocket's wall with its radius and depth; not the bore, not a rounded pocket's
//   corners; either sense of the access axis, nothing across it;
// - which faces count: the name's role is exactly "wall" (the text after the first '.'), the face has
//   a closed edge, is reversed, is alive, and has a name at all;
// - corner_results: the round walls' results come after every result of internal_corners, in face
//   index order, by the same rules (min_tool_diameter, the tool table, tool_reach, the depth ratio);
// - run_checks: the wall is reported once, for its own setup's axis.
#include "cad/check/corner_rules.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "cad/check/corners.hpp"
#include "cad/check/result.hpp"
#include "cad/check/rules.hpp"
#include "cad/check/run_checks.hpp"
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

struct Built {
  l::SyntaxTree tree;
  m::PartState state;
  bool ok = false;
};

// A plate with two round pockets from the top ("seat": diameter 12, 8 deep; "pin": the diameter
// and depth given), a rounded rect pocket "slot" (corner
// radius 3, 5 deep), one drilled-and-tapped hole "h", and a round pocket "side" from the front
// (diameter 10, 4 deep). The round pockets come first in the file, so their faces have lower indices
// than the slot's corners.
Built build(std::string_view pin_diameter, std::string_view pin_depth) {
  const std::string src =
      std::string("part \"b\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n"
                  "  setup top { access +Z }\n  setup front { access -Y }\n"
                  "  op face_mill \"top_face\" {\n    setup top\n    depth 1\n  }\n"
                  "  op pocket \"seat\" {\n    setup top\n"
                  "    profile circle(center: (20, 40), diameter: 12)\n    depth 8\n  }\n"
                  "  op pocket \"pin\" {\n    setup top\n    profile circle(center: (80, 40), diameter: ") +
      std::string(pin_diameter) + ")\n    depth " + std::string(pin_depth) +
      "\n  }\n"
      "  op pocket \"slot\" {\n    setup top\n"
      "    profile rect(center: (50, 15), size: (40, 12))\n    depth 5\n    corner_radius 3\n  }\n"
      "  op hole \"h\" {\n    setup top\n    type tapped \"M5x0.8\"\n    depth 10\n"
      "    pattern grid(origin: (50, 45), pitch: (10, 10), count: (1, 1))\n  }\n"
      "  op pocket \"side\" {\n    setup front\n"
      "    profile circle(center: (50, 8), diameter: 10)\n    depth 4\n  }\n}\n";
  Built out;
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(src), out.tree, d)) return out;
  m::BuildResult r = m::build_part(out.tree, out.tree.root, 1e-6);
  if (r.error != m::BuildError::none) return out;
  out.state = std::move(r.state);
  out.ok = true;
  return out;
}

bool near(double a, double b) { return std::fabs(a - b) < 1e-9; }

std::uint32_t face_of(const Names& names, std::string_view name) {
  for (std::size_t f = 0; f < names.size(); ++f)
    if (names[f] == name) return static_cast<std::uint32_t>(f);
  return 0xffffffffu;
}

std::size_t count_entity(const std::vector<ck::CheckResult>& r, std::string_view rule, std::string_view name) {
  std::size_t n = 0;
  for (const ck::CheckResult& c : r)
    if (c.rule == rule && c.entities == Names{std::string(name)}) ++n;
  return n;
}

}  // namespace

CAD_TEST(finds_the_walls) {
  const Built b = build("4", "6");
  CAD_REQUIRE(b.ok);
  const Names& names = b.state.names;
  const std::uint32_t seat = face_of(names, "seat.wall");
  const std::uint32_t pin = face_of(names, "pin.wall");
  const std::uint32_t side = face_of(names, "side.wall");
  CAD_REQUIRE(seat < pin && pin < side && side < names.size());
  CAD_REQUIRE(face_of(names, "h.bore") < names.size() && face_of(names, "slot.corner[+X+Y]") < names.size());

  const std::vector<ck::Corner> top = ck::round_walls(b.state.body, names, kZ);
  CAD_REQUIRE(top.size() == 2u);
  CAD_CHECK(!top[0].edge && top[0].index == seat && near(top[0].radius, 6.0) && near(top[0].depth, 8.0));
  CAD_CHECK(!top[1].edge && top[1].index == pin && near(top[1].radius, 2.0) && near(top[1].depth, 6.0));
  // Either sense of the axis; a unit vector is taken as given.
  const std::vector<ck::Corner> down = ck::round_walls(b.state.body, names, Vec3{0.0, 0.0, -1.0});
  CAD_REQUIRE(down.size() == 2u);
  CAD_CHECK(down[0].index == seat && down[1].index == pin && near(down[1].depth, 6.0));
  // From the front: the side pocket only. Along X: nothing.
  const std::vector<ck::Corner> front = ck::round_walls(b.state.body, names, Vec3{0.0, -1.0, 0.0});
  CAD_REQUIRE(front.size() == 1u);
  CAD_CHECK(front[0].index == side && near(front[0].radius, 5.0) && near(front[0].depth, 4.0) && !front[0].edge);
  CAD_CHECK(ck::round_walls(b.state.body, names, Vec3{1.0, 0.0, 0.0}).empty());
  // internal_corners is as it was: the slot's four corners, no full-turn cylinder.
  CAD_CHECK(ck::internal_corners(b.state.body, kZ).size() == 4u);
}

CAD_TEST(which_faces_count) {
  const Built b = build("4", "6");
  CAD_REQUIRE(b.ok);
  const std::uint32_t seat = face_of(b.state.names, "seat.wall");
  const std::uint32_t pin = face_of(b.state.names, "pin.wall");
  const std::uint32_t bore = face_of(b.state.names, "h.bore");
  const std::uint32_t corner = face_of(b.state.names, "slot.corner[+X+Y]");
  CAD_REQUIRE(seat < b.state.names.size() && bore < b.state.names.size() && corner < b.state.names.size());
  // The name decides between a wall and a bore, and the role must be exactly "wall".
  for (const char* other : {"seat.bore", "seat.wall[+X]", "seat.walls", "seat.wal", "wall", "seat", "seat.x.wall",
                            "seat.wall.x", "seat.floor", ""}) {
    Names names = b.state.names;
    names[seat] = other;
    const std::vector<ck::Corner> r = ck::round_walls(b.state.body, names, kZ);
    CAD_CHECK(r.size() == 1u && r[0].index == pin);
  }
  {
    // The op part may hold anything but a '.': a pattern index, a split brace.
    Names names = b.state.names;
    names[seat] = "ring[3].wall";
    names[bore] = "h.wall";
    const std::vector<ck::Corner> r = ck::round_walls(b.state.body, names, kZ);
    CAD_REQUIRE(r.size() == 3u);
    CAD_CHECK(r[0].index == seat && r[1].index == pin && r[2].index == bore && near(r[2].radius, 2.1) &&
              near(r[2].depth, 10.0));
  }
  {
    // A cylinder with no closed edge is internal_corners' business, whatever its name.
    Names names = b.state.names;
    names[corner] = "slot.wall";
    CAD_CHECK(ck::round_walls(b.state.body, names, kZ).size() == 2u);
    CAD_CHECK(ck::corner_results(b.state.body, names, kZ, ck::RuleSet{}).size() == 12u);
  }
  {
    // Not reversed (a boss, material inside the cylinder) or not alive: not a wall.
    cad::topo::Body body = b.state.body;
    body.faces[seat].reversed = false;
    const std::vector<ck::Corner> r = ck::round_walls(body, b.state.names, kZ);
    CAD_CHECK(r.size() == 1u && r[0].index == pin);
    body = b.state.body;
    body.faces[pin].alive = false;
    const std::vector<ck::Corner> q = ck::round_walls(body, b.state.names, kZ);
    CAD_CHECK(q.size() == 1u && q[0].index == seat);
  }
  {
    // A face with no name is skipped: names may be shorter than the face array.
    CAD_CHECK(ck::round_walls(b.state.body, Names{}, kZ).empty());
    Names names(b.state.names.begin(), b.state.names.begin() + pin);
    const std::vector<ck::Corner> r = ck::round_walls(b.state.body, names, kZ);
    CAD_CHECK(r.size() == 1u && r[0].index == seat);
  }
}

CAD_TEST(results_after_the_corners) {
  const Built b = build("4", "6");
  CAD_REQUIRE(b.ok);
  const std::vector<ck::CheckResult> r = ck::corner_results(b.state.body, b.state.names, kZ, ck::RuleSet{});
  // 4 slot corners, 2 results each, then seat.wall and pin.wall, 2 each — although the walls' faces
  // come before the corners' in the body.
  CAD_REQUIRE(r.size() == 12u);
  for (std::size_t k = 0; k < 8; ++k) {
    CAD_REQUIRE(r[k].entities.size() == 1u);
    CAD_CHECK(r[k].entities[0].starts_with("slot.corner[") && r[k].ok);
  }
  CAD_CHECK(r[8].rule == "corner_radius" && r[8].entities == Names{"seat.wall"} && near(r[8].measured, 6.0) &&
            near(r[8].required, 1.5) && r[8].ok && r[8].note == "min_tool_diameter");
  CAD_CHECK(r[9].rule == "corner_depth_ratio" && r[9].entities == Names{"seat.wall"} &&
            near(r[9].measured, 8.0 / 6.0) && near(r[9].required, 8.0) && r[9].ok &&
            r[9].note == "max_depth_to_radius");
  CAD_CHECK(r[10].rule == "corner_radius" && r[10].entities == Names{"pin.wall"} && near(r[10].measured, 2.0) &&
            near(r[10].required, 1.5) && r[10].ok);
  CAD_CHECK(r[11].rule == "corner_depth_ratio" && r[11].entities == Names{"pin.wall"} && near(r[11].measured, 3.0) &&
            r[11].ok);
  // From the front: the slot's two floor edges along Y (square, one result each), then the side
  // pocket's wall.
  const std::vector<ck::CheckResult> f =
      ck::corner_results(b.state.body, b.state.names, Vec3{0.0, -1.0, 0.0}, ck::RuleSet{});
  CAD_REQUIRE(f.size() == 4u);
  CAD_CHECK(f[0].entities.size() == 2u && f[1].entities.size() == 2u && near(f[0].measured, 0.0));
  CAD_CHECK(f[2].rule == "corner_radius" && f[2].entities == Names{"side.wall"} && near(f[2].measured, 5.0) && f[2].ok);
  CAD_CHECK(f[3].rule == "corner_depth_ratio" && f[3].entities == Names{"side.wall"} && near(f[3].measured, 0.8));
}

CAD_TEST(narrow_and_deep) {
  // A pocket 2 wide and 18 deep: narrower than the smallest tool assumed, and far too deep for it.
  const Built b = build("2", "18");
  CAD_REQUIRE(b.ok);
  {
    const std::vector<ck::CheckResult> r = ck::corner_results(b.state.body, b.state.names, kZ, ck::RuleSet{});
    CAD_REQUIRE(r.size() == 12u);
    CAD_CHECK(r[8].ok && r[9].ok);
    CAD_CHECK(r[10].rule == "corner_radius" && r[10].entities == Names{"pin.wall"} && near(r[10].measured, 1.0) &&
              near(r[10].required, 1.5) && !r[10].ok);
    CAD_CHECK(r[11].rule == "corner_depth_ratio" && near(r[11].measured, 18.0) && near(r[11].required, 8.0) &&
              !r[11].ok);
  }
  ck::RuleSet rules;
  rules.tools = {ck::Tool{"1/4in endmill", 6.35, 25.0}, ck::Tool{"3mm endmill", 3.0, 12.0}};
  {
    // seat (8 deep) takes the 3mm tool; pin (18 deep) is beyond its reach and gets the 1/4in one.
    const std::vector<ck::CheckResult> r = ck::corner_results(b.state.body, b.state.names, kZ, rules);
    CAD_REQUIRE(r.size() == 12u);
    CAD_CHECK(r[8].ok && near(r[8].required, 1.5) && r[8].note == "tool \"3mm endmill\"");
    CAD_CHECK(!r[10].ok && near(r[10].required, 3.175) && r[10].note == "tool \"1/4in endmill\"" &&
              r[10].entities == Names{"pin.wall"});
  }
  rules.tools = {ck::Tool{"3mm endmill", 3.0, 12.0}};
  {
    // No tool reaches 18: one tool_reach result for pin.wall and nothing else for it.
    const std::vector<ck::CheckResult> r = ck::corner_results(b.state.body, b.state.names, kZ, rules);
    CAD_REQUIRE(r.size() == 11u);
    CAD_CHECK(r[9].rule == "corner_depth_ratio" && r[9].entities == Names{"seat.wall"});
    CAD_CHECK(r[10].rule == "tool_reach" && r[10].entities == Names{"pin.wall"} && near(r[10].measured, 18.0) &&
              near(r[10].required, 12.0) && !r[10].ok && r[10].note == "no tool reaches");
  }
}

CAD_TEST(through_run_checks) {
  const Built b = build("2", "18");
  CAD_REQUIRE(b.ok);
  const ck::ChecksRun run = ck::run_checks(b.tree, b.state, nullptr);
  CAD_REQUIRE(run.rules_ok);
  CAD_CHECK(!run.ok);
  // Each wall once, under its own setup's axis; the bore never.
  for (const char* w : {"seat.wall", "pin.wall", "side.wall"}) {
    CAD_CHECK(count_entity(run.results, "corner_radius", w) == 1u);
    CAD_CHECK(count_entity(run.results, "corner_depth_ratio", w) == 1u);
  }
  CAD_CHECK(count_entity(run.results, "corner_radius", "h.bore") == 0u);
  for (const ck::CheckResult& c : run.results) {
    if (c.rule == "corner_radius" && c.entities == Names{"pin.wall"}) CAD_CHECK(!c.ok && near(c.measured, 1.0));
    if (c.rule == "corner_radius" && c.entities == Names{"side.wall"}) CAD_CHECK(c.ok && near(c.measured, 5.0));
  }
}
