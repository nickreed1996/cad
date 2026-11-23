// reach_test.cpp — acceptance tests for T-232: reach_results in cad/check/reach.hpp — check 2 of
// docs/algorithms/checks.md (SPEC §5.4: every face of a subtractive op is reachable from its
// setup's access direction, no undercuts).
//
// - the bracket's faces with the access direction of the setup that cut them: one passing result
//   per checked face, in face index order; faces with a zero access direction are not checked;
// - a plane facing away from the access direction is an undercut; one at right angles passes;
// - a cylinder passes only with its axis along the access direction, either way round;
// - a pocket cut from the side, checked from the side and from the top;
// - a face with its reversed flag set;
// - short lists and the tolerance.
#include "cad/check/reach.hpp"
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
#include "cad/model/run_ops.hpp"
#include "cad/topo/body.hpp"

namespace ck = cad::check;
namespace l = cad::lang;
namespace m = cad::model;
using cad::math::Vec3;
using Names = std::vector<std::string>;
using Access = std::vector<Vec3>;

namespace {

const Vec3 kNone{0.0, 0.0, 0.0};
const Vec3 kUp{0.0, 0.0, 1.0};
const Vec3 kDown{0.0, 0.0, -1.0};
const Vec3 kFront{0.0, -1.0, 0.0};

bool near(double a, double b) { return std::fabs(a - b) < 1e-12; }

// SPEC §0's bracket, with a pocket cut from the front (-Y) added when `side`.
m::PartState build(bool side) {
  std::string src = "part \"bracket\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n"
                    "  setup top { access +Z }\n  setup front { access -Y }\n"
                    "  op face_mill \"top_face\" {\n    setup top\n    depth 1\n  }\n"
                    "  op pocket \"cable_slot\" {\n    setup top\n    profile rect(center: (50, 30), size: (40, 12))\n"
                    "    depth 8\n    corner_radius 3\n  }\n"
                    "  op hole \"mount[1..2]\" {\n    setup top\n    type drilled\n    diameter 5\n    depth 10\n"
                    "    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 1))\n  }\n";
  if (side)
    src += "  op pocket \"window\" {\n    setup front\n    profile rect(center: (50, 6), size: (20, 6))\n    depth 4\n    corner_radius 1\n  }\n";
  src += "}\n";
  l::SyntaxTree tree;
  std::vector<l::Diagnostic> d;
  m::PartState empty;
  if (!l::parse_file(l::tokenize(src), tree, d)) return empty;
  m::BuildResult b = m::build_part(tree, tree.root, 1e-6);
  if (b.error != m::BuildError::none) return empty;
  return b.state;
}

// One access direction per face: `stock` for a face whose name starts with "stock.", `window` for
// one whose name starts with "window.", `rest` for every other.
Access access_of(const Names& names, Vec3 stock, Vec3 rest, Vec3 window) {
  Access a;
  for (const std::string& n : names)
    a.push_back(n.rfind("stock.", 0) == 0 ? stock : n.rfind("window.", 0) == 0 ? window : rest);
  return a;
}

const ck::CheckResult* find(const std::vector<ck::CheckResult>& r, std::string_view name) {
  for (const ck::CheckResult& c : r)
    if (c.entities.size() == 1u && c.entities[0] == name) return &c;
  return nullptr;
}

std::size_t failures(const std::vector<ck::CheckResult>& r) {
  std::size_t n = 0;
  for (const ck::CheckResult& c : r)
    if (!c.ok) ++n;
  return n;
}

}  // namespace

CAD_TEST(the_bracket_is_reachable) {
  const m::PartState s = build(false);
  CAD_REQUIRE(s.names.size() == 19u);
  const std::vector<ck::CheckResult> r = ck::reach_results(s.body, s.names, access_of(s.names, kNone, kUp, kUp));
  // Five stock faces are not checked; the other 14 give one result each, in face index order.
  CAD_REQUIRE(r.size() == 14u);
  std::size_t k = 0;
  for (std::size_t f = 0; f < s.names.size(); ++f) {
    if (s.names[f].rfind("stock.", 0) == 0) continue;
    CAD_REQUIRE(k < r.size());
    CAD_CHECK(r[k].entities == Names{s.names[f]} && r[k].rule == "reach" && r[k].ok && r[k].note == "access");
    ++k;
  }
  CAD_CHECK(k == 14u && failures(r) == 0u);
  // A floor faces the tool: 1 against a required 0. A wall is at right angles: 0.
  const ck::CheckResult* floor = find(r, "cable_slot.floor");
  const ck::CheckResult* wall = find(r, "cable_slot.wall[-Y]");
  const ck::CheckResult* top = find(r, "top_face.floor");
  CAD_REQUIRE(floor != nullptr && wall != nullptr && top != nullptr);
  CAD_CHECK(near(floor->measured, 1.0) && near(floor->required, 0.0) && near(top->measured, 1.0));
  CAD_CHECK(near(wall->measured, 0.0) && near(wall->required, 0.0) && !std::signbit(wall->required));
  // A cylinder along the access direction: 1 against a required 1 — a hole's bore and a corner.
  const ck::CheckResult* bore = find(r, "mount[1].bore");
  const ck::CheckResult* corner = find(r, "cable_slot.corner[+X+Y]");
  CAD_REQUIRE(bore != nullptr && corner != nullptr);
  CAD_CHECK(near(bore->measured, 1.0) && near(bore->required, 1.0) && bore->ok);
  CAD_CHECK(near(corner->measured, 1.0) && near(corner->required, 1.0) && corner->ok);
  // With every direction zero nothing is checked.
  CAD_CHECK(ck::reach_results(s.body, s.names, Access(s.names.size(), kNone)).empty());
}

CAD_TEST(undercuts) {
  const m::PartState s = build(false);
  CAD_REQUIRE(s.names.size() == 19u);
  // The same part asked from below: every floor faces away from the tool, the walls and the
  // cylinders are still fine (a wall is at right angles either way, an axis has no direction).
  const std::vector<ck::CheckResult> r = ck::reach_results(s.body, s.names, access_of(s.names, kNone, kDown, kDown));
  CAD_REQUIRE(r.size() == 14u);
  for (const ck::CheckResult& c : r) {
    CAD_REQUIRE(c.entities.size() == 1u);
    const bool floor = c.entities[0].find(".floor") != std::string::npos;
    CAD_CHECK(c.ok == !floor);
    CAD_CHECK(c.note == (floor ? "undercut" : "access") && c.rule == "reach");
    if (floor) CAD_CHECK(near(c.measured, -1.0) && near(c.required, 0.0));
  }
  CAD_CHECK(failures(r) == 4u);  // top_face.floor, cable_slot.floor, mount[1].floor, mount[2].floor
  // Asked from the front: a floor is at right angles (passes), the wall facing +Y faces away from a
  // tool coming from -Y, the one facing -Y faces it, and no cylinder has its axis along Y.
  const std::vector<ck::CheckResult> q = ck::reach_results(s.body, s.names, access_of(s.names, kNone, kFront, kFront));
  const ck::CheckResult* floor = find(q, "cable_slot.floor");
  const ck::CheckResult* near_wall = find(q, "cable_slot.wall[-Y]");
  const ck::CheckResult* far_wall = find(q, "cable_slot.wall[+Y]");
  const ck::CheckResult* bore = find(q, "mount[2].bore");
  const ck::CheckResult* corner = find(q, "cable_slot.corner[-X-Y]");
  CAD_REQUIRE(floor != nullptr && near_wall != nullptr && far_wall != nullptr && bore != nullptr && corner != nullptr);
  CAD_CHECK(floor->ok && near(floor->measured, 0.0));
  // wall[-Y] is the pocket's wall on its -Y side; its outward normal points into the pocket, +Y.
  CAD_CHECK(!near_wall->ok && near(near_wall->measured, -1.0) && near_wall->note == "undercut");
  CAD_CHECK(far_wall->ok && near(far_wall->measured, 1.0) && far_wall->note == "access");
  CAD_CHECK(!bore->ok && near(bore->measured, 0.0) && near(bore->required, 1.0) && bore->note == "axis");
  CAD_CHECK(!corner->ok && corner->note == "axis");
}

CAD_TEST(a_pocket_from_the_side) {
  const m::PartState s = build(true);
  CAD_REQUIRE(s.names.size() == 28u);
  // Each op's faces with its own setup's direction: everything is reachable.
  std::vector<ck::CheckResult> r = ck::reach_results(s.body, s.names, access_of(s.names, kNone, kUp, kFront));
  CAD_CHECK(r.size() == 23u && failures(r) == 0u);
  const ck::CheckResult* wf = find(r, "window.floor");
  CAD_REQUIRE(wf != nullptr);
  CAD_CHECK(near(wf->measured, 1.0) && wf->ok);
  // The window's faces asked from the top: its floor is a vertical face (passes, 0), its wall
  // facing down is an undercut, its wall facing up is not, and its four corner cylinders lie along
  // Y, not along the tool.
  r = ck::reach_results(s.body, s.names, access_of(s.names, kNone, kNone, kUp));
  CAD_REQUIRE(r.size() == 9u);
  for (const ck::CheckResult& c : r) CAD_CHECK(c.entities.size() == 1u && c.entities[0].rfind("window.", 0) == 0);
  const ck::CheckResult* floor = find(r, "window.floor");
  const ck::CheckResult* lower = find(r, "window.wall[-Z]");
  const ck::CheckResult* upper = find(r, "window.wall[+Z]");
  CAD_REQUIRE(floor != nullptr && lower != nullptr && upper != nullptr);
  CAD_CHECK(floor->ok && near(floor->measured, 0.0));
  CAD_CHECK(lower->ok && near(lower->measured, 1.0));
  CAD_CHECK(!upper->ok && near(upper->measured, -1.0) && upper->note == "undercut");
  const ck::CheckResult* corner = find(r, "window.corner[+X+Z]");
  CAD_REQUIRE(corner != nullptr);
  CAD_CHECK(!corner->ok && near(corner->measured, 0.0) && corner->note == "axis");
  CAD_CHECK(failures(r) == 5u);
}

CAD_TEST(a_reversed_face) {
  // A face's outward normal is its surface's normal, negated when the face is reversed
  // (cad/topo/body.hpp). Turning the pocket's floor over by hand makes it face away from the tool.
  m::PartState s = build(false);
  CAD_REQUIRE(s.names.size() == 19u && s.names[6] == "cable_slot.floor");
  CAD_REQUIRE(!s.body.faces[6].reversed);
  s.body.faces[6].reversed = true;
  const std::vector<ck::CheckResult> r = ck::reach_results(s.body, s.names, access_of(s.names, kNone, kUp, kUp));
  const ck::CheckResult* floor = find(r, "cable_slot.floor");
  CAD_REQUIRE(floor != nullptr);
  CAD_CHECK(!floor->ok && near(floor->measured, -1.0) && floor->note == "undercut");
  CAD_CHECK(failures(r) == 1u);
  // A cylinder's test has no sign, so its reversed flag changes nothing.
  CAD_REQUIRE(s.names[8] == "cable_slot.corner[+X-Y]");
  s.body.faces[8].reversed = !s.body.faces[8].reversed;
  CAD_CHECK(failures(ck::reach_results(s.body, s.names, access_of(s.names, kNone, kUp, kUp))) == 1u);
}

CAD_TEST(stock_faces_when_asked) {
  // Nothing in the function knows "stock": a face is checked when its direction is not zero.
  const m::PartState s = build(false);
  const std::vector<ck::CheckResult> r = ck::reach_results(s.body, s.names, access_of(s.names, kUp, kNone, kNone));
  CAD_REQUIRE(r.size() == 5u);
  const ck::CheckResult* bottom = find(r, "stock.bottom");
  const ck::CheckResult* side = find(r, "stock.side[+X]");
  CAD_REQUIRE(bottom != nullptr && side != nullptr);
  CAD_CHECK(!bottom->ok && near(bottom->measured, -1.0) && side->ok && near(side->measured, 0.0));
}

CAD_TEST(short_lists_and_the_tolerance) {
  const m::PartState s = build(false);
  // A direction list shorter than the names: the faces past its end are not checked.
  Access a = access_of(s.names, kNone, kUp, kUp);
  a.resize(8);
  const std::vector<ck::CheckResult> r = ck::reach_results(s.body, s.names, a);
  CAD_REQUIRE(r.size() == 3u);
  CAD_CHECK(r[0].entities == Names{s.names[5]} && r[2].entities == Names{s.names[7]});
  CAD_CHECK(ck::reach_results(s.body, s.names, Access{}).empty());
  // The tolerance: a direction tilted a hair away from a wall still passes, a little more does not.
  CAD_CHECK(near(ck::kReachTol, 1e-9));
  const std::size_t f = 7;  // cable_slot.wall[-Y], outward normal +Y
  CAD_REQUIRE(s.names[f] == "cable_slot.wall[-Y]");
  Access one(s.names.size(), kNone);
  one[f] = Vec3{0.0, -1e-10, 1.0};
  std::vector<ck::CheckResult> q = ck::reach_results(s.body, s.names, one);
  CAD_REQUIRE(q.size() == 1u);
  CAD_CHECK(q[0].ok && q[0].measured < 0.0);
  one[f] = Vec3{0.0, -1e-8, 1.0};
  q = ck::reach_results(s.body, s.names, one);
  CAD_REQUIRE(q.size() == 1u);
  CAD_CHECK(!q[0].ok && q[0].note == "undercut");
  // A cylinder: its axis a hair off the direction passes, more does not.
  const std::size_t c = 8;
  CAD_REQUIRE(s.names[c] == "cable_slot.corner[+X-Y]");
  one.assign(s.names.size(), kNone);
  one[c] = Vec3{0.0, 1e-6, 1.0};  // |dot| is 1, the tilt changes it by 5e-13
  q = ck::reach_results(s.body, s.names, one);
  CAD_REQUIRE(q.size() == 1u);
  CAD_CHECK(q[0].ok);
  one[c] = Vec3{0.0, 0.6, 0.8};
  q = ck::reach_results(s.body, s.names, one);
  CAD_REQUIRE(q.size() == 1u);
  CAD_CHECK(!q[0].ok && near(q[0].measured, 0.8) && q[0].note == "axis");
  // A direction that is tiny but not zero is still a direction: the face is checked.
  one.assign(s.names.size(), kNone);
  one[5] = Vec3{0.0, 0.0, 1e-300};
  CAD_CHECK(ck::reach_results(s.body, s.names, one).size() == 1u);
  one[5] = Vec3{0.0, 0.0, -0.0};
  CAD_CHECK(ck::reach_results(s.body, s.names, one).empty());
}
