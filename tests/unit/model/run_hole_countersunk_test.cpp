// run_hole_countersunk_test.cpp — acceptance tests for T-307: `op hole` with `type countersunk`
// cuts the hole and its countersink (cad/model/run_hole.hpp, cad::ops::countersunk_hole; D-026),
// through build_part.
//
// - one hole: three new faces named <op>.countersink, .floor and .bore, in that order, each where
//   the statements say; the angle statement is the included angle and defaults to 90 degrees;
// - a pattern: three faces per instance, instance by instance; a skipped instance has none;
// - from another direction; beside holes of the other kinds, which are cut and named as before;
// - what the cut refuses is reported as `recess: <word>` with the instance, and nothing is kept:
//   a hole no deeper than its countersink, a countersink off the edge, a hole through the bottom;
// - the errors of reading the type come first and still name their statement.
#include "cad/model/run_hole.hpp"
#include "cad_test.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "cad/geom/cone.hpp"
#include "cad/geom/cylinder.hpp"
#include "cad/geom/plane.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/build.hpp"
#include "cad/model/build_report.hpp"
#include "cad/model/hole.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/ops/recess_op.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"

namespace l = cad::lang;
namespace m = cad::model;
using Names = std::vector<std::string>;

namespace {

// A plate 100 x 60 x 20 (6 faces), then `ops` from line 5.
std::string part(std::string_view ops) {
  return "part \"plate\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n"
         "  setup top { access +Z }\n" + std::string(ops) + "}\n";
}

struct Built {
  l::SyntaxTree tree;
  m::BuildResult r;
  bool parsed = false;
};

Built build(std::string_view ops) {
  Built b;
  std::vector<l::Diagnostic> d;
  b.parsed = l::parse_file(l::tokenize(part(ops)), b.tree, d) && !b.tree.statements.empty();
  if (b.parsed) b.r = m::build_part(b.tree, b.tree.root, 1e-6);
  return b;
}

bool ok(const Built& b) {
  return b.parsed && b.r.error == m::BuildError::none && b.r.state.names.size() == b.r.state.body.faces.size() &&
         cad::topo::check_topology(b.r.state.body).empty() && cad::topo::check_geometry(b.r.state.body).empty();
}

// An M5 flat-head screw's hole: 5.5 across and `depth` deep, the countersink 10.4 across at 90
// degrees (so 2.45 high).
std::string csunk(std::string_view name, std::string_view pattern, std::string_view depth = "15", std::string_view rest = "",
                  std::string_view setup = "top") {
  return "  op hole \"" + std::string(name) + "\" {\n    setup " + std::string(setup) +
         "\n    type countersunk\n    diameter 5.5\n    depth " + std::string(depth) +
         "\n    countersink_diameter 10.4\n    pattern " + std::string(pattern) + "\n" + std::string(rest) + "  }\n";
}

std::string at(double x, double y) {
  return "grid(origin: (" + std::to_string(x) + ", " + std::to_string(y) + "), pitch: (1, 1), count: (1, 1))";
}

bool near(double a, double b) { return std::fabs(a - b) < 1e-9; }

// The index of the face named `name`; the face count when there is none.
std::size_t face_of(const m::PartState& s, std::string_view name) {
  return static_cast<std::size_t>(std::find(s.names.begin(), s.names.end(), name) - s.names.begin());
}

// Face `name` is a cylinder of radius r about the line x = a, y = b.
bool wall(const m::PartState& s, std::string_view name, double r, double a, double b) {
  const std::size_t f = face_of(s, name);
  if (f >= s.body.faces.size() || s.body.faces[f].surface.kind != cad::topo::SurfaceKind::cylinder) return false;
  const cad::geom::Cylinder& c = s.body.cylinders[s.body.faces[f].surface.index];
  return near(c.frame.origin.x, a) && near(c.frame.origin.y, b) && near(c.radius, r);
}

// Face `name` is a plane at height z.
bool level(const m::PartState& s, std::string_view name, double z) {
  const std::size_t f = face_of(s, name);
  if (f >= s.body.faces.size() || s.body.faces[f].surface.kind != cad::topo::SurfaceKind::plane) return false;
  return near(s.body.planes[s.body.faces[f].surface.index].origin.z, z);
}

// The build failed in op `op` with `recess: <e>` at instance `instance`.
bool refused(const Built& b, std::size_t op, cad::ops::RecessOpError e, std::uint32_t instance) {
  return b.parsed && b.r.error == m::BuildError::op && b.r.op == op && b.r.run.error == m::RunError::recess &&
         b.r.run.op_error == static_cast<std::uint8_t>(e) && b.r.run.instance == instance;
}

// Face `name` is a cone about the line x = a, y = b whose narrow end has radius r at height z,
// with this half angle.
bool cone(const m::PartState& s, std::string_view name, double r, double a, double b, double z, double half) {
  const std::size_t f = face_of(s, name);
  if (f >= s.body.faces.size() || s.body.faces[f].surface.kind != cad::topo::SurfaceKind::cone) return false;
  const cad::geom::Cone& c = s.body.cones[s.body.faces[f].surface.index];
  return near(c.frame.origin.x, a) && near(c.frame.origin.y, b) && near(c.frame.origin.z, z) && near(c.radius, r) &&
         near(c.half_angle, half) && s.body.faces[f].reversed;
}

const double kPi = 3.14159265358979323846;

}  // namespace

CAD_TEST(one_countersunk_hole) {
  const Built b = build(csunk("cover", at(50, 30)));
  CAD_REQUIRE(ok(b));
  const m::PartState& s = b.r.state;
  CAD_REQUIRE(s.names.size() == 9u);
  CAD_CHECK(Names(s.names.begin() + 6, s.names.end()) == Names({"cover.countersink", "cover.floor", "cover.bore"}));
  // No angle statement: 90 degrees included, 45 a side, so the cone ends 2.45 below the top (z = 20).
  CAD_CHECK(cone(s, "cover.countersink", 2.75, 50.0, 30.0, 17.55, kPi / 4.0));
  CAD_CHECK(wall(s, "cover.bore", 2.75, 50.0, 30.0) && level(s, "cover.floor", 5.0));
  // 82 degrees included: 41 a side — the statement's value is halved, not used as it is.
  const Built e = build(csunk("cover", at(50, 30), "15", "    countersink_angle 82deg\n"));
  CAD_REQUIRE(ok(e));
  const double half = 41.0 * kPi / 180.0;
  CAD_CHECK(cone(e.r.state, "cover.countersink", 2.75, 50.0, 30.0, 20.0 - 2.45 / std::tan(half), half));
  // Sizes from parameters and with units, off centre.
  const Built p = build("  param d = 4.5mm\n" +
                        std::string("  op hole \"c\" {\n    setup top\n    type countersunk\n    diameter d\n    depth 0.5in\n"
                                    "    countersink_diameter 2 * d\n    countersink_angle 2 * 60deg\n    pattern ") +
                        at(20, 45) + "\n  }\n");
  CAD_REQUIRE(ok(p));
  CAD_CHECK(cone(p.r.state, "c.countersink", 2.25, 20.0, 45.0, 20.0 - 2.25 / std::sqrt(3.0), kPi / 3.0));
  CAD_CHECK(wall(p.r.state, "c.bore", 2.25, 20.0, 45.0) && level(p.r.state, "c.floor", 7.3));
}

CAD_TEST(a_pattern_of_them) {
  const char* grid = "grid(origin: (20, 15), pitch: (60, 30), count: (2, 2))";
  {
    const Built b = build(csunk("cover[1..4]", grid));
    CAD_REQUIRE(ok(b));
    const m::PartState& s = b.r.state;
    CAD_REQUIRE(s.names.size() == 18u);
    CAD_CHECK(Names(s.names.begin() + 6, s.names.begin() + 12) ==
              Names({"cover[1].countersink", "cover[1].floor", "cover[1].bore", "cover[2].countersink", "cover[2].floor",
                     "cover[2].bore"}));
    CAD_CHECK(s.names[15] == "cover[4].countersink" && s.names[17] == "cover[4].bore");
    CAD_CHECK(cone(s, "cover[1].countersink", 2.75, 20.0, 15.0, 17.55, kPi / 4.0) && wall(s, "cover[1].bore", 2.75, 20.0, 15.0));
    CAD_CHECK(cone(s, "cover[2].countersink", 2.75, 80.0, 15.0, 17.55, kPi / 4.0) && wall(s, "cover[4].bore", 2.75, 80.0, 45.0));
    CAD_CHECK(level(s, "cover[3].floor", 5.0));
  }
  {  // a skipped instance has no faces, and the others keep their numbers
    const Built b = build(csunk("cover[1..4]", grid, "15", "    skip [2]\n"));
    CAD_REQUIRE(ok(b));
    const m::PartState& s = b.r.state;
    CAD_REQUIRE(s.names.size() == 15u);
    CAD_CHECK(s.names[6] == "cover[1].countersink" && s.names[9] == "cover[3].countersink" && s.names[14] == "cover[4].bore");
    CAD_CHECK(face_of(s, "cover[2].bore") == s.names.size() && wall(s, "cover[3].bore", 2.75, 20.0, 45.0));
  }
}

CAD_TEST(other_setups_and_other_types) {
  {  // from below: the cone opens downward and ends 2.45 above the bottom
    const Built b = build("  setup under { access -Z }\n" + csunk("cover", at(50, 30), "15", "", "under"));
    CAD_REQUIRE(ok(b));
    CAD_CHECK(cone(b.r.state, "cover.countersink", 2.75, 50.0, 30.0, 2.45, kPi / 4.0) && level(b.r.state, "cover.floor", 15.0));
  }
  {  // beside a drilled, a counterbored and a reamed hole, each cut and named as before
    const Built b = build("  op hole \"pilot\" {\n    setup top\n    type drilled\n    diameter 6\n    depth 10\n    pattern " +
                          at(15, 30) + "\n  }\n" + csunk("cover", at(40, 30)) +
                          "  op hole \"clamp\" {\n    setup top\n    type counterbored\n    diameter 5.5\n    depth 15\n"
                          "    counterbore_diameter 9.5\n    counterbore_depth 5.5\n    pattern " + at(65, 30) + "\n  }\n" +
                          "  op hole \"pin\" {\n    setup top\n    type reamed\n    diameter 6\n    depth 8\n    pattern " +
                          at(88, 30) + "\n  }\n");
    CAD_REQUIRE(ok(b));
    const m::PartState& s = b.r.state;
    CAD_CHECK(Names(s.names.begin() + 6, s.names.end()) ==
              Names({"pilot.bore", "pilot.floor", "cover.countersink", "cover.floor", "cover.bore", "clamp.counterbore", "clamp.seat",
                     "clamp.bore", "clamp.floor", "pin.bore", "pin.floor"}));
    CAD_CHECK(wall(s, "pilot.bore", 3.0, 15.0, 30.0) && level(s, "pilot.floor", 10.0) && wall(s, "pin.bore", 3.0, 88.0, 30.0) &&
              wall(s, "clamp.counterbore", 4.75, 65.0, 30.0) && level(s, "clamp.seat", 14.5));
  }
}

CAD_TEST(what_the_cut_refuses) {
  using R = cad::ops::RecessOpError;
  {  // the hole no deeper than its countersink (2.45 high)
    const Built b = build(csunk("cover", at(50, 30), "2.45"));
    CAD_CHECK(refused(b, 0u, R::bad_depth, 0u) && b.r.state.names.size() == 6u);
    CAD_CHECK(m::build_message(b.tree, b.r) == "op \"cover\": recess: bad_depth");
    CAD_CHECK(refused(build(csunk("cover", at(50, 30), "1")), 0u, R::bad_depth, 0u));
    CAD_CHECK(ok(build(csunk("cover", at(50, 30), "2.5"))));
  }
  {  // the countersink would cut the plate's edge; a drilled hole of the hole's size there is fine
    const Built b = build(csunk("cover", at(4, 30)));
    CAD_CHECK(refused(b, 0u, R::placement, 0u));
    CAD_CHECK(ok(build("  op hole \"cover\" {\n    setup top\n    type drilled\n    diameter 5.5\n    depth 15\n    pattern " +
                       at(4, 30) + "\n  }\n")));
  }
  {  // the hole would come out of the bottom: the instance is named, and no hole is kept
    const Built b = build(csunk("cover[1..2]", "grid(origin: (30, 30), pitch: (40, 1), count: (2, 1))", "20"));
    CAD_CHECK(refused(b, 0u, R::placement, 1u) && b.r.state.names.size() == 6u);
    CAD_CHECK(m::build_message(b.tree, b.r) == "op \"cover[1..2]\": recess: placement (instance 1)");
  }
  {  // the second instance lands in the first one's opening
    const Built b = build(csunk("cover[1..2]", "grid(origin: (30, 30), pitch: (1, 1), count: (2, 1))"));
    CAD_CHECK(refused(b, 0u, R::no_face, 2u) && b.r.state.names.size() == 6u);
  }
}

CAD_TEST(reading_the_type_comes_first) {
  {  // no countersink_diameter: hole_type, at the op
    const Built b = build("  op hole \"cover\" {\n    setup top\n    type countersunk\n    diameter 5.5\n    depth 15\n    pattern " +
                          at(50, 30) + "\n  }\n");
    CAD_REQUIRE(b.parsed);
    CAD_CHECK(b.r.error == m::BuildError::op && b.r.run.error == m::RunError::hole_type &&
              b.r.run.hole == m::HoleError::countersink);
    CAD_CHECK(m::build_message(b.tree, b.r) == "op \"cover\": hole_type: countersink");
  }
  {  // an angle with no unit, at the countersink_angle statement (line 12)
    const Built b = build(csunk("cover", at(50, 30), "15", "    countersink_angle 90\n"));
    CAD_REQUIRE(b.parsed);
    CAD_CHECK(b.r.run.error == m::RunError::hole_type && b.r.run.hole == m::HoleError::countersink_angle &&
              b.tree.statements[b.r.run.stmt].line == 12u);
    CAD_CHECK(m::build_message(b.tree, b.r) == "op \"cover\": hole_type: countersink_angle");
  }
  {  // a drilled hole with a countersink statement
    const Built b = build("  op hole \"cover\" {\n    setup top\n    type drilled\n    diameter 5.5\n    depth 15\n"
                          "    countersink_diameter 10.4\n    pattern " + at(50, 30) + "\n  }\n");
    CAD_REQUIRE(b.parsed);
    CAD_CHECK(b.r.run.error == m::RunError::hole_type && b.r.run.hole == m::HoleError::extra_countersink);
  }
}
