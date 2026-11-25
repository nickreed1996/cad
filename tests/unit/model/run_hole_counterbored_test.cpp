// run_hole_counterbored_test.cpp — acceptance tests for T-302: `op hole` with `type counterbored`
// cuts the counterbore and the hole (cad/model/run_hole.hpp, cad::ops::counterbored_hole; D-025),
// through build_part.
//
// - one hole: four new faces named <op>.counterbore, .seat, .bore and .floor, in that order, each
//   where the statements say; both depths are measured from the face;
// - a pattern: four faces per instance, instance by instance; a skipped instance has none;
// - from another direction; beside a drilled hole, which is cut and named as before;
// - what the cut refuses is reported as `recess: <word>` with the instance, and nothing is kept:
//   a depth not deeper than the counterbore's, a counterbore off the edge, a hole through the
//   bottom;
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

// An M5 cap screw's hole: 5.5 across and `depth` deep, the counterbore 9.5 across and 5.5 deep.
std::string cbore(std::string_view name, std::string_view pattern, std::string_view depth = "15", std::string_view rest = "",
                  std::string_view setup = "top") {
  return "  op hole \"" + std::string(name) + "\" {\n    setup " + std::string(setup) +
         "\n    type counterbored\n    diameter 5.5\n    depth " + std::string(depth) +
         "\n    counterbore_diameter 9.5\n    counterbore_depth 5.5\n    pattern " + std::string(pattern) + "\n" +
         std::string(rest) + "  }\n";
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

}  // namespace

CAD_TEST(one_counterbored_hole) {
  const Built b = build(cbore("clamp", at(50, 30)));
  CAD_REQUIRE(ok(b));
  const m::PartState& s = b.r.state;
  CAD_REQUIRE(s.names.size() == 10u);
  CAD_CHECK(Names(s.names.begin() + 6, s.names.end()) ==
            Names({"clamp.counterbore", "clamp.seat", "clamp.bore", "clamp.floor"}));
  CAD_CHECK(wall(s, "clamp.counterbore", 4.75, 50.0, 30.0) && wall(s, "clamp.bore", 2.75, 50.0, 30.0));
  // Both depths from the top (z = 20): the seat at 14.5, the hole's floor at 5 — not at -0.5.
  CAD_CHECK(level(s, "clamp.seat", 14.5) && level(s, "clamp.floor", 5.0));
  // Sizes from parameters and with units, off centre.
  const Built p = build("  param d = 4.5mm\n  param h = 0.25in\n" +
                        std::string("  op hole \"c\" {\n    setup top\n    type counterbored\n    diameter d\n    depth 2 * h\n"
                                    "    counterbore_diameter d + 3.5mm\n    counterbore_depth 4.4\n    pattern ") +
                        at(20, 45) + "\n  }\n");
  CAD_REQUIRE(ok(p));
  CAD_CHECK(wall(p.r.state, "c.counterbore", 4.0, 20.0, 45.0) && wall(p.r.state, "c.bore", 2.25, 20.0, 45.0));
  CAD_CHECK(level(p.r.state, "c.seat", 15.6) && level(p.r.state, "c.floor", 7.3));
}

CAD_TEST(a_pattern_of_them) {
  const char* grid = "grid(origin: (20, 15), pitch: (60, 30), count: (2, 2))";
  {
    const Built b = build(cbore("clamp[1..4]", grid));
    CAD_REQUIRE(ok(b));
    const m::PartState& s = b.r.state;
    CAD_REQUIRE(s.names.size() == 22u);
    CAD_CHECK(Names(s.names.begin() + 6, s.names.begin() + 14) ==
              Names({"clamp[1].counterbore", "clamp[1].seat", "clamp[1].bore", "clamp[1].floor", "clamp[2].counterbore",
                     "clamp[2].seat", "clamp[2].bore", "clamp[2].floor"}));
    CAD_CHECK(s.names[18] == "clamp[4].counterbore" && s.names[21] == "clamp[4].floor");
    CAD_CHECK(wall(s, "clamp[1].counterbore", 4.75, 20.0, 15.0) && wall(s, "clamp[1].bore", 2.75, 20.0, 15.0));
    CAD_CHECK(wall(s, "clamp[2].counterbore", 4.75, 80.0, 15.0) && wall(s, "clamp[4].bore", 2.75, 80.0, 45.0));
    CAD_CHECK(level(s, "clamp[3].seat", 14.5) && level(s, "clamp[3].floor", 5.0));
  }
  {  // a skipped instance has no faces, and the others keep their numbers
    const Built b = build(cbore("clamp[1..4]", grid, "15", "    skip [2]\n"));
    CAD_REQUIRE(ok(b));
    const m::PartState& s = b.r.state;
    CAD_REQUIRE(s.names.size() == 18u);
    CAD_CHECK(s.names[6] == "clamp[1].counterbore" && s.names[10] == "clamp[3].counterbore" && s.names[17] == "clamp[4].floor");
    CAD_CHECK(face_of(s, "clamp[2].seat") == s.names.size() && wall(s, "clamp[3].bore", 2.75, 20.0, 45.0));
  }
}

CAD_TEST(other_setups_and_other_types) {
  {  // from below: the depths count up from the bottom
    const Built b = build("  setup under { access -Z }\n" + cbore("clamp", at(50, 30), "15", "", "under"));
    CAD_REQUIRE(ok(b));
    CAD_CHECK(level(b.r.state, "clamp.seat", 5.5) && level(b.r.state, "clamp.floor", 15.0));
    CAD_CHECK(wall(b.r.state, "clamp.counterbore", 4.75, 50.0, 30.0));
  }
  {  // a drilled hole beside it: two faces, named and sized as before; then a counterbored one
    const Built b = build("  op hole \"pilot\" {\n    setup top\n    type drilled\n    diameter 6\n    depth 10\n    pattern " +
                          at(20, 30) + "\n  }\n" + cbore("clamp", at(60, 30)) +
                          "  op hole \"pin\" {\n    setup top\n    type reamed\n    diameter 6\n    depth 8\n    pattern " +
                          at(85, 30) + "\n  }\n");
    CAD_REQUIRE(ok(b));
    const m::PartState& s = b.r.state;
    CAD_CHECK(Names(s.names.begin() + 6, s.names.end()) ==
              Names({"pilot.bore", "pilot.floor", "clamp.counterbore", "clamp.seat", "clamp.bore", "clamp.floor", "pin.bore",
                     "pin.floor"}));
    CAD_CHECK(wall(s, "pilot.bore", 3.0, 20.0, 30.0) && level(s, "pilot.floor", 10.0) && wall(s, "pin.bore", 3.0, 85.0, 30.0));
  }
}

CAD_TEST(what_the_cut_refuses) {
  using R = cad::ops::RecessOpError;
  {  // the hole no deeper than its counterbore
    const Built b = build(cbore("clamp", at(50, 30), "5.5"));
    CAD_CHECK(refused(b, 0u, R::bad_depth, 0u) && b.r.state.names.size() == 6u);
    CAD_CHECK(m::build_message(b.tree, b.r) == "op \"clamp\": recess: bad_depth");
    CAD_CHECK(refused(build(cbore("clamp", at(50, 30), "3")), 0u, R::bad_depth, 0u));
    CAD_CHECK(ok(build(cbore("clamp", at(50, 30), "5.6"))));
  }
  {  // the counterbore would cut the plate's edge; a drilled hole of the hole's size there is fine
    const Built b = build(cbore("clamp", at(4, 30)));
    CAD_CHECK(refused(b, 0u, R::placement, 0u));
    CAD_CHECK(ok(build("  op hole \"clamp\" {\n    setup top\n    type drilled\n    diameter 5.5\n    depth 15\n    pattern " +
                       at(4, 30) + "\n  }\n")));
  }
  {  // the hole would come out of the bottom: the instance is named, and no hole is kept
    const Built b = build(cbore("clamp[1..2]", "grid(origin: (30, 30), pitch: (40, 1), count: (2, 1))", "20"));
    CAD_CHECK(refused(b, 0u, R::placement, 1u) && b.r.state.names.size() == 6u);
    CAD_CHECK(m::build_message(b.tree, b.r) == "op \"clamp[1..2]\": recess: placement (instance 1)");
  }
  {  // the second instance lands in the first one's opening
    const Built b = build(cbore("clamp[1..2]", "grid(origin: (30, 30), pitch: (1, 1), count: (2, 1))"));
    CAD_CHECK(refused(b, 0u, R::no_face, 2u) && b.r.state.names.size() == 6u);
  }
}

CAD_TEST(reading_the_type_comes_first) {
  {  // no counterbore_depth: hole_type, at the op
    const Built b = build("  op hole \"clamp\" {\n    setup top\n    type counterbored\n    diameter 5.5\n    depth 15\n"
                          "    counterbore_diameter 9.5\n    pattern " + at(50, 30) + "\n  }\n");
    CAD_REQUIRE(b.parsed);
    CAD_CHECK(b.r.error == m::BuildError::op && b.r.run.error == m::RunError::hole_type &&
              b.r.run.hole == m::HoleError::counterbore);
  }
  {  // a counterbore no wider than the hole, at the counterbore_diameter statement (line 9)
    const Built b = build("  op hole \"clamp\" {\n    setup top\n    type counterbored\n    diameter 5.5\n"
                          "    counterbore_diameter 5.5\n    counterbore_depth 5.5\n    depth 15\n    pattern " + at(50, 30) + "\n  }\n");
    CAD_REQUIRE(b.parsed);
    CAD_CHECK(b.r.run.error == m::RunError::hole_type && b.r.run.hole == m::HoleError::counterbore_small &&
              b.tree.statements[b.r.run.stmt].line == 9u);
  }
  {  // a drilled hole with a counterbore statement
    const Built b = build("  op hole \"clamp\" {\n    setup top\n    type drilled\n    diameter 5.5\n    depth 15\n"
                          "    counterbore_depth 5.5\n    pattern " + at(50, 30) + "\n  }\n");
    CAD_REQUIRE(b.parsed);
    CAD_CHECK(b.r.run.error == m::RunError::hole_type && b.r.run.hole == m::HoleError::extra_counterbore);
  }
}
