// run_pocket_rounded_polygon_test.cpp — acceptance tests for T-240: a pocket with a `polygon` profile
// takes `corner_radius` (cad/model/run_pocket.hpp), cutting rounded_polygon_pocket (T-236) and naming
// its faces with rounded_polygon_roles (T-238), through build_part.
//
// - a triangle with corner_radius 3: `p.floor`, `p.wall[1..3]`, `p.corner[1..3]`, each corner the
//   cylinder of that radius at the file's point; listed the other way round the names stay with the
//   file's points; a parameter and a unit as the radius; another setup;
// - a concave outline: the reflex point has no corner;
// - without corner_radius a polygon is still sharp; a rect, a circle and a slot behave as before;
// - errors: a radius that does not read (argument), one too large for the outline (recess, the
//   ring's), and nothing is kept.
#include "cad/model/run_pocket.hpp"
#include "cad_test.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "cad/geom/cylinder.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/model/build.hpp"
#include "cad/model/op_args.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/ops/recess_op.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"

namespace l = cad::lang;
namespace m = cad::model;
using cad::math::Point3;
using cad::math::Vec3;

namespace {

// A plate 100 x 60 x 20 with 1 milled off the top (6 faces), then the pocket "p" with `body`.
std::string part(std::string_view body) {
  return "part \"plate\" {\n"                                      // line 1
         "  units mm\n"                                            // 2
         "  param r = 2mm\n"                                       // 3
         "  process mill_3axis { stock block(100, 60, 20) }\n"     // 4
         "  setup top { access +Z }\n"                             // 5
         "  setup front { access -Y }\n"                           // 6
         "  op face_mill \"top_face\" {\n    setup top\n    depth 1\n  }\n"  // 7 .. 10
         "  op pocket \"p\" {\n" +                                 // 11
         std::string(body) + "  }\n}\n";
}

struct Built {
  l::SyntaxTree tree;
  m::BuildResult r;
  bool parsed = false;
};

Built build(std::string_view body) {
  Built b;
  std::vector<l::Diagnostic> d;
  b.parsed = l::parse_file(l::tokenize(part(body)), b.tree, d) && !b.tree.statements.empty();
  if (b.parsed) b.r = m::build_part(b.tree, b.tree.root, 1e-6);
  return b;
}

bool good(const Built& b) {
  return b.parsed && b.r.error == m::BuildError::none && cad::topo::check_topology(b.r.state.body).empty() &&
         cad::topo::check_geometry(b.r.state.body).empty() && b.r.state.names.size() == b.r.state.body.faces.size();
}

// How many faces are named `name`.
int count(const m::PartState& s, std::string_view name) {
  return static_cast<int>(std::count(s.names.begin(), s.names.end(), std::string(name)));
}

// How many names start with `prefix`.
int count_prefix(const m::PartState& s, std::string_view prefix) {
  int n = 0;
  for (const std::string& name : s.names)
    if (name.starts_with(prefix)) ++n;
  return n;
}

// The one face named `name` is a cylinder of `radius` whose axis is nearer `near_point` than `d_max`
// and further than the radius (the corner's own point lies outside the arc).
bool corner_at(const m::PartState& s, std::string_view name, double radius, Point3 near_point, double d_max) {
  if (count(s, name) != 1) return false;
  for (std::size_t f = 0; f < s.names.size(); ++f) {
    if (s.names[f] != name) continue;
    const cad::topo::Face& face = s.body.faces[f];
    if (face.surface.kind != cad::topo::SurfaceKind::cylinder) return false;
    const cad::geom::Cylinder& c = s.body.cylinders[face.surface.index];
    if (std::fabs(c.radius - radius) > 1e-9) return false;
    const Vec3 d = near_point - c.frame.origin;
    const Vec3 n = c.frame.normal;
    const double dist = cad::math::length(d - n * cad::math::dot(d, n));
    return dist > radius && dist < d_max;
  }
  return false;
}

bool plane_named(const m::PartState& s, std::string_view name) {
  if (count(s, name) != 1) return false;
  for (std::size_t f = 0; f < s.names.size(); ++f)
    if (s.names[f] == name) return s.body.faces[f].surface.kind == cad::topo::SurfaceKind::plane;
  return false;
}

// The build failed in the pocket op (op index 1) with run error `e`, and no face of "p" was kept.
bool failed(const Built& b, m::RunError e) {
  if (!b.parsed || b.r.error != m::BuildError::op || b.r.op != 1u || b.r.run.error != e) return false;
  return count_prefix(b.r.state, "p.") == 0;
}

std::uint32_t run_line(const Built& b) {
  return b.r.run.stmt < b.tree.statements.size() ? b.tree.statements[b.r.run.stmt].line : 0u;
}

}  // namespace

CAD_TEST(rounded_triangle) {
  // Points 1 (20, 10), 2 (60, 10), 3 (40, 40); the milled top is at z = 19.
  const Built b = build("    setup top\n    profile polygon((20, 10), (60, 10), (40, 40))\n    depth 5\n    corner_radius 3\n");
  CAD_REQUIRE(good(b));
  const m::PartState& s = b.r.state;
  CAD_CHECK(s.names.size() == 13u && count_prefix(s, "p.") == 7);
  CAD_CHECK(plane_named(s, "p.floor") && plane_named(s, "p.wall[1]") && plane_named(s, "p.wall[2]") &&
            plane_named(s, "p.wall[3]"));
  CAD_CHECK(corner_at(s, "p.corner[1]", 3.0, Point3{20.0, 10.0, 19.0}, 12.0));
  CAD_CHECK(corner_at(s, "p.corner[2]", 3.0, Point3{60.0, 10.0, 19.0}, 12.0));
  CAD_CHECK(corner_at(s, "p.corner[3]", 3.0, Point3{40.0, 40.0, 19.0}, 12.0));
  // The earlier names are kept in place.
  CAD_CHECK(s.names[0] == "stock.bottom" && s.names[5] == "top_face.floor");

  // Listed the other way round: the same solid, and each name stays with the file's point.
  const Built c = build("    setup top\n    profile polygon((20, 10), (40, 40), (60, 10))\n    depth 5\n    corner_radius 3\n");
  CAD_REQUIRE(good(c));
  CAD_CHECK(c.r.state.names.size() == 13u);
  CAD_CHECK(corner_at(c.r.state, "p.corner[1]", 3.0, Point3{20.0, 10.0, 19.0}, 12.0));
  CAD_CHECK(corner_at(c.r.state, "p.corner[2]", 3.0, Point3{40.0, 40.0, 19.0}, 12.0));
  CAD_CHECK(corner_at(c.r.state, "p.corner[3]", 3.0, Point3{60.0, 10.0, 19.0}, 12.0));
  CAD_CHECK(plane_named(c.r.state, "p.wall[1]") && plane_named(c.r.state, "p.wall[3]"));
}

CAD_TEST(radius_values_and_setups) {
  // A parameter, and a length with its own unit.
  {
    const Built b = build("    setup top\n    profile polygon((20, 10), (60, 10), (40, 40))\n    depth 5\n    corner_radius r\n");
    CAD_REQUIRE(good(b));
    CAD_CHECK(corner_at(b.r.state, "p.corner[1]", 2.0, Point3{20.0, 10.0, 19.0}, 8.0));
  }
  {
    const Built b = build("    setup top\n    profile polygon((20, 10), (60, 10), (40, 40))\n    depth 5\n    corner_radius 0.1in\n");
    CAD_REQUIRE(good(b));
    CAD_CHECK(corner_at(b.r.state, "p.corner[3]", 2.54, Point3{40.0, 40.0, 19.0}, 10.0));
  }
  // From the front (access -Y): the profile is (x, z), the face y = 0.
  {
    const Built b = build("    setup front\n    profile polygon((20, 4), (60, 4), (40, 15))\n    depth 5\n    corner_radius 1\n");
    CAD_REQUIRE(good(b));
    CAD_CHECK(b.r.state.names.size() == 13u);
    CAD_CHECK(corner_at(b.r.state, "p.corner[1]", 1.0, Point3{20.0, 0.0, 4.0}, 5.0));
    CAD_CHECK(corner_at(b.r.state, "p.corner[2]", 1.0, Point3{60.0, 0.0, 4.0}, 5.0));
    CAD_CHECK(corner_at(b.r.state, "p.corner[3]", 1.0, Point3{40.0, 0.0, 15.0}, 5.0));
  }
}

CAD_TEST(reflex_point_has_no_corner) {
  // An L: point 4 (40, 30) is the reflex one.
  const Built b = build("    setup top\n    profile polygon((20, 10), (60, 10), (60, 30), (40, 30), (40, 50), (20, 50))\n"
                        "    depth 5\n    corner_radius 2\n");
  CAD_REQUIRE(good(b));
  const m::PartState& s = b.r.state;
  CAD_CHECK(s.names.size() == 6u + 1u + 6u + 5u);
  for (const char* w : {"p.wall[1]", "p.wall[2]", "p.wall[3]", "p.wall[4]", "p.wall[5]", "p.wall[6]"}) CAD_CHECK(plane_named(s, w));
  CAD_CHECK(count(s, "p.corner[4]") == 0);
  CAD_CHECK(corner_at(s, "p.corner[1]", 2.0, Point3{20.0, 10.0, 19.0}, 3.0));
  CAD_CHECK(corner_at(s, "p.corner[2]", 2.0, Point3{60.0, 10.0, 19.0}, 3.0));
  CAD_CHECK(corner_at(s, "p.corner[3]", 2.0, Point3{60.0, 30.0, 19.0}, 3.0));
  CAD_CHECK(corner_at(s, "p.corner[5]", 2.0, Point3{40.0, 50.0, 19.0}, 3.0));
  CAD_CHECK(corner_at(s, "p.corner[6]", 2.0, Point3{20.0, 50.0, 19.0}, 3.0));
}

CAD_TEST(other_profiles_unchanged) {
  // No corner_radius: the sharp polygon pocket, walls only.
  {
    const Built b = build("    setup top\n    profile polygon((20, 10), (60, 10), (40, 40))\n    depth 5\n");
    CAD_REQUIRE(good(b));
    CAD_CHECK(b.r.state.names.size() == 10u && count_prefix(b.r.state, "p.corner") == 0 && count_prefix(b.r.state, "p.wall[") == 3);
  }
  // A rect with corner_radius is still the rounded pocket, its corners named by side.
  {
    const Built b = build("    setup top\n    profile rect(center: (50, 30), size: (40, 12))\n    depth 8\n    corner_radius 3\n");
    CAD_REQUIRE(good(b));
    CAD_CHECK(count(b.r.state, "p.corner[+X+Y]") == 1 && count(b.r.state, "p.wall[-Y]") == 1 && count_prefix(b.r.state, "p.") == 9);
  }
  // A circle and a slot have no corners: corner_radius is still refused there, at its statement.
  for (const char* profile : {"circle(center: (50, 30), diameter: 20)", "slot(center: (50, 30), size: (40, 12))"}) {
    const Built b = build("    setup top\n    profile " + std::string(profile) + "\n    depth 5\n    corner_radius 3\n");
    CAD_CHECK(failed(b, m::RunError::argument) && b.r.run.arg == m::ArgError::bad_form && run_line(b) == 15u);
  }
}

CAD_TEST(errors) {
  // A radius that does not read: the argument's own error, at its statement (line 15).
  {
    const Built b = build("    setup top\n    profile polygon((20, 10), (60, 10), (40, 40))\n    depth 5\n    corner_radius 0\n");
    CAD_CHECK(failed(b, m::RunError::argument) && b.r.run.arg == m::ArgError::not_positive && run_line(b) == 15u);
  }
  {
    const Built b = build("    setup top\n    profile polygon((20, 10), (60, 10), (40, 40))\n    depth 5\n    corner_radius 30deg\n");
    CAD_CHECK(failed(b, m::RunError::argument) && run_line(b) == 15u);
  }
  // Too large for the outline (the triangle's inscribed circle has radius about 10.8): the ring
  // refuses it, reported as the recess failing, at the op (line 11).
  {
    const Built b = build("    setup top\n    profile polygon((20, 10), (60, 10), (40, 40))\n    depth 5\n    corner_radius 12\n");
    CAD_CHECK(failed(b, m::RunError::recess) && run_line(b) == 11u);
    CAD_CHECK(b.r.run.op_error == static_cast<std::uint8_t>(cad::ops::RecessOpError::ring));
    CAD_CHECK(b.r.state.names.size() == 6u);
  }
  {
    const Built b = build("    setup top\n    profile polygon((20, 10), (60, 10), (40, 40))\n    depth 5\n    corner_radius 10\n");
    CAD_CHECK(good(b));
  }
  // A polygon that is not one is still the profile's or the ring's error, radius or not.
  {
    const Built b = build("    setup top\n    profile polygon((20, 10), (60, 40), (60, 10), (20, 40))\n    depth 5\n    corner_radius 2\n");
    CAD_CHECK(failed(b, m::RunError::recess) && b.r.run.op_error == static_cast<std::uint8_t>(cad::ops::RecessOpError::ring));
  }
  // Off the part.
  {
    const Built b = build("    setup top\n    profile polygon((20, 10), (120, 10), (40, 40))\n    depth 5\n    corner_radius 2\n");
    CAD_CHECK(failed(b, m::RunError::recess) && b.r.run.op_error == static_cast<std::uint8_t>(cad::ops::RecessOpError::placement));
  }
}
