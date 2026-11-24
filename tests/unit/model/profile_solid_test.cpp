// profile_solid_test.cpp — acceptance tests for T-274: profile_solid (cad/model/profile_solid.hpp)
// builds the solid of a ProfileShape between two levels of a coordinate axis and gives the role of
// each face — the body and names `op extrude` gives for the same profile, plane, offset and height.
//
// - for each of the six kinds, on each plane: the same faces, vertices and roles as the part
//   `op extrude "b" { plane ..; offset ..; profile ..; [corner_radius ..]; height .. }` builds, and a
//   valid solid;
// - only the fields of the shape's kind are used; `run` is not looked at;
// - a shape that cannot be built gives its ExtrudeError and nothing else; so do a bad axis, offset,
//   height and tolerance.
#include "cad/model/profile_solid.hpp"
#include "cad_test.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/build.hpp"
#include "cad/model/profile_shape.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/ops/extrude.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"

namespace l = cad::lang;
namespace m = cad::model;
namespace t = cad::topo;
using K = m::ProfileKind;
using E = cad::ops::ExtrudeError;
using Names = std::vector<std::string>;

namespace {

constexpr double kTol = 1e-6;

// The part `op extrude "b"` builds from these statements.
m::PartState extruded(std::string_view plane, std::string_view profile) {
  l::SyntaxTree tree;
  std::vector<l::Diagnostic> d;
  const std::string src = "part \"p\" {\n  units mm\n  op extrude \"b\" {\n    plane " + std::string(plane) +
                          "\n    offset 3\n    " + std::string(profile) + "\n    height 7\n  }\n}\n";
  if (!l::parse_file(l::tokenize(src), tree, d)) return {};
  m::BuildResult r = m::build_part(tree, tree.root, kTol);
  if (r.error != m::BuildError::none) return {};
  return std::move(r.state);
}

bool near(double a, double b) { return std::fabs(a - b) < 1e-9; }

// The same solid: face, edge and vertex counts, every vertex at the same place in the same order,
// every face on the same kind of surface, and names[f] == "b." + roles[f].
bool same(const m::ProfileSolid& s, const m::PartState& want) {
  if (s.error != E::none || want.body.faces.empty()) return false;
  const t::Body& a = s.body;
  const t::Body& b = want.body;
  if (a.faces.size() != b.faces.size() || a.edges.size() != b.edges.size() || a.vertices.size() != b.vertices.size())
    return false;
  for (std::size_t i = 0; i < a.vertices.size(); ++i) {
    if (!near(a.vertices[i].point.x, b.vertices[i].point.x) || !near(a.vertices[i].point.y, b.vertices[i].point.y) ||
        !near(a.vertices[i].point.z, b.vertices[i].point.z))
      return false;
  }
  if (s.roles.size() != a.faces.size() || want.names.size() != a.faces.size()) return false;
  for (std::size_t f = 0; f < a.faces.size(); ++f) {
    if (a.faces[f].surface.kind != b.faces[f].surface.kind) return false;
    if (want.names[f] != "b." + s.roles[f]) return false;
  }
  return t::check_topology(a).empty() && t::check_geometry(a).empty();
}

m::ProfileShape rect(double r = 0.0) {
  m::ProfileShape s;
  s.kind = r > 0.0 ? K::rounded_rect : K::rect;
  s.center = {50, 30};
  s.size = {40, 12};
  s.radius = r;
  return s;
}
m::ProfileShape polygon(double r = 0.0) {
  m::ProfileShape s;
  s.kind = r > 0.0 ? K::rounded_polygon : K::polygon;
  s.points = {{10, 10}, {60, 10}, {60, 25}, {30, 25}, {30, 45}, {10, 45}};
  s.radius = r;
  return s;
}
m::ProfileShape slot() {
  m::ProfileShape s;
  s.kind = K::slot;
  s.center = {50, 30};
  s.size = {12, 40};
  return s;
}
m::ProfileShape circle() {
  m::ProfileShape s;
  s.kind = K::circle;
  s.center = {50, 30};
  s.diameter = 16;
  return s;
}

const char* const kRect = "profile rect(center: (50, 30), size: (40, 12))";
const char* const kPoly = "profile polygon((10, 10), (60, 10), (60, 25), (30, 25), (30, 45), (10, 45))";
const char* const kSlot = "profile slot(center: (50, 30), size: (12, 40))";
const char* const kCircle = "profile circle(center: (50, 30), diameter: 16)";

bool refused(const m::ProfileSolid& s, E e) { return s.error == e && s.body.faces.empty() && s.roles.empty(); }

}  // namespace

CAD_TEST(the_six_kinds_on_each_plane) {
  const std::array<const char*, 3> planes = {"YZ", "XZ", "XY"};
  for (std::uint8_t axis = 0; axis < 3; ++axis) {
    const char* p = planes[axis];
    CAD_CHECK(same(m::profile_solid(rect(), axis, 3.0, 7.0, kTol), extruded(p, kRect)));
    CAD_CHECK(same(m::profile_solid(rect(3.0), axis, 3.0, 7.0, kTol),
                   extruded(p, std::string(kRect) + "\n    corner_radius 3")));
    CAD_CHECK(same(m::profile_solid(polygon(), axis, 3.0, 7.0, kTol), extruded(p, kPoly)));
    CAD_CHECK(same(m::profile_solid(polygon(2.0), axis, 3.0, 7.0, kTol),
                   extruded(p, std::string(kPoly) + "\n    corner_radius 2")));
    CAD_CHECK(same(m::profile_solid(slot(), axis, 3.0, 7.0, kTol), extruded(p, kSlot)));
    CAD_CHECK(same(m::profile_solid(circle(), axis, 3.0, 7.0, kTol), extruded(p, kCircle)));
  }
  // Another radius gives another solid: the radius is the shape's, not a constant.
  CAD_CHECK(same(m::profile_solid(polygon(4.0), 2, 3.0, 7.0, kTol), extruded("XY", std::string(kPoly) + "\n    corner_radius 4")));
  CAD_CHECK(same(m::profile_solid(rect(1.5), 2, 3.0, 7.0, kTol), extruded("XY", std::string(kRect) + "\n    corner_radius 1.5")));
  CAD_CHECK(!same(m::profile_solid(polygon(4.0), 2, 3.0, 7.0, kTol), extruded("XY", std::string(kPoly) + "\n    corner_radius 2")));
}

CAD_TEST(the_roles) {
  CAD_CHECK(m::profile_solid(rect(), 2, 0.0, 5.0, kTol).roles ==
            Names({"end", "start", "side[-Y]", "side[+X]", "side[+Y]", "side[-X]"}));
  CAD_CHECK(m::profile_solid(circle(), 2, 0.0, 5.0, kTol).roles == Names({"side", "start", "end"}));
  CAD_CHECK(m::profile_solid(slot(), 2, 0.0, 5.0, kTol).roles ==
            Names({"end", "start", "side[+X]", "round[+Y]", "side[-X]", "round[-Y]"}));
  const Names poly = m::profile_solid(polygon(), 2, 0.0, 5.0, kTol).roles;
  CAD_REQUIRE(poly.size() == 8u);
  CAD_CHECK(poly[0] == "end" && poly[1] == "start" && poly[2] == "side[1]" && poly[7] == "side[6]");
  CAD_CHECK(m::profile_solid(rect(3.0), 2, 0.0, 5.0, kTol).roles.size() == 10u);
  CAD_CHECK(m::profile_solid(polygon(2.0), 2, 0.0, 5.0, kTol).roles.size() == 13u);   // 6 sides, 5 convex corners
}

CAD_TEST(only_the_kinds_own_fields_count) {
  {  // a rect with leftovers in the other fields is the same rect
    m::ProfileShape s = rect();
    s.radius = 500.0;
    s.diameter = -1.0;
    s.points = {{0, 0}};
    s.run.error = m::RunError::profile;   // not looked at
    CAD_CHECK(same(m::profile_solid(s, 2, 3.0, 7.0, kTol), extruded("XY", kRect)));
  }
  {  // a polygon ignores center, size and radius
    m::ProfileShape s = polygon();
    s.center = {1, 1};
    s.size = {0, 0};
    s.radius = 500.0;
    CAD_CHECK(same(m::profile_solid(s, 2, 3.0, 7.0, kTol), extruded("XY", kPoly)));
  }
  {  // a circle ignores size and radius; a slot ignores radius and diameter
    m::ProfileShape c = circle();
    c.size = {0, 0};
    c.radius = 500.0;
    CAD_CHECK(same(m::profile_solid(c, 2, 3.0, 7.0, kTol), extruded("XY", kCircle)));
    m::ProfileShape s = slot();
    s.radius = 500.0;
    s.diameter = -1.0;
    CAD_CHECK(same(m::profile_solid(s, 2, 3.0, 7.0, kTol), extruded("XY", kSlot)));
  }
}

CAD_TEST(what_cannot_be_built) {
  {  // the shape itself
    m::ProfileShape r = rect(6.0);   // radius = half the short side: no straight part left
    CAD_CHECK(refused(m::profile_solid(r, 2, 0.0, 5.0, kTol), E::ring));
    m::ProfileShape sq = slot();
    sq.size = {12, 12};              // a square slot is a circle, not a slot
    CAD_CHECK(refused(m::profile_solid(sq, 2, 0.0, 5.0, kTol), E::ring));
    m::ProfileShape bow;
    bow.kind = K::polygon;
    bow.points = {{0, 0}, {10, 10}, {10, 0}, {0, 10}};   // crosses itself
    CAD_CHECK(m::profile_solid(bow, 2, 0.0, 5.0, kTol).error != E::none);
    CAD_CHECK(m::profile_solid(bow, 2, 0.0, 5.0, kTol).body.faces.empty());
    m::ProfileShape c = circle();
    c.diameter = 0.0;
    CAD_CHECK(refused(m::profile_solid(c, 2, 0.0, 5.0, kTol), E::prism));
    m::ProfileShape z = rect();
    z.size = {0, 12};
    CAD_CHECK(m::profile_solid(z, 2, 0.0, 5.0, kTol).error != E::none);
  }
  // the placement, for every kind: axis, offset, height, tolerance
  const std::array<m::ProfileShape, 6> all = {rect(), rect(3.0), polygon(), polygon(2.0), slot(), circle()};
  const double nan = std::numeric_limits<double>::quiet_NaN();
  for (const m::ProfileShape& s : all) {
    CAD_CHECK(refused(m::profile_solid(s, 3, 0.0, 5.0, kTol), E::bad_axis));
    CAD_CHECK(refused(m::profile_solid(s, 2, nan, 5.0, kTol), E::bad_offset));
    CAD_CHECK(refused(m::profile_solid(s, 2, 0.0, 0.0, kTol), E::bad_height));
    CAD_CHECK(refused(m::profile_solid(s, 2, 0.0, -5.0, kTol), E::bad_height));
    CAD_CHECK(refused(m::profile_solid(s, 2, 0.0, 5.0, 0.0), E::bad_tolerance));
  }
}
