// build_sketch_extrude_arcs_test.cpp — acceptance tests for T-398: `op extrude` with
// `profile sketch(<name>)` whose loop holds an arc builds the prism over the sketch's outline
// (cad/model/run_extrude.hpp, read_sketch_outline, extrude_outline; D-056 point 4).
//
// - a slot drawn with arcs, tangents and a radius extrudes into the same solid as the inline
//   `slot(...)` profile of the same size: same volume, a plane under each line, a cylinder under each
//   arc; the faces are named end, start, side[k] along the sketch's loop;
// - on XZ the names still follow the loop, and each name is true of its face;
// - a D shape (a line and an arc, two points) extrudes;
// - corner_radius with such a profile is refused at the profile as sketch_arc; an outline that
//   crosses itself is the extrude's ring error at the op;
// - a sketch of lines only still extrudes as a polygon.
#include "cad/model/build.hpp"
#include "cad_test.hpp"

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
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/mesh/part_mesh.hpp"
#include "cad/model/build_report.hpp"
#include "cad/model/profile.hpp"
#include "cad/ops/extrude.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"

namespace l = cad::lang;
namespace m = cad::model;
namespace t = cad::topo;
using cad::math::Point3;
using cad::math::Vec3;
using Names = std::vector<std::string>;

namespace {

constexpr double kPi = 3.14159265358979323846;

struct Built {
  l::SyntaxTree tree;
  m::BuildResult r;
  bool parsed = false;
};

Built build(const std::string& src) {
  Built b;
  std::vector<l::Diagnostic> d;
  b.parsed = l::parse_file(l::tokenize(src), b.tree, d) && !b.tree.statements.empty();
  if (b.parsed) b.r = m::build_part(b.tree, b.tree.root, 1e-6);
  return b;
}

bool ok(const Built& b) {
  return b.parsed && b.r.error == m::BuildError::none && b.r.state.names.size() == b.r.state.body.faces.size() &&
         t::check_topology(b.r.state.body).empty() && t::check_geometry(b.r.state.body).empty();
}

double volume(const Built& b) {
  const cad::mesh::PartMesh pm = cad::mesh::part_mesh(b.r.state.body);
  return pm.ok ? cad::mesh::mesh_volume(pm.mesh) : -1.0;
}

std::string part(std::string_view rest) { return "part \"e\" {\n  units mm\n" + std::string(rest) + "}\n"; }

std::string extrude(std::string_view plane, std::string_view profile, std::string_view more = "") {
  return "  op extrude \"body\" {\n    plane " + std::string(plane) + "\n    offset 0\n    profile " + std::string(profile) +
         "\n    height 10\n" + std::string(more) + "  }\n";
}

// A slot drawn roughly (as in build_sketch_arcs_test.cpp): e1 line a b, e2 arc b c m, e3 line c d,
// e4 arc d a n. It solves to a = (11, 10), b = (51, 10), c = (51, 30), d = (11, 30), m = (51, 20),
// n = (11, 20): the slot of center (31, 20) and size 60 x 20.
const char* const kSlot =
    "  op sketch \"s\" {\n    point a(11, 10)\n    point b(49, 11)\n    point c(51, 29)\n    point d(9, 31)\n"
    "    point m(53, 19)\n    point n(8, 21)\n"
    "    line a b\n    arc b c m\n    line c d\n    arc d a n\n"
    "    fix a\n    horizontal e1\n    distance e1 40\n    radius e2 10\n"
    "    tangent e1 e2\n    tangent e2 e3\n    tangent e3 e4\n    tangent e4 e1\n    horizontal e3\n  }\n";

// The face named `name`, or nullptr.
const t::Face* face(const Built& b, const std::string& name) {
  for (std::size_t f = 0; f < b.r.state.names.size(); ++f)
    if (b.r.state.names[f] == name) return &b.r.state.body.faces[f];
  return nullptr;
}

// The face is a plane through `p` whose normal is +-`n`.
bool plane_through(const Built& b, const std::string& name, Point3 p, Vec3 n) {
  const t::Face* f = face(b, name);
  if (f == nullptr || f->surface.kind != t::SurfaceKind::plane) return false;
  const cad::geom::Plane& pl = b.r.state.body.planes[f->surface.index];
  return std::fabs(cad::math::dot(p - pl.origin, pl.normal)) < 1e-6 &&
         std::fabs(std::fabs(cad::math::dot(pl.normal, n)) - 1.0) < 1e-9;
}

// The face is a cylinder of radius r whose axis passes through `p`.
bool cylinder_about(const Built& b, const std::string& name, Point3 p, double r) {
  const t::Face* f = face(b, name);
  if (f == nullptr || f->surface.kind != t::SurfaceKind::cylinder) return false;
  const cad::geom::Cylinder& c = b.r.state.body.cylinders[f->surface.index];
  const Vec3 d = p - c.frame.origin;
  const Vec3 across = d - c.frame.normal * cad::math::dot(d, c.frame.normal);
  return std::fabs(c.radius - r) < 1e-6 && cad::math::length(across) < 1e-6;
}

}  // namespace

CAD_TEST(a_slot_from_a_sketch) {
  const Built sk = build(part(std::string(kSlot) + extrude("XY", "sketch(s)")));
  CAD_REQUIRE(ok(sk));
  CAD_CHECK(sk.r.state.names == Names({"body.end", "body.start", "body.side[1]", "body.side[2]", "body.side[3]", "body.side[4]"}));
  CAD_CHECK(sk.r.state.body.faces.size() == 6u && sk.r.state.body.cylinders.size() == 2u);
  // The same solid as the inline slot of that size.
  const Built in = build(part(extrude("XY", "slot(center: (31, 20), size: (60, 20))")));
  CAD_REQUIRE(ok(in));
  CAD_CHECK(std::fabs(volume(sk) - volume(in)) < 1e-3);
  const double exact = (40.0 * 20.0 + kPi * 100.0) * 10.0;
  CAD_CHECK(volume(sk) > 0.99 * exact && volume(sk) <= exact);
  // Each name is true of its face: the lines are the planes y = 10 and y = 30, the arcs turn about m
  // and n.
  CAD_CHECK(plane_through(sk, "body.side[1]", Point3{31.0, 10.0, 5.0}, Vec3{0.0, 1.0, 0.0}));
  CAD_CHECK(cylinder_about(sk, "body.side[2]", Point3{51.0, 20.0, 5.0}, 10.0));
  CAD_CHECK(plane_through(sk, "body.side[3]", Point3{31.0, 30.0, 5.0}, Vec3{0.0, 1.0, 0.0}));
  CAD_CHECK(cylinder_about(sk, "body.side[4]", Point3{11.0, 20.0, 5.0}, 10.0));
  CAD_CHECK(plane_through(sk, "body.end", Point3{31.0, 20.0, 10.0}, Vec3{0.0, 0.0, 1.0}));
  CAD_CHECK(plane_through(sk, "body.start", Point3{31.0, 20.0, 0.0}, Vec3{0.0, 0.0, 1.0}));
}

CAD_TEST(on_xz_the_names_follow_the_loop) {
  // u is X and v is Z: the outline is mirrored, the ring runs the other way, and every face keeps the
  // number of the loop edge it stands on.
  const Built sk = build(part(std::string(kSlot) + extrude("XZ", "sketch(s)")));
  CAD_REQUIRE(ok(sk));
  CAD_CHECK(sk.r.state.names == Names({"body.end", "body.start", "body.side[4]", "body.side[3]", "body.side[2]", "body.side[1]"}));
  CAD_CHECK(plane_through(sk, "body.side[1]", Point3{31.0, 5.0, 10.0}, Vec3{0.0, 0.0, 1.0}));
  CAD_CHECK(cylinder_about(sk, "body.side[2]", Point3{51.0, 5.0, 20.0}, 10.0));
  CAD_CHECK(plane_through(sk, "body.side[3]", Point3{31.0, 5.0, 30.0}, Vec3{0.0, 0.0, 1.0}));
  CAD_CHECK(cylinder_about(sk, "body.side[4]", Point3{11.0, 5.0, 20.0}, 10.0));
  CAD_CHECK(plane_through(sk, "body.end", Point3{31.0, 10.0, 20.0}, Vec3{0.0, 1.0, 0.0}));
  const Built in = build(part(extrude("XY", "slot(center: (31, 20), size: (60, 20))")));
  CAD_REQUIRE(ok(in));
  CAD_CHECK(std::fabs(volume(sk) - volume(in)) < 1e-3);
}

CAD_TEST(a_d_shape) {
  // Two points: the line a b and the upper half circle back from b to a about m.
  const Built b = build(part("  op sketch \"d\" {\n    point a(0, 0)\n    point b(40, 0)\n    point m(20, 0)\n"
                             "    line a b\n    arc b a m\n    fix a\n    fix b\n    fix m\n  }\n" +
                             extrude("XY", "sketch(d)")));
  CAD_REQUIRE(ok(b));
  CAD_CHECK(b.r.state.names == Names({"body.end", "body.start", "body.side[1]", "body.side[2]"}));
  CAD_CHECK(plane_through(b, "body.side[1]", Point3{20.0, 0.0, 5.0}, Vec3{0.0, 1.0, 0.0}));
  CAD_CHECK(cylinder_about(b, "body.side[2]", Point3{20.0, 0.0, 5.0}, 20.0));
  const double exact = 200.0 * kPi * 10.0;
  CAD_CHECK(volume(b) > 0.99 * exact && volume(b) <= exact);
}

CAD_TEST(refused) {
  {  // corner_radius has nothing it can round between a line and an arc yet (D-056 point 4).
    const Built b = build(part(std::string(kSlot) + extrude("XY", "sketch(s)", "    corner_radius 2\n")));
    CAD_CHECK(b.parsed && b.r.error == m::BuildError::op && b.r.op == 1u && b.r.run.error == m::RunError::profile &&
              b.r.run.profile == m::ProfileError::sketch_arc && b.tree.statements[b.r.run.stmt].keyword == "profile" &&
              m::build_message(b.tree, b.r) == "op \"body\": profile: sketch_arc");
  }
  {  // A bow tie closed by an arc: the lines a b and c d cross, which the outline's ring refuses.
    const Built b = build(part("  op sketch \"x\" {\n    point a(0, 0)\n    point b(40, 20)\n    point c(40, 0)\n"
                               "    point d(0, 20)\n    point n(0, 10)\n"
                               "    line a b\n    line b c\n    line c d\n    arc d a n\n"
                               "    fix a\n    fix b\n    fix c\n    fix d\n    fix n\n  }\n" +
                               extrude("XY", "sketch(x)")));
    CAD_CHECK(b.parsed && b.r.error == m::BuildError::op && b.r.op == 1u && b.r.run.error == m::RunError::op &&
              b.r.run.op_error == static_cast<std::uint8_t>(cad::ops::ExtrudeError::ring) &&
              b.tree.statements[b.r.run.stmt].keyword == "op" && b.r.state.body.faces.empty());
  }
}

CAD_TEST(lines_only_is_still_a_polygon) {
  const char* const tri = "  op sketch \"t\" {\n    point a(0, 0)\n    point b(30, 0)\n    point c(0, 20)\n"
                          "    line a b\n    line b c\n    line c a\n    fix a\n    fix b\n    fix c\n  }\n";
  const Built sk = build(part(std::string(tri) + extrude("XY", "sketch(t)")));
  const Built in = build(part(extrude("XY", "polygon((0, 0), (30, 0), (0, 20))")));
  CAD_REQUIRE(ok(sk) && ok(in));
  CAD_CHECK(sk.r.state.names == in.r.state.names && std::fabs(volume(sk) - 3000.0) < 1e-6);
  // corner_radius still rounds a sketch of lines, as for a polygon.
  const Built r = build(part(std::string(tri) + extrude("XY", "sketch(t)", "    corner_radius 2\n")));
  CAD_CHECK(ok(r));
}
