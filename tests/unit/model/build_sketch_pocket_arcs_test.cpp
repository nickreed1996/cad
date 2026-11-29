// build_sketch_pocket_arcs_test.cpp — acceptance tests for T-401: `op pocket` with
// `profile sketch(<name>)` whose loop holds an arc cuts the outline with outline_pocket
// (cad/model/run_pocket.hpp; D-056 point 5).
//
// - a slot drawn with arcs, tangents and a radius cuts the same pocket as the inline `slot(...)` of
//   the same size: same volume; its walls are wall[k] along the sketch's loop, a plane under each line
//   and a cylinder under each arc, after the floor; the old faces keep their names;
// - a D shape (a line and an arc) cuts;
// - an arc that turns into the pocket is the recess's clockwise_arc at the op;
// - corner_radius with such a profile is refused at the profile as sketch_arc;
// - a sketch of lines only is still cut as a polygon.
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
#include "cad/ops/recess_op.hpp"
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

// A block 100 x 60 x 20 with setup top.
std::string block(std::string_view rest) {
  return "part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n  setup top { access +Z }\n" +
         std::string(rest) + "}\n";
}

std::string pocket(std::string_view profile, std::string_view more = "") {
  return "  op pocket \"win\" {\n    setup top\n    profile " + std::string(profile) + "\n    depth 5\n" + std::string(more) +
         "  }\n";
}

// The slot of build_sketch_arcs_test.cpp: it solves to the slot of center (31, 20) and size 60 x 20,
// e1 the line y = 10, e2 the arc about (51, 20), e3 the line y = 30, e4 the arc about (11, 20).
const char* const kSlot =
    "  op sketch \"s\" {\n    point a(11, 10)\n    point b(49, 11)\n    point c(51, 29)\n    point d(9, 31)\n"
    "    point m(53, 19)\n    point n(8, 21)\n"
    "    line a b\n    arc b c m\n    line c d\n    arc d a n\n"
    "    fix a\n    horizontal e1\n    distance e1 40\n    radius e2 10\n"
    "    tangent e1 e2\n    tangent e2 e3\n    tangent e3 e4\n    tangent e4 e1\n    horizontal e3\n  }\n";

const t::Face* face(const Built& b, const std::string& name) {
  for (std::size_t f = 0; f < b.r.state.names.size(); ++f)
    if (b.r.state.names[f] == name) return &b.r.state.body.faces[f];
  return nullptr;
}

bool plane_through(const Built& b, const std::string& name, Point3 p, Vec3 n) {
  const t::Face* f = face(b, name);
  if (f == nullptr || f->surface.kind != t::SurfaceKind::plane) return false;
  const cad::geom::Plane& pl = b.r.state.body.planes[f->surface.index];
  return std::fabs(cad::math::dot(p - pl.origin, pl.normal)) < 1e-6 &&
         std::fabs(std::fabs(cad::math::dot(pl.normal, n)) - 1.0) < 1e-9;
}

bool cylinder_about(const Built& b, const std::string& name, Point3 p, double r) {
  const t::Face* f = face(b, name);
  if (f == nullptr || f->surface.kind != t::SurfaceKind::cylinder) return false;
  const cad::geom::Cylinder& c = b.r.state.body.cylinders[f->surface.index];
  const Vec3 d = p - c.frame.origin;
  const Vec3 across = d - c.frame.normal * cad::math::dot(d, c.frame.normal);
  return std::fabs(c.radius - r) < 1e-6 && cad::math::length(across) < 1e-6;
}

}  // namespace

CAD_TEST(a_slot_pocket_from_a_sketch) {
  const Built sk = build(block(std::string(kSlot) + pocket("sketch(s)")));
  CAD_REQUIRE(ok(sk));
  const Built in = build(block(pocket("slot(center: (31, 20), size: (60, 20))")));
  CAD_REQUIRE(ok(in));
  CAD_CHECK(std::fabs(volume(sk) - volume(in)) < 1e-3);
  const double exact = 120000.0 - (40.0 * 20.0 + kPi * 100.0) * 5.0;
  CAD_CHECK(volume(sk) >= exact && volume(sk) < exact + 0.01 * (120000.0 - exact));
  // The block's six faces keep their names; the pocket's faces come after them, the floor first.
  const Names& n = sk.r.state.names;
  CAD_REQUIRE(n.size() == 11u);
  CAD_CHECK(Names(n.begin(), n.begin() + 6) == Names(in.r.state.names.begin(), in.r.state.names.begin() + 6));
  CAD_CHECK(Names(n.begin() + 6, n.end()) ==
            Names({"win.floor", "win.wall[1]", "win.wall[2]", "win.wall[3]", "win.wall[4]"}));
  CAD_CHECK(plane_through(sk, "win.floor", Point3{31.0, 20.0, 15.0}, Vec3{0.0, 0.0, 1.0}));
  CAD_CHECK(plane_through(sk, "win.wall[1]", Point3{31.0, 10.0, 18.0}, Vec3{0.0, 1.0, 0.0}));
  CAD_CHECK(cylinder_about(sk, "win.wall[2]", Point3{51.0, 20.0, 18.0}, 10.0));
  CAD_CHECK(plane_through(sk, "win.wall[3]", Point3{31.0, 30.0, 18.0}, Vec3{0.0, 1.0, 0.0}));
  CAD_CHECK(cylinder_about(sk, "win.wall[4]", Point3{11.0, 20.0, 18.0}, 10.0));
}

CAD_TEST(a_d_shape) {
  const Built b = build(block("  op sketch \"d\" {\n    point a(20, 20)\n    point b(60, 20)\n    point m(40, 20)\n"
                              "    line a b\n    arc b a m\n    fix a\n    fix b\n    fix m\n  }\n" +
                              pocket("sketch(d)")));
  CAD_REQUIRE(ok(b));
  const Names& n = b.r.state.names;
  CAD_REQUIRE(n.size() == 9u);
  CAD_CHECK(Names(n.begin() + 6, n.end()) == Names({"win.floor", "win.wall[1]", "win.wall[2]"}));
  CAD_CHECK(plane_through(b, "win.wall[1]", Point3{40.0, 20.0, 18.0}, Vec3{0.0, 1.0, 0.0}));
  CAD_CHECK(cylinder_about(b, "win.wall[2]", Point3{40.0, 20.0, 18.0}, 20.0));
  const double exact = 120000.0 - 200.0 * kPi * 5.0;
  CAD_CHECK(volume(b) >= exact && volume(b) < exact + 0.01 * (120000.0 - exact));
}

CAD_TEST(refused) {
  {  // A bump into the pocket: the arc e5 is written from e to d, so the loop passes it clockwise.
    const Built b = build(block("  op sketch \"k\" {\n    point a(20, 10)\n    point b(70, 10)\n    point c(70, 40)\n"
                                "    point d(50, 40)\n    point e(30, 40)\n    point f(20, 40)\n    point m(40, 40)\n"
                                "    line a b\n    line b c\n    line c d\n    arc e d m\n    line e f\n    line f a\n"
                                "    fix a\n    fix b\n    fix c\n    fix d\n    fix e\n    fix f\n    fix m\n  }\n" +
                                pocket("sketch(k)")));
    CAD_CHECK(b.parsed && b.r.error == m::BuildError::op && b.r.op == 1u && b.r.run.error == m::RunError::recess &&
              b.r.run.op_error == static_cast<std::uint8_t>(cad::ops::RecessOpError::clockwise_arc) &&
              b.tree.statements[b.r.run.stmt].keyword == "op");
  }
  {  // corner_radius has nothing it can round between a line and an arc yet.
    const Built b = build(block(std::string(kSlot) + pocket("sketch(s)", "    corner_radius 2\n")));
    CAD_CHECK(b.parsed && b.r.error == m::BuildError::op && b.r.op == 1u && b.r.run.error == m::RunError::profile &&
              b.r.run.profile == m::ProfileError::sketch_arc && b.tree.statements[b.r.run.stmt].keyword == "profile" &&
              m::build_message(b.tree, b.r) == "op \"win\": profile: sketch_arc");
  }
}

CAD_TEST(lines_only_is_still_a_polygon) {
  const char* const tri = "  op sketch \"t\" {\n    point a(10, 10)\n    point b(40, 10)\n    point c(10, 40)\n"
                          "    line a b\n    line b c\n    line c a\n    fix a\n    fix b\n    fix c\n  }\n";
  const Built sk = build(block(std::string(tri) + pocket("sketch(t)")));
  const Built in = build(block(pocket("polygon((10, 10), (40, 10), (10, 40))")));
  CAD_REQUIRE(ok(sk) && ok(in));
  CAD_CHECK(sk.r.state.names == in.r.state.names && std::fabs(volume(sk) - volume(in)) < 1e-6);
}
