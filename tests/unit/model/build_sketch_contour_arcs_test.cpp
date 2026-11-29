// build_sketch_contour_arcs_test.cpp — acceptance tests for T-399: `op contour` with
// `profile sketch(<name>)` whose loop holds an arc leaves the prism over the sketch's outline
// (cad/model/profile_shape.hpp, profile_solid.hpp; D-056 point 4).
//
// - read_profile_shape gives kind outline with the outline's edges for such a sketch, polygon for a
//   sketch of lines only, and sketch_arc at the profile when corner_radius is given;
// - profile_solid builds the outline with extrude_outline's roles;
// - a contour of a slot drawn with arcs leaves the same solid as the contour of the inline slot of
//   that size; its faces are the block's two caps and wall[k] along the sketch's loop, a plane under a
//   line and a cylinder under an arc;
// - corner_radius with such a profile is refused at the profile as sketch_arc.
#include "cad/model/build.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/geom/cylinder.hpp"
#include "cad/geom/outline_ring.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/mesh/part_mesh.hpp"
#include "cad/model/build_report.hpp"
#include "cad/model/op_list.hpp"
#include "cad/model/params.hpp"
#include "cad/model/units.hpp"
#include "cad/model/profile.hpp"
#include "cad/model/profile_shape.hpp"
#include "cad/model/profile_solid.hpp"
#include "cad/model/run_ops.hpp"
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

std::string contour(std::string_view profile, std::string_view more = "") {
  return "  op contour \"c\" {\n    setup top\n    profile " + std::string(profile) + "\n" + std::string(more) + "  }\n";
}

// The slot of build_sketch_extrude_arcs_test.cpp: it solves to the slot of center (31, 20) and size
// 60 x 20, e1 the line y = 10, e2 the arc about (51, 20), e3 the line y = 30, e4 the arc about (11, 20).
const char* const kSlot =
    "  op sketch \"s\" {\n    point a(11, 10)\n    point b(49, 11)\n    point c(51, 29)\n    point d(9, 31)\n"
    "    point m(53, 19)\n    point n(8, 21)\n"
    "    line a b\n    arc b c m\n    line c d\n    arc d a n\n"
    "    fix a\n    horizontal e1\n    distance e1 40\n    radius e2 10\n"
    "    tangent e1 e2\n    tangent e2 e3\n    tangent e3 e4\n    tangent e4 e1\n    horizontal e3\n  }\n";

const char* const kTriangle = "  op sketch \"t\" {\n    point a(10, 10)\n    point b(40, 10)\n    point c(10, 40)\n"
                              "    line a b\n    line b c\n    line c a\n    fix a\n    fix b\n    fix c\n  }\n";

// A part with `units mm` and `ops`; read_profile_shape is run on the op named "c".
struct Read {
  l::SyntaxTree tree;
  m::ProfileShape s;
  bool read = false;
};

Read read(const std::string& ops) {
  Read out;
  std::vector<l::Diagnostic> d;
  const std::string src = "part \"e\" {\n  units mm\n" + ops + "}\n";
  if (!l::parse_file(l::tokenize(src), out.tree, d) || out.tree.statements.empty()) return out;
  const m::OpsResult os = m::collect_ops(out.tree, out.tree.root);
  const m::ParamsResult p = m::collect_params(out.tree, out.tree.root);
  const m::FileUnits u = m::file_units(out.tree, out.tree.root);
  if (os.error != m::OpsError::none || p.error != m::ParamError::none || u.error != m::UnitsError::none) return out;
  m::OpContext ctx;
  ctx.tree = &out.tree;
  ctx.params = std::span<const m::Param>(p.params.data(), p.params.size());
  ctx.file_factor = u.factor;
  ctx.tol = 1e-6;
  for (const m::OpRecord& op : os.ops) {
    if (op.name != "c") continue;
    out.s = m::read_profile_shape(ctx, op);
    out.read = true;
  }
  return out;
}

const t::Face* face(const Built& b, const std::string& name) {
  for (std::size_t f = 0; f < b.r.state.names.size(); ++f)
    if (b.r.state.names[f] == name) return &b.r.state.body.faces[f];
  return nullptr;
}

bool cylinder_about(const Built& b, const std::string& name, Point3 p, double r) {
  const t::Face* f = face(b, name);
  if (f == nullptr || f->surface.kind != t::SurfaceKind::cylinder) return false;
  const cad::geom::Cylinder& c = b.r.state.body.cylinders[f->surface.index];
  const Vec3 d = p - c.frame.origin;
  const Vec3 across = d - c.frame.normal * cad::math::dot(d, c.frame.normal);
  return std::fabs(c.radius - r) < 1e-6 && cad::math::length(across) < 1e-6;
}

bool is_plane(const Built& b, const std::string& name) {
  const t::Face* f = face(b, name);
  return f != nullptr && f->surface.kind == t::SurfaceKind::plane;
}

}  // namespace

CAD_TEST(the_shape_read) {
  {  // A sketch with arcs: kind outline, the loop's four edges, nothing else set.
    const Read x = read(std::string(kSlot) + contour("sketch(s)"));
    CAD_REQUIRE(x.read);
    const m::ProfileShape& s = x.s;
    CAD_REQUIRE(s.run.error == m::RunError::none);
    CAD_CHECK(s.kind == m::ProfileKind::outline && s.edges.size() == 4u && s.points.empty());
    CAD_REQUIRE(s.edges.size() == 4u);
    CAD_CHECK(!s.edges[0].arc && s.edges[1].arc && !s.edges[2].arc && s.edges[3].arc);
    CAD_CHECK(std::fabs(s.edges[1].center.x - 51.0) < 1e-6 && std::fabs(s.edges[1].center.y - 20.0) < 1e-6);
    CAD_CHECK(s.edges[1].ccw && s.edges[3].ccw);
    CAD_CHECK(std::fabs(s.radius) <= 0.0);
    // profile_solid builds it with extrude_outline's roles.
    const m::ProfileSolid ps = m::profile_solid(s, 2, 0.0, 20.0, 1e-6);
    CAD_REQUIRE(ps.error == cad::ops::ExtrudeError::none);
    CAD_CHECK(ps.roles == Names({"end", "start", "side[1]", "side[2]", "side[3]", "side[4]"}));
    CAD_CHECK(ps.body.faces.size() == 6u && ps.body.cylinders.size() == 2u);
    // A height the outline's builder refuses comes back as its error with nothing built.
    const m::ProfileSolid bad = m::profile_solid(s, 2, 0.0, 0.0, 1e-6);
    CAD_CHECK(bad.error == cad::ops::ExtrudeError::bad_height && bad.body.faces.empty() && bad.roles.empty());
  }
  {  // corner_radius with arcs: sketch_arc at the profile statement, the sketch's name as the node.
    const Read x = read(std::string(kSlot) + contour("sketch(s)", "    corner_radius 2\n"));
    CAD_REQUIRE(x.read);
    const m::ProfileShape& s = x.s;
    CAD_CHECK(s.run.error == m::RunError::profile && s.run.profile == m::ProfileError::sketch_arc &&
              x.tree.statements[s.run.stmt].keyword == "profile" && s.edges.empty() && s.kind == m::ProfileKind::rect);
    CAD_CHECK(x.tree.exprs[s.run.expr].kind == l::ExprKind::Name && x.tree.exprs[s.run.expr].text == "s");
  }
  {  // A sketch of lines only is still a polygon, rounded with corner_radius.
    const Read x = read(std::string(kTriangle) + contour("sketch(t)"));
    CAD_REQUIRE(x.read);
    CAD_CHECK(x.s.run.error == m::RunError::none && x.s.kind == m::ProfileKind::polygon && x.s.points.size() == 3u &&
              x.s.edges.empty());
    const Read y = read(std::string(kTriangle) + contour("sketch(t)", "    corner_radius 2\n"));
    CAD_REQUIRE(y.read);
    CAD_CHECK(y.s.run.error == m::RunError::none && y.s.kind == m::ProfileKind::rounded_polygon);
  }
}

CAD_TEST(a_contour_of_a_slot_sketch) {
  const Built sk = build(block(std::string(kSlot) + contour("sketch(s)")));
  CAD_REQUIRE(ok(sk));
  const Built in = build(block(contour("slot(center: (31, 20), size: (60, 20))")));
  CAD_REQUIRE(ok(in));
  CAD_CHECK(std::fabs(volume(sk) - volume(in)) < 1e-3 && volume(sk) > 0.0);
  CAD_CHECK(sk.r.state.body.faces.size() == 6u && sk.r.state.body.cylinders.size() == 2u);
  // The block's two caps keep their names; the walls are numbered along the sketch's loop.
  Names want = {"c.wall[1]", "c.wall[2]", "c.wall[3]", "c.wall[4]"};
  for (const std::string& n : want) CAD_CHECK(face(sk, n) != nullptr);
  CAD_CHECK(face(sk, "stock.top") != nullptr && face(sk, "stock.bottom") != nullptr);
  CAD_CHECK(is_plane(sk, "c.wall[1]") && is_plane(sk, "c.wall[3]"));
  CAD_CHECK(cylinder_about(sk, "c.wall[2]", Point3{51.0, 20.0, 10.0}, 10.0));
  CAD_CHECK(cylinder_about(sk, "c.wall[4]", Point3{11.0, 20.0, 10.0}, 10.0));
}

CAD_TEST(refused) {
  const Built b = build(block(std::string(kSlot) + contour("sketch(s)", "    corner_radius 2\n")));
  CAD_CHECK(b.parsed && b.r.error == m::BuildError::op && b.r.op == 1u && b.r.run.error == m::RunError::profile &&
            b.r.run.profile == m::ProfileError::sketch_arc && b.tree.statements[b.r.run.stmt].keyword == "profile" &&
            m::build_message(b.tree, b.r) == "op \"c\": profile: sketch_arc");
}
