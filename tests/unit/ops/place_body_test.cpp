// place_body_test.cpp — acceptance tests for T-358: a body moved by a rigid transform
// (cad/ops/place_body.hpp: placed_body; SPEC §6, D-046).
//
// - every vertex point and every surface and curve frame is moved; a direction is turned but
//   not shifted; radii, tolerances, topology and edge parameters are untouched;
// - the identity changes nothing; a translation moves points by exactly that vector;
// - a built part moved: the same volume, and its faces where the transform puts them;
// - the argument is not changed.
#include "cad/ops/place_body.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <numbers>
#include <string>
#include <vector>

#include "cad/geom/circle.hpp"
#include "cad/geom/cone.hpp"
#include "cad/geom/cylinder.hpp"
#include "cad/geom/ellipse.hpp"
#include "cad/geom/line.hpp"
#include "cad/geom/plane.hpp"
#include "cad/geom/sphere.hpp"
#include "cad/geom/torus.hpp"
#include "cad/lang/ast.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/math/transform.hpp"
#include "cad/math/vec3.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/mesh/part_mesh.hpp"
#include "cad/model/build.hpp"
#include "cad/topo/body.hpp"

namespace g = cad::geom;
namespace l = cad::lang;
namespace m = cad::math;
namespace t = cad::topo;
using m::Point3;
using m::Vec3;

namespace {

bool same(Vec3 a, Vec3 b) { return a.x == b.x && a.y == b.y && a.z == b.z; }
bool same(Point3 a, Point3 b) { return a.x == b.x && a.y == b.y && a.z == b.z; }
bool same(const g::Plane& a, const g::Plane& b) {
  return same(a.origin, b.origin) && same(a.x_dir, b.x_dir) && same(a.y_dir, b.y_dir) && same(a.normal, b.normal);
}

// A frame with nothing at a default: origin (1, 2, 3) + shift, x = +Y, y = +Z, normal = +X.
g::Plane frame(double shift) {
  g::Plane p;
  p.origin = Point3{1.0 + shift, 2.0, 3.0};
  p.x_dir = Vec3{0.0, 1.0, 0.0};
  p.y_dir = Vec3{0.0, 0.0, 1.0};
  p.normal = Vec3{1.0, 0.0, 0.0};
  return p;
}

// One record of every geometry kind and two vertices, with no topology: placed_body moves geometry
// whether or not a face or an edge refers to it.
t::Body loose() {
  t::Body b;
  b.tol = 1e-6;
  t::Vertex v;
  v.point = Point3{1.0, 2.0, 3.0};
  v.tol = 0.25;
  b.vertices.push_back(v);
  v.point = Point3{-4.0, 5.0, 6.0};
  v.alive = false;
  b.vertices.push_back(v);
  t::add_surface(b, frame(10.0));
  t::add_surface(b, g::Cylinder{frame(20.0), 7.0});
  t::add_surface(b, g::Cone{frame(30.0), 8.0, 0.5});
  t::add_surface(b, g::Sphere{frame(40.0), 9.0});
  t::add_surface(b, g::Torus{frame(50.0), 11.0, 2.0});
  t::add_curve(b, g::Line{Point3{60.0, 2.0, 3.0}, Vec3{0.0, 1.0, 0.0}});
  t::add_curve(b, g::Circle{frame(70.0), 12.0});
  t::add_curve(b, g::Ellipse{frame(80.0), 13.0, 4.0});
  return b;
}

// A quarter turn about Z with exact entries (x -> y, y -> -x), then a shift by (100, 200, 300).
m::Transform quarter() {
  m::Transform tr;
  tr.linear = m::Mat3{};
  tr.linear.m[0][1] = -1.0;
  tr.linear.m[1][0] = 1.0;
  tr.linear.m[2][2] = 1.0;
  tr.translation = Vec3{100.0, 200.0, 300.0};
  return tr;
}

// What quarter() makes of frame(shift).
g::Plane turned(double shift) {
  g::Plane p;
  p.origin = Point3{-2.0 + 100.0, 1.0 + shift + 200.0, 3.0 + 300.0};
  p.x_dir = Vec3{-1.0, 0.0, 0.0};
  p.y_dir = Vec3{0.0, 0.0, 1.0};
  p.normal = Vec3{0.0, 1.0, 0.0};
  return p;
}

t::Body built(const std::string& src) {
  l::SyntaxTree tree;
  std::vector<l::Diagnostic> d;
  CAD_REQUIRE(l::parse_file(l::tokenize(src), tree, d));
  cad::model::BuildResult r = cad::model::build_part(tree, tree.root, 1e-6);
  CAD_REQUIRE(r.error == cad::model::BuildError::none);
  return r.state.body;
}

}  // namespace

CAD_TEST(every_kind_of_geometry_is_moved) {
  const t::Body b = loose();
  const t::Body p = cad::ops::placed_body(b, quarter());
  CAD_REQUIRE(p.vertices.size() == 2 && p.planes.size() == 1 && p.cylinders.size() == 1 &&
              p.cones.size() == 1 && p.spheres.size() == 1 && p.tori.size() == 1 && p.lines.size() == 1 &&
              p.circles.size() == 1 && p.ellipses.size() == 1);
  CAD_CHECK(same(p.vertices[0].point, Point3{98.0, 201.0, 303.0}));
  // A dead vertex is moved too: nothing is skipped by its flags.
  CAD_CHECK(same(p.vertices[1].point, Point3{95.0, 196.0, 306.0}));
  CAD_CHECK(same(p.planes[0], turned(10.0)));
  CAD_CHECK(same(p.cylinders[0].frame, turned(20.0)));
  CAD_CHECK(same(p.cones[0].frame, turned(30.0)));
  CAD_CHECK(same(p.spheres[0].frame, turned(40.0)));
  CAD_CHECK(same(p.tori[0].frame, turned(50.0)));
  CAD_CHECK(same(p.circles[0].frame, turned(70.0)));
  CAD_CHECK(same(p.ellipses[0].frame, turned(80.0)));
  // A line: its origin is a point, its direction is turned and not shifted.
  CAD_CHECK(same(p.lines[0].origin, Point3{98.0, 260.0, 303.0}));
  CAD_CHECK(same(p.lines[0].dir, Vec3{-1.0, 0.0, 0.0}));
}

CAD_TEST(sizes_flags_and_tolerances_stay) {
  const t::Body b = loose();
  const t::Body p = cad::ops::placed_body(b, quarter());
  CAD_CHECK(p.tol == 1e-6);
  CAD_CHECK(p.vertices[0].tol == 0.25 && p.vertices[0].alive && !p.vertices[1].alive);
  CAD_CHECK(p.cylinders[0].radius == 7.0);
  CAD_CHECK(p.cones[0].radius == 8.0 && p.cones[0].half_angle == 0.5);
  CAD_CHECK(p.spheres[0].radius == 9.0);
  CAD_CHECK(p.tori[0].major == 11.0 && p.tori[0].minor == 2.0);
  CAD_CHECK(p.circles[0].radius == 12.0);
  CAD_CHECK(p.ellipses[0].major == 13.0 && p.ellipses[0].minor == 4.0);
  // The argument is untouched.
  CAD_CHECK(same(b.vertices[0].point, Point3{1.0, 2.0, 3.0}) && same(b.planes[0], frame(10.0)) &&
            same(b.lines[0].origin, Point3{60.0, 2.0, 3.0}));
}

CAD_TEST(identity_and_translation) {
  const t::Body b = loose();
  const t::Body i = cad::ops::placed_body(b, m::Transform{});
  CAD_CHECK(same(i.vertices[0].point, b.vertices[0].point) && same(i.planes[0], b.planes[0]) &&
            same(i.tori[0].frame, b.tori[0].frame) && same(i.lines[0].dir, b.lines[0].dir) &&
            same(i.lines[0].origin, b.lines[0].origin) && same(i.ellipses[0].frame, b.ellipses[0].frame));
  // A translation moves origins and leaves every direction exactly as it was.
  const t::Body s = cad::ops::placed_body(b, m::translation(Vec3{0.5, -0.25, 8.0}));
  CAD_CHECK(same(s.vertices[0].point, Point3{1.5, 1.75, 11.0}));
  CAD_CHECK(same(s.cylinders[0].frame.origin, Point3{21.5, 1.75, 11.0}));
  CAD_CHECK(same(s.cylinders[0].frame.x_dir, Vec3{0.0, 1.0, 0.0}) &&
            same(s.cylinders[0].frame.y_dir, Vec3{0.0, 0.0, 1.0}) &&
            same(s.cylinders[0].frame.normal, Vec3{1.0, 0.0, 0.0}));
  CAD_CHECK(same(s.lines[0].origin, Point3{60.5, 1.75, 11.0}) && same(s.lines[0].dir, Vec3{0.0, 1.0, 0.0}));
}

CAD_TEST(a_built_part_moved) {
  // A block 100 x 60 x 20 with a hole of diameter 6, 10 deep, at (50, 30).
  const t::Body b =
      built("part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n"
            "  setup top { access +Z }\n  op hole \"m\" {\n    setup top\n    type drilled\n"
            "    diameter 6\n    depth 10\n"
            "    pattern grid(origin: (50, 30), pitch: (1, 1), count: (1, 1))\n  }\n}\n");
  const m::Transform tr = m::compose(m::translation(Vec3{10.0, -20.0, 30.0}),
                                     m::rotation(Vec3{1.0 / 3.0, 2.0 / 3.0, 2.0 / 3.0}, 0.7));
  const t::Body p = cad::ops::placed_body(b, tr);
  // The topology is the same record for record.
  CAD_REQUIRE(p.faces.size() == b.faces.size() && p.edges.size() == b.edges.size() &&
              p.coedges.size() == b.coedges.size() && p.loops.size() == b.loops.size() &&
              p.vertices.size() == b.vertices.size());
  for (std::size_t i = 0; i < b.faces.size(); ++i) {
    CAD_CHECK(p.faces[i].alive == b.faces[i].alive && p.faces[i].reversed == b.faces[i].reversed &&
              p.faces[i].surface.kind == b.faces[i].surface.kind &&
              p.faces[i].surface.index == b.faces[i].surface.index);
  }
  for (std::size_t i = 0; i < b.edges.size(); ++i) {
    CAD_CHECK(p.edges[i].t0 == b.edges[i].t0 && p.edges[i].t1 == b.edges[i].t1);
  }
  // Every vertex is where the transform puts it, to rounding.
  for (std::size_t i = 0; i < b.vertices.size(); ++i) {
    const Point3 want = m::apply(tr, b.vertices[i].point);
    CAD_CHECK(same(p.vertices[i].point, want));
  }
  // The solid is the same solid: it still meshes, with the same volume.
  const cad::mesh::PartMesh m0 = cad::mesh::part_mesh(b);
  const cad::mesh::PartMesh m1 = cad::mesh::part_mesh(p);
  CAD_REQUIRE(m0.ok && m1.ok);
  const double v0 = cad::mesh::mesh_volume(m0.mesh);
  const double v1 = cad::mesh::mesh_volume(m1.mesh);
  CAD_CHECK(v0 > 119000.0 && std::fabs(v1 - v0) < 1e-6 * v0);
  CAD_CHECK(m1.mesh.tris.size() == m0.mesh.tris.size());
}
