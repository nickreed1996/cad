// cylinder_solid_test.cpp — acceptance tests for T-261: make_cylinder_solid
// (cad/ops/cylinder_solid.hpp), a solid cylinder standing on a circle in a plane, built with the
// Euler operators: 2 vertices, 3 edges, 3 faces.
//
// - on the XY plane: the counts, which entity is which (face 0 the wall, 1 the start, 2 the end;
//   edge 0 the start circle, 1 the seam, 2 the end circle), where the two vertices are, the
//   surfaces and curves, nothing reversed, valid topology and geometry, a closed mesh whose volume
//   tends to pi r^2 h from below;
// - on another plane (facing +X, frame origin away from the world origin);
// - errors, in order: tolerance, center, radius, height; the body is empty on failure.
#include "cad/ops/cylinder_solid.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstdint>
#include <limits>

#include "cad/geom/circle.hpp"
#include "cad/geom/cylinder.hpp"
#include "cad/geom/line.hpp"
#include "cad/geom/plane.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/mesh/curved_mesh.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"

namespace g = cad::geom;
namespace o = cad::ops;
namespace t = cad::topo;
using cad::math::Point3;
using cad::math::Vec3;

namespace {

constexpr double kTol = 1e-6;
constexpr double kPi = 3.14159265358979323846;

bool near(double a, double b) { return std::fabs(a - b) < 1e-12; }
bool near(Point3 a, double x, double y, double z) { return near(a.x, x) && near(a.y, y) && near(a.z, z); }
bool near(Vec3 a, double x, double y, double z) { return near(a.x, x) && near(a.y, y) && near(a.z, z); }

double volume(const t::Body& b, std::uint32_t per_turn) {
  const cad::mesh::CurvedMesh cm = cad::mesh::mesh_body(b, per_turn);
  if (cm.error != cad::mesh::CurvedMeshError::none || !cad::mesh::is_closed_oriented(cm.mesh)) return -1.0;
  return cad::mesh::mesh_volume(cm.mesh);
}

// What holds for every cylinder solid of radius r and height h.
bool sound(const o::CylinderSolidBuild& c, double r, double h) {
  if (c.error != o::CylinderSolidError::none) return false;
  const t::Body& b = c.body;
  if (b.vertices.size() != 2u || b.edges.size() != 3u || b.faces.size() != 3u || b.loops.size() != 3u) return false;
  if (b.cylinders.size() != 1u || b.planes.size() != 2u || b.circles.size() != 2u || b.lines.size() != 1u) return false;
  if (b.faces[0].surface.kind != t::SurfaceKind::cylinder || b.faces[1].surface.kind != t::SurfaceKind::plane ||
      b.faces[2].surface.kind != t::SurfaceKind::plane)
    return false;
  if (b.edges[0].curve.kind != t::CurveKind::circle || b.edges[1].curve.kind != t::CurveKind::line ||
      b.edges[2].curve.kind != t::CurveKind::circle)
    return false;
  for (const t::Face& f : b.faces)
    if (f.reversed || !f.alive) return false;
  if (std::fabs(b.tol - kTol) > 0.0) return false;
  if (!t::check_topology(b).empty() || !t::check_geometry(b).empty()) return false;
  const double exact = kPi * r * r * h;
  const double coarse = volume(b, 16), fine = volume(b, 512);
  return coarse > 0.0 && coarse < fine && fine < exact && exact - fine < 1e-4 * exact;
}

}  // namespace

CAD_TEST(on_the_xy_plane) {
  const o::CylinderSolidBuild c = o::make_cylinder_solid(g::Plane{}, 50.0, 30.0, 5.0, 20.0, kTol);
  CAD_REQUIRE(sound(c, 5.0, 20.0));
  const t::Body& b = c.body;
  // Vertex 0 is the point of the start circle at angle 0, vertex 1 the point above it.
  CAD_CHECK(near(b.vertices[0].point, 55.0, 30.0, 0.0) && near(b.vertices[1].point, 55.0, 30.0, 20.0));
  // The wall: a cylinder about the axis through the center, in the base's frame.
  const g::Cylinder& wall = b.cylinders[b.faces[0].surface.index];
  CAD_CHECK(near(wall.frame.origin, 50.0, 30.0, 0.0) && near(wall.frame.normal, 0.0, 0.0, 1.0) && near(wall.radius, 5.0));
  CAD_CHECK(near(wall.frame.x_dir, 1.0, 0.0, 0.0) && near(wall.frame.y_dir, 0.0, 1.0, 0.0));
  // The start faces down, the end faces up at the height.
  const g::Plane& start = b.planes[b.faces[1].surface.index];
  const g::Plane& end = b.planes[b.faces[2].surface.index];
  CAD_CHECK(near(start.origin, 0.0, 0.0, 0.0) && near(start.normal, 0.0, 0.0, -1.0));
  CAD_CHECK(near(start.x_dir, 1.0, 0.0, 0.0) && near(start.y_dir, 0.0, -1.0, 0.0));
  CAD_CHECK(near(end.origin, 0.0, 0.0, 20.0) && near(end.normal, 0.0, 0.0, 1.0));
  CAD_CHECK(near(end.x_dir, 1.0, 0.0, 0.0) && near(end.y_dir, 0.0, 1.0, 0.0));
  // Edge 0: the start circle, once round from vertex 0, anticlockwise seen from +Z.
  const t::Edge& e0 = b.edges[0];
  const g::Circle& c0 = b.circles[e0.curve.index];
  CAD_CHECK(e0.v0.index == 0u && e0.v1.index == 0u && near(e0.t0, 0.0) && near(e0.t1, 2.0 * kPi));
  CAD_CHECK(near(c0.frame.origin, 50.0, 30.0, 0.0) && near(c0.frame.normal, 0.0, 0.0, 1.0) && near(c0.radius, 5.0));
  CAD_CHECK(near(c0.frame.x_dir, 1.0, 0.0, 0.0) && near(c0.frame.y_dir, 0.0, 1.0, 0.0));
  // Edge 1: the seam, a line up from vertex 0 to vertex 1.
  const t::Edge& e1 = b.edges[1];
  CAD_CHECK(e1.v0.index == 0u && e1.v1.index == 1u && near(e1.t0, 0.0) && near(e1.t1, 20.0));
  const g::Line& seam = b.lines[e1.curve.index];
  CAD_CHECK(near(seam.origin, 55.0, 30.0, 0.0) && near(seam.dir, 0.0, 0.0, 1.0));
  // Edge 2: the end circle, once round from vertex 1, the other way (its frame is flipped).
  const t::Edge& e2 = b.edges[2];
  const g::Circle& c2 = b.circles[e2.curve.index];
  CAD_CHECK(e2.v0.index == 1u && e2.v1.index == 1u && near(e2.t0, 0.0) && near(e2.t1, 2.0 * kPi));
  CAD_CHECK(near(c2.frame.origin, 50.0, 30.0, 20.0) && near(c2.frame.normal, 0.0, 0.0, -1.0) && near(c2.radius, 5.0));
  CAD_CHECK(near(c2.frame.x_dir, 1.0, 0.0, 0.0) && near(c2.frame.y_dir, 0.0, -1.0, 0.0));
  // The volume at a known refinement: an inscribed 512-gon.
  const double poly = 0.5 * 512.0 * 25.0 * std::sin(2.0 * kPi / 512.0) * 20.0;
  CAD_CHECK(std::fabs(volume(b, 512) - poly) < 1e-6);
}

CAD_TEST(sizes) {
  CAD_CHECK(sound(o::make_cylinder_solid(g::Plane{}, 0.0, 0.0, 0.5, 100.0, kTol), 0.5, 100.0));
  CAD_CHECK(sound(o::make_cylinder_solid(g::Plane{}, -40.0, 7.0, 60.0, 1.5, kTol), 60.0, 1.5));
}

CAD_TEST(on_another_plane) {
  // Facing +X: the circle's u runs along world Y from y = 100, its v along world Z from z = -40.
  const g::Plane base{Point3{5.0, 100.0, -40.0}, Vec3{0.0, 1.0, 0.0}, Vec3{0.0, 0.0, 1.0}, Vec3{1.0, 0.0, 0.0}};
  const o::CylinderSolidBuild c = o::make_cylinder_solid(base, 10.0, 20.0, 4.0, 7.0, kTol);
  CAD_REQUIRE(sound(c, 4.0, 7.0));
  const t::Body& b = c.body;
  CAD_CHECK(near(b.vertices[0].point, 5.0, 114.0, -20.0) && near(b.vertices[1].point, 12.0, 114.0, -20.0));
  const g::Cylinder& wall = b.cylinders[b.faces[0].surface.index];
  CAD_CHECK(near(wall.frame.origin, 5.0, 110.0, -20.0) && near(wall.frame.normal, 1.0, 0.0, 0.0));
  CAD_CHECK(near(b.planes[b.faces[1].surface.index].normal, -1.0, 0.0, 0.0));
  const g::Plane& end = b.planes[b.faces[2].surface.index];
  CAD_CHECK(near(end.normal, 1.0, 0.0, 0.0) && near(end.origin, 12.0, 100.0, -40.0));
  CAD_CHECK(near(b.circles[b.edges[2].curve.index].frame.origin, 12.0, 110.0, -20.0));
}

CAD_TEST(errors) {
  using E = o::CylinderSolidError;
  const g::Plane xy{};
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  const auto fails = [](const o::CylinderSolidBuild& c, E e) {
    return c.error == e && c.body.faces.empty() && c.body.vertices.empty() && c.body.cylinders.empty();
  };
  for (const double tol : {0.0, -1e-6, nan, inf}) CAD_CHECK(fails(o::make_cylinder_solid(xy, 0.0, 0.0, 5.0, 20.0, tol), E::bad_tolerance));
  CAD_CHECK(fails(o::make_cylinder_solid(xy, nan, 0.0, 5.0, 20.0, kTol), E::bad_center));
  CAD_CHECK(fails(o::make_cylinder_solid(xy, 0.0, inf, 5.0, 20.0, kTol), E::bad_center));
  // The radius and the height must be finite and more than tol.
  for (const double r : {0.0, -5.0, nan, inf, kTol, 0.5e-6}) CAD_CHECK(fails(o::make_cylinder_solid(xy, 0.0, 0.0, r, 20.0, kTol), E::bad_radius));
  for (const double h : {0.0, -20.0, nan, inf, kTol, 0.5e-6}) CAD_CHECK(fails(o::make_cylinder_solid(xy, 0.0, 0.0, 5.0, h, kTol), E::bad_height));
  CAD_CHECK(o::make_cylinder_solid(xy, 0.0, 0.0, 2e-6, 2e-6, kTol).error == E::none);
  // The first rule that applies is the one reported.
  CAD_CHECK(fails(o::make_cylinder_solid(xy, nan, 0.0, 0.0, 0.0, 0.0), E::bad_tolerance));
  CAD_CHECK(fails(o::make_cylinder_solid(xy, nan, 0.0, 0.0, 0.0, kTol), E::bad_center));
  CAD_CHECK(fails(o::make_cylinder_solid(xy, 0.0, 0.0, 0.0, 0.0, kTol), E::bad_radius));
}
