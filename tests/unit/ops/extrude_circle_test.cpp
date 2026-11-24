// extrude_circle_test.cpp — acceptance tests for T-264: extrude_circle (cad/ops/extrude_circle.hpp),
// a circle extruded from one of the three coordinate planes into a solid cylinder, with the role
// of each of its three faces.
//
// - on XY, YZ and XZ: a valid solid of volume pi r^2 h, its axis through the profile's center as
//   extrude_polygon places profile points, from the offset to offset + height; the roles side,
//   start, end in face order, with the end at offset + height;
// - on XZ the center's u is X and its v is Z;
// - errors, in order: tolerance, axis, offset, height, the solid's reason (the center, the
//   diameter, a height not above tol); body and roles are empty on failure.
#include "cad/ops/extrude_circle.hpp"
#include "cad_test.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include "cad/geom/cylinder.hpp"
#include "cad/geom/plane.hpp"
#include "cad/mesh/curved_mesh.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/ops/cylinder_solid.hpp"
#include "cad/ops/extrude.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"

namespace o = cad::ops;
namespace t = cad::topo;
using Names = std::vector<std::string>;

namespace {

constexpr double kTol = 1e-6;
constexpr double kPi = 3.14159265358979323846;
const std::array<double, 2> kCenter = {50.0, 30.0};

bool near(double a, double b) { return std::fabs(a - b) < 1e-9; }

double volume(const t::Body& b) {
  const cad::mesh::CurvedMesh cm = cad::mesh::mesh_body(b, 512);
  if (cm.error != cad::mesh::CurvedMeshError::none || !cad::mesh::is_closed_oriented(cm.mesh)) return -1.0;
  return cad::mesh::mesh_volume(cm.mesh);
}

// A valid cylinder of radius r and height h with the three roles.
bool sound(const o::ExtrudeCircleResult& c, double r, double h) {
  if (c.error != o::ExtrudeError::none || c.solid != o::CylinderSolidError::none) return false;
  const t::Body& b = c.body;
  if (b.faces.size() != 3u || b.cylinders.size() != 1u || c.roles != Names({"side", "start", "end"})) return false;
  if (b.faces[0].surface.kind != t::SurfaceKind::cylinder || b.faces[1].surface.kind != t::SurfaceKind::plane ||
      b.faces[2].surface.kind != t::SurfaceKind::plane)
    return false;
  if (!near(b.cylinders[0].radius, r) || std::fabs(b.tol - kTol) > 0.0) return false;
  if (!t::check_topology(b).empty() || !t::check_geometry(b).empty()) return false;
  const double exact = kPi * r * r * h;
  const double v = volume(b);
  return v > 0.0 && std::fabs(v - exact) < 1e-4 * exact;
}

}  // namespace

CAD_TEST(on_xy) {
  const o::ExtrudeCircleResult c = o::extrude_circle(kCenter, 10.0, 2, 3.0, 20.0, kTol);
  CAD_REQUIRE(sound(c, 5.0, 20.0));
  const t::Body& b = c.body;
  const cad::geom::Cylinder& wall = b.cylinders[0];
  CAD_CHECK(near(wall.frame.origin.x, 50.0) && near(wall.frame.origin.y, 30.0) && near(wall.frame.normal.z, 1.0));
  // The start is in the profile plane and faces -Z; the end is at offset + height and faces +Z.
  const cad::geom::Plane& start = b.planes[b.faces[1].surface.index];
  const cad::geom::Plane& end = b.planes[b.faces[2].surface.index];
  CAD_CHECK(near(start.origin.z, 3.0) && near(start.normal.z, -1.0) && near(end.origin.z, 23.0) && near(end.normal.z, 1.0));
  // The two vertices are on the seam, at angle 0 of the circle: +u from the center.
  CAD_CHECK(near(b.vertices[0].point.x, 55.0) && near(b.vertices[0].point.y, 30.0) && near(b.vertices[0].point.z, 3.0));
  CAD_CHECK(near(b.vertices[1].point.x, 55.0) && near(b.vertices[1].point.z, 23.0));
}

CAD_TEST(on_yz) {
  // u is Y and v is Z; the cylinder runs from x = -4 to x = 3.
  const o::ExtrudeCircleResult c = o::extrude_circle(kCenter, 8.0, 0, -4.0, 7.0, kTol);
  CAD_REQUIRE(sound(c, 4.0, 7.0));
  const t::Body& b = c.body;
  CAD_CHECK(near(b.cylinders[0].frame.origin.y, 50.0) && near(b.cylinders[0].frame.origin.z, 30.0) &&
            near(b.cylinders[0].frame.normal.x, 1.0));
  CAD_CHECK(near(b.planes[b.faces[1].surface.index].origin.x, -4.0) && near(b.planes[b.faces[2].surface.index].origin.x, 3.0));
  CAD_CHECK(near(b.planes[b.faces[2].surface.index].normal.x, 1.0));
}

CAD_TEST(on_xz) {
  // u is X and v is Z, as for extrude_polygon; the cylinder runs from y = 5 to y = 12.
  const o::ExtrudeCircleResult c = o::extrude_circle(kCenter, 8.0, 1, 5.0, 7.0, kTol);
  CAD_REQUIRE(sound(c, 4.0, 7.0));
  const t::Body& b = c.body;
  CAD_CHECK(near(b.cylinders[0].frame.origin.x, 50.0) && near(b.cylinders[0].frame.origin.z, 30.0) &&
            near(b.cylinders[0].frame.normal.y, 1.0));
  const cad::geom::Plane& start = b.planes[b.faces[1].surface.index];
  const cad::geom::Plane& end = b.planes[b.faces[2].surface.index];
  CAD_CHECK(near(start.origin.y, 5.0) && near(start.normal.y, -1.0) && near(end.origin.y, 12.0) && near(end.normal.y, 1.0));
  for (const t::Vertex& v : b.vertices) {
    const double dx = v.point.x - 50.0, dz = v.point.z - 30.0;
    CAD_CHECK(near(std::sqrt(dx * dx + dz * dz), 4.0));
  }
}

CAD_TEST(errors) {
  using E = o::ExtrudeError;
  using C = o::CylinderSolidError;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  const auto fails = [](const o::ExtrudeCircleResult& r, E e) {
    return r.error == e && r.body.faces.empty() && r.body.vertices.empty() && r.roles.empty();
  };
  for (const double tol : {0.0, -1.0, nan, inf}) CAD_CHECK(fails(o::extrude_circle(kCenter, 10.0, 2, 0.0, 20.0, tol), E::bad_tolerance));
  for (const std::uint8_t axis : {std::uint8_t{3}, std::uint8_t{255}})
    CAD_CHECK(fails(o::extrude_circle(kCenter, 10.0, axis, 0.0, 20.0, kTol), E::bad_axis));
  for (const double off : {nan, inf, -inf}) CAD_CHECK(fails(o::extrude_circle(kCenter, 10.0, 2, off, 20.0, kTol), E::bad_offset));
  for (const double h : {0.0, -20.0, nan, inf}) CAD_CHECK(fails(o::extrude_circle(kCenter, 10.0, 2, 0.0, h, kTol), E::bad_height));
  // The solid's own reasons arrive as `prism` with the reason beside it.
  for (const double d : {0.0, -10.0, nan, inf, 2e-6, 1e-6}) {
    const o::ExtrudeCircleResult r = o::extrude_circle(kCenter, d, 2, 0.0, 20.0, kTol);
    CAD_CHECK(fails(r, E::prism) && r.solid == C::bad_radius);
  }
  // A diameter of 4 tol is a radius of 2 tol: above tol.
  CAD_CHECK(o::extrude_circle(kCenter, 4e-6, 2, 0.0, 20.0, kTol).error == E::none);
  {
    const o::ExtrudeCircleResult r = o::extrude_circle({nan, 30.0}, 10.0, 1, 0.0, 20.0, kTol);
    CAD_CHECK(fails(r, E::prism) && r.solid == C::bad_center);
    const o::ExtrudeCircleResult q = o::extrude_circle({50.0, inf}, 10.0, 1, 0.0, 20.0, kTol);
    CAD_CHECK(fails(q, E::prism) && q.solid == C::bad_center);
  }
  {
    const o::ExtrudeCircleResult r = o::extrude_circle(kCenter, 10.0, 2, 0.0, 0.5e-6, kTol);
    CAD_CHECK(fails(r, E::prism) && r.solid == C::bad_height);
  }
  // The first rule that applies is the one reported.
  CAD_CHECK(fails(o::extrude_circle(kCenter, 0.0, 9, nan, 0.0, 0.0), E::bad_tolerance));
  CAD_CHECK(fails(o::extrude_circle(kCenter, 0.0, 9, nan, 0.0, kTol), E::bad_axis));
  CAD_CHECK(fails(o::extrude_circle(kCenter, 0.0, 2, nan, 0.0, kTol), E::bad_offset));
  CAD_CHECK(fails(o::extrude_circle(kCenter, 0.0, 2, 0.0, 0.0, kTol), E::bad_height));
}
