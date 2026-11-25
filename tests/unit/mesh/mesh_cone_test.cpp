// mesh_cone_test.cpp — acceptance tests for T-287: mesh_body (cad/mesh/curved_mesh.hpp) meshes a cone
// wall — the side of a frustum — with the strip it uses for a cylinder wall.
//
// - a frustum that widens along its axis and one that narrows, on the XY plane and on another: a
//   closed, outward-oriented mesh whose volume tends to pi h (r0^2 + r0 r1 + r1^2) / 3;
// - every triangle of the wall is tagged with the wall's face, and its points lie on the cone;
// - a cylinder wall and a plain block mesh exactly as before;
// - what is still refused: a cone face with another loop shape, a sphere face.
#include "cad/mesh/curved_mesh.hpp"
#include "cad_test.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <vector>

#include "cad/geom/circle.hpp"
#include "cad/geom/cone.hpp"
#include "cad/geom/line.hpp"
#include "cad/geom/plane.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/ops/cylinder_solid.hpp"
#include "cad/ops/stock.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/euler.hpp"
#include "cad/topo/geometry.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"

namespace g = cad::geom;
namespace t = cad::topo;
namespace me = cad::mesh;
using cad::math::Point3;
using cad::math::Vec3;

namespace {

constexpr double kTol = 1e-6;
constexpr double kPi = std::numbers::pi;

// A frustum on `base`: radius r0 in the base plane, r1 at height h along base.normal, built like
// make_cylinder_solid: face 0 the wall (a cone), face 1 the start, face 2 the end.
t::Body frustum(const g::Plane& base, double r0, double r1, double h) {
  const Vec3 up = base.normal * h;
  const Point3 c0 = base.origin;
  const Point3 p0 = g::point_at(base, r0, 0.0);
  const Point3 p1 = g::point_at(base, r1, 0.0) + up;
  t::Body b;
  b.tol = kTol;
  const t::MvfsResult m = t::mvfs(b, p0);
  const t::MefResult bottom = *t::mef(b, m.loop, t::CoedgeId{}, t::CoedgeId{});
  const t::MevResult seam = *t::mev(b, m.loop, bottom.n1, p1);
  const t::MefResult top = *t::mef(b, m.loop, seam.c1, seam.c1);
  // The cone opens toward its frame's normal, so a narrowing frustum takes the frame at its top,
  // looking down.
  const double a = std::atan2(std::fabs(r1 - r0), h);
  const g::Cone cone = r1 > r0 ? g::Cone{g::Plane{c0, base.x_dir, base.y_dir, base.normal}, r0, a}
                               : g::Cone{g::Plane{c0 + up, base.x_dir, -base.y_dir, -base.normal}, r1, a};
  t::at(b, m.face).surface = t::add_surface(b, cone);
  t::at(b, bottom.face).surface = t::add_surface(b, g::Plane{base.origin, base.x_dir, -base.y_dir, -base.normal});
  t::at(b, top.face).surface = t::add_surface(b, g::Plane{base.origin + up, base.x_dir, base.y_dir, base.normal});
  t::at(b, bottom.edge).curve = t::add_curve(b, g::Circle{g::Plane{c0, base.x_dir, base.y_dir, base.normal}, r0});
  t::at(b, bottom.edge).t0 = 0.0;
  t::at(b, bottom.edge).t1 = g::kTwoPi;
  t::at(b, seam.edge).curve = t::add_curve(b, *g::line_through(p0, p1, 0.0));
  t::at(b, seam.edge).t0 = 0.0;
  t::at(b, seam.edge).t1 = cad::math::length(p1 - p0);
  t::at(b, top.edge).curve = t::add_curve(b, g::Circle{g::Plane{c0 + up, base.x_dir, -base.y_dir, -base.normal}, r1});
  t::at(b, top.edge).t0 = 0.0;
  t::at(b, top.edge).t1 = g::kTwoPi;
  return b;
}

double frustum_volume(double r0, double r1, double h) { return kPi * h * (r0 * r0 + r0 * r1 + r1 * r1) / 3.0; }

// The mesh volume, or -1 when the body does not mesh to a closed, outward-oriented surface.
double volume(const t::Body& b, std::uint32_t per_turn) {
  const me::CurvedMesh cm = me::mesh_body(b, per_turn);
  if (cm.error != me::CurvedMeshError::none || !me::is_closed_oriented(cm.mesh)) return -1.0;
  return me::mesh_volume(cm.mesh);
}

const g::Plane kXY{};

}  // namespace

CAD_TEST(the_frustum_is_a_valid_body) {
  // The test's own body must be sound, or the mesh checks below would mean nothing.
  for (const double r1 : {4.0, 16.0}) {
    const t::Body b = frustum(kXY, 10.0, r1, 12.0);
    CAD_CHECK(t::check_topology(b).empty() && t::check_geometry(b).empty());
    CAD_CHECK(b.faces[0].surface.kind == t::SurfaceKind::cone && b.cones.size() == 1u);
  }
}

CAD_TEST(a_frustum_meshes) {
  for (const double r1 : {4.0, 16.0, 9.5}) {
    const t::Body b = frustum(kXY, 10.0, r1, 12.0);
    const double exact = frustum_volume(10.0, r1, 12.0);
    const double v32 = volume(b, 32), v128 = volume(b, 128), v512 = volume(b, 512);
    CAD_CHECK(v32 > 0.0 && v128 > 0.0 && v512 > 0.0);
    // The facets cut inside the circles, so the mesh is smaller and closes in on the exact volume.
    CAD_CHECK(v32 < v128 && v128 < v512 && v512 < exact);
    CAD_CHECK(exact - v512 < 1e-4 * exact && exact - v32 < 0.01 * exact);
  }
  // On another plane: the YZ plane at x = 7, growing along +X.
  const g::Plane yz{Point3{7, 3, 4}, Vec3{0, 1, 0}, Vec3{0, 0, 1}, Vec3{1, 0, 0}};
  const t::Body b = frustum(yz, 5.0, 2.0, 9.0);
  CAD_CHECK(t::check_topology(b).empty() && t::check_geometry(b).empty());
  const double exact = frustum_volume(5.0, 2.0, 9.0);
  CAD_CHECK(std::fabs(volume(b, 512) - exact) < 1e-4 * exact);
}

CAD_TEST(the_walls_triangles) {
  const t::Body b = frustum(kXY, 10.0, 4.0, 12.0);
  const me::CurvedMesh cm = me::mesh_body(b, 64);
  CAD_REQUIRE(cm.error == me::CurvedMeshError::none);
  CAD_REQUIRE(cm.tri_face.size() == cm.mesh.tris.size());
  std::size_t wall = 0;
  for (std::size_t k = 0; k < cm.mesh.tris.size(); ++k) {
    if (cm.tri_face[k].index != 0u) continue;
    ++wall;
    for (const std::uint32_t i : cm.mesh.tris[k]) {
      CAD_CHECK(std::fabs(t::surface_signed_distance(b, b.faces[0].surface, cm.mesh.points[i])) < 1e-9);
    }
  }
  // Two triangles per step of the strip, 64 steps round.
  CAD_CHECK(wall == 128u);
  // Every wall triangle spans both levels: no triangle lies in one of the end planes.
  for (std::size_t k = 0; k < cm.mesh.tris.size(); ++k) {
    if (cm.tri_face[k].index != 0u) continue;
    double lo = 1e300, hi = -1e300;
    for (const std::uint32_t i : cm.mesh.tris[k]) {
      lo = std::min(lo, cm.mesh.points[i].z);
      hi = std::max(hi, cm.mesh.points[i].z);
    }
    CAD_CHECK(std::fabs(lo) < 1e-9 && std::fabs(hi - 12.0) < 1e-9);
  }
}

CAD_TEST(other_bodies_are_unchanged_and_other_faces_refused) {
  {  // a cylinder: the same strip as ever
    const cad::ops::CylinderSolidBuild c = cad::ops::make_cylinder_solid(kXY, 0, 0, 5.0, 10.0, kTol);
    CAD_REQUIRE(c.error == cad::ops::CylinderSolidError::none);
    const double exact = kPi * 25.0 * 10.0;
    CAD_CHECK(std::fabs(volume(c.body, 512) - exact) < 1e-4 * exact);
  }
  {  // a block
    const cad::ops::StockBuild s = cad::ops::make_stock({10.0, 20.0, 30.0}, kTol);
    CAD_REQUIRE(s.error == cad::ops::StockError::none);
    CAD_CHECK(std::fabs(volume(s.body, 32) - 6000.0) < 1e-9);
  }
  {  // a sphere face is still refused, and the face is named
    t::Body b = frustum(kXY, 10.0, 4.0, 12.0);
    b.faces[0].surface.kind = t::SurfaceKind::sphere;
    const me::CurvedMesh cm = me::mesh_body(b, 32);
    CAD_CHECK(cm.error == me::CurvedMeshError::unsupported_face && cm.face.index == 0u && cm.mesh.tris.empty());
  }
  {  // a cone face on a loop that is no wall (here: the start disc, one circle coedge) is refused
    t::Body b = frustum(kXY, 10.0, 4.0, 12.0);
    b.faces[1].surface = b.faces[0].surface;
    const me::CurvedMesh cm = me::mesh_body(b, 32);
    CAD_CHECK(cm.error == me::CurvedMeshError::unsupported_face && cm.face.index == 1u);
  }
}
