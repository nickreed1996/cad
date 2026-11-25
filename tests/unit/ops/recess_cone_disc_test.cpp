// recess_cone_disc_test.cpp — acceptance tests for T-295: check_recess on a disc whose rim leads to
// a CONE wall — the end of a tapered or chamfered shaft (cad/ops/recess_check.hpp, detail::rim_wall;
// D-022).
//
// The body: a frustum about the origin, radius r0 at z = 0 and r1 at z = h; face 0 its wall (a
// cone), face 1 its start (z = 0, facing down), face 2 its end (z = h, facing up).
//
// - the NARROW end: the body widens away from the disc, so a recess inside the rim stays inside the
//   wall at any depth — rim_wall is the wall and the recess passes; the hole is cut and the body
//   is valid with the right volume; the far end still stops a recess that goes through;
// - the WIDE end: the body narrows away from the disc, so a recess near the rim could break out
//   through the wall — rim_wall is invalid and the recess is refused as too_close by the wall;
// - both ways up (a frustum that narrows and one that widens), and on a base plane that is not XY;
// - a reversed cone is not skipped; a cylinder boss is judged as before.
#include "cad/ops/recess_check.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstdint>
#include <utility>

#include "cad/geom/circle.hpp"
#include "cad/geom/cone.hpp"
#include "cad/geom/line.hpp"
#include "cad/geom/plane.hpp"
#include "cad/geom/ring2.hpp"
#include "cad/math/point2.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/mesh/curved_mesh.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/ops/cylinder_solid.hpp"
#include "cad/ops/recess.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/euler.hpp"
#include "cad/topo/geometry.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"

namespace t = cad::topo;
namespace g = cad::geom;
namespace ops = cad::ops;
using cad::math::Point2;
using cad::math::Point3;
using cad::math::Vec3;
using E = ops::PlacementError;

namespace {

const double kTol = 1e-6;
const double kPi = 3.14159265358979323846;
const t::FaceId kWall = t::make_handle<t::FaceTag>(0);
const t::FaceId kStart = t::make_handle<t::FaceTag>(1);
const t::FaceId kEnd = t::make_handle<t::FaceTag>(2);

// A frustum on `base`: radius r0 in the base plane, r1 at height h along base.normal, built like
// make_cylinder_solid. The cone's frame is at its narrow end and opens toward the wide one.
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

g::Ring hole(double x, double y, double r) { return g::circle_ring(Point2{x, y}, r).ring; }

bool is(const ops::PlacementCheck& c, E e, std::uint32_t index = 0) { return c.error == e && c.index == index; }

double volume(const t::Body& b) {
  const cad::mesh::CurvedMesh cm = cad::mesh::mesh_body(b, 512);
  if (cm.error != cad::mesh::CurvedMeshError::none || !cad::mesh::is_closed_oriented(cm.mesh)) return -1.0;
  return cad::mesh::mesh_volume(cm.mesh);
}

double frustum_volume(double r0, double r1, double h) { return kPi * h * (r0 * r0 + r0 * r1 + r1 * r1) / 3.0; }

t::FaceId wall_of(const t::Body& b, t::FaceId f) { return ops::detail::rim_wall(b, f, ops::detail::rim_edge(b, f)); }

}  // namespace

CAD_TEST(the_narrow_end_takes_a_recess) {
  // Radius 20 at the bottom, 10 at the top: the end (face 2) is the narrow one.
  t::Body b = frustum(g::Plane{}, 20.0, 10.0, 30.0);
  CAD_REQUIRE(b.faces.size() == 3u && t::check_topology(b).empty() && t::check_geometry(b).empty());
  CAD_CHECK(wall_of(b, kEnd) == kWall);
  CAD_CHECK(is(ops::check_recess(b, kEnd, hole(0.0, 0.0, 3.0), 5.0, kTol), E::none));
  CAD_CHECK(is(ops::check_recess(b, kEnd, hole(4.0, 3.0, 2.0), 25.0, kTol), E::none));
  // The rim is still the rim, and the far end still stops a recess that goes through.
  CAD_CHECK(ops::check_recess(b, kEnd, hole(8.0, 0.0, 3.0), 5.0, kTol).error == E::crosses_edge);
  CAD_CHECK(is(ops::check_recess(b, kEnd, hole(0.0, 0.0, 3.0), 30.0, kTol), E::too_close, kStart.index));
  // Cut it: a valid body with the frustum's volume less the hole's.
  CAD_REQUIRE(ops::add_recess(b, kEnd, hole(0.0, 0.0, 4.0), 12.0).error == ops::RecessError::none);
  CAD_CHECK(b.faces.size() == 5u && t::check_topology(b).empty() && t::check_geometry(b).empty());
  const double exact = frustum_volume(20.0, 10.0, 30.0) - kPi * 16.0 * 12.0;
  const double v = volume(b);
  CAD_CHECK(v > 0.0 && std::fabs(v - exact) < 1e-4 * exact);
}

CAD_TEST(the_wide_end_does_not) {
  // The same frustum from below: the start (face 1) is the wide end, radius 20, and the body
  // narrows above it. A hole near the rim would come out through the wall, so the wall is not
  // skipped — and its box, like any face's, refuses whatever is under it.
  const t::Body b = frustum(g::Plane{}, 20.0, 10.0, 30.0);
  CAD_CHECK(!wall_of(b, kStart).valid());
  // T-297: a hole that stays inside the cone's NARROW radius (10) is clear of the wall all the same
  // — 3 * sqrt(2) = 4.243 from the axis here — and one that does not is still refused.
  CAD_CHECK(is(ops::check_recess(b, kStart, hole(0.0, 0.0, 3.0), 5.0, kTol), E::none));
  CAD_CHECK(is(ops::check_recess(b, kStart, hole(0.0, 0.0, 7.5), 5.0, kTol), E::too_close, kWall.index));
  CAD_CHECK(is(ops::check_recess(b, kStart, hole(15.0, 0.0, 2.0), 25.0, kTol), E::too_close, kWall.index));
  // The rim itself is judged first, as on any disc.
  CAD_CHECK(ops::check_recess(b, kStart, hole(19.0, 0.0, 3.0), 5.0, kTol).error == E::crosses_edge);
}

CAD_TEST(the_other_way_up) {
  // Radius 10 at the bottom, 20 at the top: now the start is the narrow end.
  const t::Body b = frustum(g::Plane{}, 10.0, 20.0, 30.0);
  CAD_REQUIRE(t::check_topology(b).empty() && t::check_geometry(b).empty());
  CAD_CHECK(wall_of(b, kStart) == kWall && !wall_of(b, kEnd).valid());
  CAD_CHECK(is(ops::check_recess(b, kStart, hole(0.0, 0.0, 3.0), 5.0, kTol), E::none));
  CAD_CHECK(is(ops::check_recess(b, kStart, hole(-4.0, 3.0, 2.0), 25.0, kTol), E::none));
  CAD_CHECK(is(ops::check_recess(b, kStart, hole(0.0, 0.0, 3.0), 30.0, kTol), E::too_close, kEnd.index));
  CAD_CHECK(is(ops::check_recess(b, kEnd, hole(0.0, 0.0, 3.0), 5.0, kTol), E::none));
  CAD_CHECK(is(ops::check_recess(b, kEnd, hole(0.0, 0.0, 7.5), 5.0, kTol), E::too_close, kWall.index));
}

CAD_TEST(another_plane) {
  // The YZ plane at x = 7: the axis runs along +X. Narrow end at x = 37.
  const g::Plane yz{Point3{7, 0, 0}, Vec3{0, 1, 0}, Vec3{0, 0, 1}, Vec3{1, 0, 0}};
  const t::Body b = frustum(yz, 20.0, 10.0, 30.0);
  CAD_REQUIRE(t::check_topology(b).empty() && t::check_geometry(b).empty());
  CAD_CHECK(wall_of(b, kEnd) == kWall && !wall_of(b, kStart).valid());
  CAD_CHECK(is(ops::check_recess(b, kEnd, hole(0.0, 0.0, 3.0), 5.0, kTol), E::none));
  CAD_CHECK(is(ops::check_recess(b, kStart, hole(0.0, 0.0, 3.0), 5.0, kTol), E::none));
  CAD_CHECK(is(ops::check_recess(b, kStart, hole(0.0, 0.0, 7.5), 5.0, kTol), E::too_close, kWall.index));
  const t::Body w = frustum(yz, 10.0, 20.0, 30.0);
  CAD_CHECK(wall_of(w, kStart) == kWall && !wall_of(w, kEnd).valid());
}

CAD_TEST(what_is_not_a_boss_wall) {
  {  // a reversed cone: its material is outside it (the wall of a conical hole) — not skipped
    t::Body b = frustum(g::Plane{}, 20.0, 10.0, 30.0);
    t::at(b, kWall).reversed = true;
    CAD_CHECK(!wall_of(b, kEnd).valid() && !wall_of(b, kStart).valid());
  }
  {  // a cone whose surface record is out of range is not looked at
    t::Body b = frustum(g::Plane{}, 20.0, 10.0, 30.0);
    t::at(b, kWall).surface.index = 7;
    CAD_CHECK(!wall_of(b, kEnd).valid());
  }
  {  // a cylinder boss is judged as before: both ends
    ops::CylinderSolidBuild c = ops::make_cylinder_solid(g::Plane{}, 0.0, 0.0, 20.0, 20.0, kTol);
    CAD_REQUIRE(c.error == ops::CylinderSolidError::none);
    CAD_CHECK(wall_of(c.body, kEnd) == kWall && wall_of(c.body, kStart) == kWall);
    CAD_CHECK(is(ops::check_recess(c.body, kEnd, hole(0.0, 0.0, 3.0), 5.0, kTol), E::none));
    CAD_CHECK(is(ops::check_recess(c.body, kStart, hole(0.0, 0.0, 3.0), 5.0, kTol), E::none));
  }
  {  // an invalid rim
    const t::Body b = frustum(g::Plane{}, 20.0, 10.0, 30.0);
    CAD_CHECK(!ops::detail::rim_wall(b, kEnd, t::EdgeId{}).valid());
  }
}
