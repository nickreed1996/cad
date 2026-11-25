// stepped_hole_test.cpp — acceptance tests for T-300: counterbored_hole in cad/ops/stepped_hole.hpp
// (D-025) — a counterbore cut as a round recess, then the hole cut into the counterbore's floor.
//
// - a cap-screw counterbore in a block: a valid body, four new faces, the right volume, and each
//   face where it should be (the counterbore's wall and seat, the hole's wall and floor);
// - the other access directions; two holes side by side; one in the end of a round boss;
// - the arguments, in order: tolerance, the two depths, the two radii — before the body is read;
// - what the counterbore's cut refuses comes back with in_hole false, what the hole's cut refuses
//   with in_hole true, and the input body is never changed.
#include "cad/ops/stepped_hole.hpp"
#include "cad_test.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <utility>

#include "cad/geom/plane.hpp"
#include "cad/mesh/curved_mesh.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/ops/cylinder_solid.hpp"
#include "cad/ops/recess_op.hpp"
#include "cad/ops/stock.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"

namespace t = cad::topo;
namespace g = cad::geom;
namespace ops = cad::ops;
using cad::math::Point3;
using cad::math::Vec3;
using E = ops::RecessOpError;

namespace {

const double kTol = 1e-6;
const double kPi = 3.14159265358979323846;
const double kInf = std::numeric_limits<double>::infinity();
const double kNan = std::numeric_limits<double>::quiet_NaN();

bool near(double a, double b, double tol = 1e-9) { return std::fabs(a - b) <= tol; }

bool valid(const t::Body& b) { return t::check_topology(b).empty() && t::check_geometry(b).empty(); }

t::Body stock() { return ops::make_stock({100.0, 60.0, 20.0}, kTol).body; }

double volume(const t::Body& b) {
  const cad::mesh::CurvedMesh cm = cad::mesh::mesh_body(b, 512);
  if (cm.error != cad::mesh::CurvedMeshError::none || !cad::mesh::is_closed_oriented(cm.mesh)) return -1.0;
  return cad::mesh::mesh_volume(cm.mesh);
}

// Face f is a cylinder of radius r whose axis passes through p.
bool cylinder(const t::Body& b, t::FaceId f, double r, Point3 p) {
  const t::Face& fa = t::at(b, f);
  if (fa.surface.kind != t::SurfaceKind::cylinder) return false;
  const g::Cylinder& c = b.cylinders[fa.surface.index];
  const Vec3 d = p - c.frame.origin;
  const Vec3 n = c.frame.normal;
  const double along = d.x * n.x + d.y * n.y + d.z * n.z;
  const Vec3 off{d.x - along * n.x, d.y - along * n.y, d.z - along * n.z};
  return near(c.radius, r) && near(std::sqrt(off.x * off.x + off.y * off.y + off.z * off.z), 0.0);
}

// Face f is a plane through p whose normal is exactly n.
bool plane(const t::Body& b, t::FaceId f, Point3 p, Vec3 n) {
  const t::Face& fa = t::at(b, f);
  if (fa.surface.kind != t::SurfaceKind::plane) return false;
  const g::Plane& P = b.planes[fa.surface.index];
  return P.normal.x == n.x && P.normal.y == n.y && P.normal.z == n.z && near(g::signed_distance(P, p), 0.0);
}

// An M5 cap screw's counterbore: hole 5.5 through-ish, counterbore 9.5 across and 5.5 deep.
ops::SteppedHoleResult m5(const t::Body& b, Vec3 access, std::array<double, 2> c, double depth = 15.0) {
  return ops::counterbored_hole(b, access, c, 2.75, depth, 4.75, 5.5, kTol);
}

bool fails(const ops::SteppedHoleResult& r, E e, bool in_hole) {
  return r.error == e && r.in_hole == in_hole && r.body.faces.empty() && r.counterbore.walls.empty() &&
         r.hole.walls.empty();
}

}  // namespace

CAD_TEST(a_counterbore_in_a_block) {
  const t::Body b = stock();
  CAD_REQUIRE(b.faces.size() == 6u);
  const ops::SteppedHoleResult r = m5(b, Vec3{0.0, 0.0, 1.0}, {50.0, 30.0});
  CAD_REQUIRE(r.error == E::none && r.in_hole);
  CAD_CHECK(b.faces.size() == 6u);  // the input is a const reference: untouched
  CAD_REQUIRE(r.body.faces.size() == 10u && valid(r.body));
  CAD_REQUIRE(r.counterbore.walls.size() == 1u && r.hole.walls.size() == 1u);
  // The face cut into is the top; the four new faces follow the block's six, counterbore first.
  CAD_CHECK(plane(r.body, r.face, Point3{0.0, 0.0, 20.0}, Vec3{0.0, 0.0, 1.0}) && r.face.index < 6u);
  CAD_CHECK(r.counterbore.walls[0].index >= 6u && r.counterbore.floor.index >= 6u);
  CAD_CHECK(r.hole.walls[0].index > r.counterbore.walls[0].index && r.hole.floor.index > r.counterbore.floor.index);
  CAD_CHECK(r.hole.walls[0].index >= 8u && r.hole.floor.index >= 8u);
  // Where they are: the seat 5.5 below the top, the hole's floor 15 below the top — not 15 below
  // the seat.
  CAD_CHECK(cylinder(r.body, r.counterbore.walls[0], 4.75, Point3{50.0, 30.0, 0.0}));
  CAD_CHECK(plane(r.body, r.counterbore.floor, Point3{50.0, 30.0, 14.5}, Vec3{0.0, 0.0, 1.0}));
  CAD_CHECK(cylinder(r.body, r.hole.walls[0], 2.75, Point3{50.0, 30.0, 0.0}));
  CAD_CHECK(plane(r.body, r.hole.floor, Point3{50.0, 30.0, 5.0}, Vec3{0.0, 0.0, 1.0}));
  // The hole opens in the seat: the seat has two loops, the top face two, the hole's floor one.
  auto loops = [&](t::FaceId f) {
    int n = 0;
    for (t::LoopId l = t::at(r.body, f).first_loop; l.valid(); l = t::at(r.body, l).next) ++n;
    return n;
  };
  CAD_CHECK(loops(r.counterbore.floor) == 2 && loops(r.face) == 2 && loops(r.hole.floor) == 1);
  CAD_CHECK(r.hole.top_loop.valid() && r.counterbore.top_loop.valid() && !(r.hole.top_loop == r.counterbore.top_loop));
  const double exact = 100.0 * 60.0 * 20.0 - kPi * (4.75 * 4.75 * 5.5 + 2.75 * 2.75 * 9.5);
  const double v = volume(r.body);
  CAD_CHECK(v > 0.0 && std::fabs(v - exact) < 1e-5 * exact);
  // Off centre in the block, and with other sizes: the hole stays on the counterbore's axis.
  const ops::SteppedHoleResult q = ops::counterbored_hole(b, Vec3{0.0, 0.0, 1.0}, {20.0, 45.0}, 1.7, 12.0, 3.25, 3.4, kTol);
  CAD_REQUIRE(q.error == E::none && valid(q.body));
  CAD_CHECK(cylinder(q.body, q.counterbore.walls[0], 3.25, Point3{20.0, 45.0, 7.0}));
  CAD_CHECK(cylinder(q.body, q.hole.walls[0], 1.7, Point3{20.0, 45.0, 7.0}));
  CAD_CHECK(plane(q.body, q.counterbore.floor, Point3{0.0, 0.0, 16.6}, Vec3{0.0, 0.0, 1.0}));
  CAD_CHECK(plane(q.body, q.hole.floor, Point3{0.0, 0.0, 8.0}, Vec3{0.0, 0.0, 1.0}));
}

CAD_TEST(other_directions_and_bodies) {
  const t::Body b = stock();
  {  // from below: the profile axes are still (x, y); the levels count up from z = 0
    const ops::SteppedHoleResult r = m5(b, Vec3{0.0, 0.0, -1.0}, {30.0, 20.0});
    CAD_REQUIRE(r.error == E::none && valid(r.body) && r.body.faces.size() == 10u);
    CAD_CHECK(cylinder(r.body, r.counterbore.walls[0], 4.75, Point3{30.0, 20.0, 3.0}));
    CAD_CHECK(cylinder(r.body, r.hole.walls[0], 2.75, Point3{30.0, 20.0, 3.0}));
    CAD_CHECK(plane(r.body, r.counterbore.floor, Point3{0.0, 0.0, 5.5}, Vec3{0.0, 0.0, -1.0}));
    CAD_CHECK(plane(r.body, r.hole.floor, Point3{0.0, 0.0, 15.0}, Vec3{0.0, 0.0, -1.0}));
  }
  {  // from +X: the profile axes are (y, z)
    const ops::SteppedHoleResult r = m5(b, Vec3{1.0, 0.0, 0.0}, {25.0, 10.0});
    CAD_REQUIRE(r.error == E::none && valid(r.body));
    CAD_CHECK(cylinder(r.body, r.counterbore.walls[0], 4.75, Point3{50.0, 25.0, 10.0}));
    CAD_CHECK(cylinder(r.body, r.hole.walls[0], 2.75, Point3{50.0, 25.0, 10.0}));
    CAD_CHECK(plane(r.body, r.counterbore.floor, Point3{94.5, 0.0, 0.0}, Vec3{1.0, 0.0, 0.0}));
    CAD_CHECK(plane(r.body, r.hole.floor, Point3{85.0, 0.0, 0.0}, Vec3{1.0, 0.0, 0.0}));
  }
  {  // from -Y: the profile axes are (x, z)
    const ops::SteppedHoleResult r = m5(b, Vec3{0.0, -1.0, 0.0}, {70.0, 10.0});
    CAD_REQUIRE(r.error == E::none && valid(r.body));
    CAD_CHECK(cylinder(r.body, r.hole.walls[0], 2.75, Point3{70.0, 30.0, 10.0}));
    CAD_CHECK(plane(r.body, r.counterbore.floor, Point3{0.0, 5.5, 0.0}, Vec3{0.0, -1.0, 0.0}));
    CAD_CHECK(plane(r.body, r.hole.floor, Point3{0.0, 15.0, 0.0}, Vec3{0.0, -1.0, 0.0}));
  }
  {  // two side by side: the second is cut into the body the first made
    const ops::SteppedHoleResult r1 = m5(b, Vec3{0.0, 0.0, 1.0}, {30.0, 30.0});
    CAD_REQUIRE(r1.error == E::none);
    const ops::SteppedHoleResult r2 = m5(r1.body, Vec3{0.0, 0.0, 1.0}, {70.0, 30.0});
    CAD_REQUIRE(r2.error == E::none && valid(r2.body) && r2.body.faces.size() == 14u);
    CAD_CHECK(r2.face == r1.face && r2.counterbore.walls[0].index >= 10u);
    const double exact = 100.0 * 60.0 * 20.0 - 2.0 * kPi * (4.75 * 4.75 * 5.5 + 2.75 * 2.75 * 9.5);
    const double v = volume(r2.body);
    CAD_CHECK(v > 0.0 && std::fabs(v - exact) < 1e-5 * exact);
    // A third on top of the first is refused: its centre is in the first one's opening.
    CAD_CHECK(fails(m5(r2.body, Vec3{0.0, 0.0, 1.0}, {30.0, 30.0}), E::no_face, false));
  }
  {  // in the end of a round boss about (50, 30), radius 20, z 0..20
    ops::CylinderSolidBuild c = ops::make_cylinder_solid(g::Plane{}, 50.0, 30.0, 20.0, 20.0, kTol);
    CAD_REQUIRE(c.error == ops::CylinderSolidError::none);
    const ops::SteppedHoleResult r = ops::counterbored_hole(c.body, Vec3{0.0, 0.0, 1.0}, {50.0, 30.0}, 4.0, 15.0, 8.0, 6.0, kTol);
    CAD_REQUIRE(r.error == E::none && valid(r.body) && r.body.faces.size() == 7u);
    const double exact = kPi * (400.0 * 20.0 - 64.0 * 6.0 - 16.0 * 9.0);
    const double v = volume(r.body);
    CAD_CHECK(v > 0.0 && std::fabs(v - exact) < 1e-4 * exact);
  }
}

CAD_TEST(the_arguments_in_order) {
  const t::Body b = stock();
  const Vec3 up{0.0, 0.0, 1.0};
  const std::array<double, 2> c{50.0, 30.0};
  auto run = [&](double radius, double depth, double cr, double cd, double tol, Vec3 access = Vec3{0.0, 0.0, 1.0}) {
    return ops::counterbored_hole(b, access, c, radius, depth, cr, cd, tol);
  };
  // The tolerance first, whatever else is wrong.
  for (const double tol : {0.0, -1e-6, kInf, kNan}) CAD_CHECK(fails(run(-1.0, -1.0, -1.0, -1.0, tol), E::bad_tolerance, false));
  // The depths: both finite, the counterbore's above 0, the hole's deeper than the counterbore's.
  for (const double cd : {0.0, -1.0, kInf, kNan, 15.0, 16.0}) CAD_CHECK(fails(run(-1.0, 15.0, -1.0, cd, kTol), E::bad_depth, false));
  for (const double d : {0.0, -3.0, kInf, kNan, 5.5, 5.0}) CAD_CHECK(fails(run(2.75, d, 4.75, 5.5, kTol), E::bad_depth, false));
  CAD_CHECK(run(2.75, 5.5 + 1e-3, 4.75, 5.5, kTol).error == E::none);
  // The radii: both finite, the hole's above 0, the counterbore's larger than the hole's.
  for (const double r : {0.0, -1.0, kInf, kNan, 4.75, 5.0}) {
    const ops::SteppedHoleResult x = run(r, 15.0, 4.75, 5.5, kTol, Vec3{0.0, 0.0, 2.0});
    CAD_CHECK(fails(x, E::ring, false) && x.ring == g::RingError::bad_radius);
  }
  for (const double cr : {0.0, -1.0, kInf, kNan, 2.75, 2.0}) {
    const ops::SteppedHoleResult x = run(2.75, 15.0, cr, 5.5, kTol, Vec3{0.0, 0.0, 2.0});
    CAD_CHECK(fails(x, E::ring, false) && x.ring == g::RingError::bad_radius);
  }
  // Then round_hole's own: the access direction, and an empty body.
  CAD_CHECK(fails(run(2.75, 15.0, 4.75, 5.5, kTol, Vec3{0.0, 0.0, 2.0}), E::bad_access, false));
  CAD_CHECK(fails(ops::counterbored_hole(t::Body{}, up, c, 2.75, 15.0, 4.75, 5.5, kTol), E::no_vertices, false));
}

CAD_TEST(which_cut_refused) {
  const t::Body b = stock();
  const Vec3 up{0.0, 0.0, 1.0};
  {  // the counterbore: no face holds the centre
    const ops::SteppedHoleResult r = m5(b, up, {150.0, 30.0});
    CAD_CHECK(fails(r, E::no_face, false) && !r.face.valid());
  }
  {  // the counterbore: it would cut the block's edge — and a plain hole of the hole's radius would not
    const ops::SteppedHoleResult r = m5(b, up, {4.0, 30.0});
    CAD_CHECK(fails(r, E::placement, false) && r.placement.error == ops::PlacementError::crosses_edge && r.face.valid());
    CAD_CHECK(ops::round_hole(b, up, {4.0, 30.0}, 2.75, 15.0, kTol).error == E::none);
  }
  {  // the counterbore: deeper than the block (the hole's depth is deeper still)
    const ops::SteppedHoleResult r = ops::counterbored_hole(b, up, {50.0, 30.0}, 2.75, 30.0, 4.75, 25.0, kTol);
    CAD_CHECK(fails(r, E::placement, false) && r.placement.error == ops::PlacementError::too_close);
  }
  {  // the hole: it would come out of the bottom; the counterbore alone fits
    const ops::SteppedHoleResult r = m5(b, up, {50.0, 30.0}, 20.0);
    CAD_CHECK(fails(r, E::placement, true) && r.placement.error == ops::PlacementError::too_close);
    CAD_CHECK(r.face.valid() && plane(b, r.face, Point3{0.0, 0.0, 20.0}, up));
    CAD_CHECK(m5(b, up, {50.0, 30.0}, 19.9).error == E::none);
    CAD_CHECK(fails(m5(b, up, {50.0, 30.0}, 25.0), E::placement, true));
  }
  {  // the hole: too wide for the seat — the check judges it by its bounding square
    const ops::SteppedHoleResult r = ops::counterbored_hole(b, up, {50.0, 30.0}, 4.5, 15.0, 4.75, 5.5, kTol);
    CAD_CHECK(fails(r, E::placement, true) && r.placement.error == ops::PlacementError::crosses_edge);
    CAD_CHECK(ops::counterbored_hole(b, up, {50.0, 30.0}, 3.2, 15.0, 4.75, 5.5, kTol).error == E::none);
  }
}
