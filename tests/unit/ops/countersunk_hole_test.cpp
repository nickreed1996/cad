// countersunk_hole_test.cpp — acceptance tests for T-306: countersunk_hole in
// cad/ops/countersunk_hole.hpp (D-026) — the mouth is tested as a round recess, the hole is cut,
// and its wall gets the countersink.
//
// - a flat-head screw's hole in a block: a valid body, three new faces (cone, floor, bore), the
//   right volume, each face where it should be;
// - other directions and angles; two side by side; one in the end of a round boss;
// - the arguments, in order: tolerance, the radii, the angle, the depth — before the body is read;
// - what the mouth's test refuses comes back with in_sink true, what the hole's cut refuses with
//   in_sink false, and the input body is never changed.
#include "cad/ops/countersunk_hole.hpp"
#include "cad_test.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <utility>

#include "cad/geom/cone.hpp"
#include "cad/geom/cylinder.hpp"
#include "cad/geom/plane.hpp"
#include "cad/mesh/curved_mesh.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/ops/countersink.hpp"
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
using S = ops::CountersinkError;

namespace {

const double kTol = 1e-6;
const double kPi = 3.14159265358979323846;
const double kInf = std::numeric_limits<double>::infinity();
const double kNan = std::numeric_limits<double>::quiet_NaN();
const double k45 = kPi / 4.0;
const Vec3 kUp{0.0, 0.0, 1.0};

bool near(double a, double b, double tol = 1e-9) { return std::fabs(a - b) <= tol; }
bool at_point(Point3 p, double x, double y, double z) { return near(p.x, x) && near(p.y, y) && near(p.z, z); }

bool valid(const t::Body& b) { return t::check_topology(b).empty() && t::check_geometry(b).empty(); }

t::Body stock() { return ops::make_stock({100.0, 60.0, 20.0}, kTol).body; }

double volume(const t::Body& b) {
  const cad::mesh::CurvedMesh cm = cad::mesh::mesh_body(b, 512);
  if (cm.error != cad::mesh::CurvedMeshError::none || !cad::mesh::is_closed_oriented(cm.mesh)) return -1.0;
  return cad::mesh::mesh_volume(cm.mesh);
}

// What a hole of radius r and depth d with a countersink of top radius R and height h takes out.
double removed(double r, double d, double R, double h) { return kPi * r * r * (d - h) + kPi * h * (R * R + R * r + r * r) / 3.0; }

// An M5 flat-head screw: hole 5.5 across, 15 deep; countersink 10.4 across at 90 degrees (2.45 high).
ops::CountersunkHoleResult m5(const t::Body& b, Vec3 access, std::array<double, 2> c, double depth = 15.0) {
  return ops::countersunk_hole(b, access, c, 2.75, depth, 5.2, k45, kTol);
}

bool fails(const ops::CountersunkHoleResult& r, E e, bool in_sink, S sink = S::none) {
  return r.error == e && r.in_sink == in_sink && r.sink.error == sink && r.body.faces.empty() && r.hole.walls.empty() &&
         !r.sink.cone.valid() && !r.sink.bore.valid();
}

}  // namespace

CAD_TEST(a_countersunk_hole_in_a_block) {
  const t::Body b = stock();
  const ops::CountersunkHoleResult r = m5(b, kUp, {50.0, 30.0});
  CAD_REQUIRE(r.error == E::none && !r.in_sink && r.sink.error == S::none);
  CAD_CHECK(b.faces.size() == 6u);
  CAD_REQUIRE(r.body.faces.size() == 9u && valid(r.body) && r.hole.walls.size() == 1u);
  // The face cut into is the top; the cone is the hole's wall face, the bore the last face.
  CAD_CHECK(r.face.index < 6u && r.sink.cone == r.hole.walls[0] && r.sink.cone.index == 6u && r.hole.floor.index == 7u &&
            r.sink.bore.index == 8u);
  CAD_CHECK(near(r.sink.height, 2.45));
  const t::Face& cf = t::at(r.body, r.sink.cone);
  CAD_REQUIRE(cf.surface.kind == t::SurfaceKind::cone && cf.reversed);
  const g::Cone& k = r.body.cones[cf.surface.index];
  CAD_CHECK(at_point(k.frame.origin, 50.0, 30.0, 17.55) && near(k.radius, 2.75) && near(k.half_angle, k45));
  const t::Face& bf = t::at(r.body, r.sink.bore);
  CAD_REQUIRE(bf.surface.kind == t::SurfaceKind::cylinder && bf.reversed);
  CAD_CHECK(near(r.body.cylinders[bf.surface.index].radius, 2.75));
  const t::Face& ff = t::at(r.body, r.hole.floor);
  CAD_REQUIRE(ff.surface.kind == t::SurfaceKind::plane);
  CAD_CHECK(near(r.body.planes[ff.surface.index].origin.z, 5.0));
  CAD_CHECK(at_point(t::at(r.body, r.hole.top[0]).point, 55.2, 30.0, 20.0));
  const double exact = 120000.0 - removed(2.75, 15.0, 5.2, 2.45);
  const double v = volume(r.body);
  CAD_CHECK(v > 0.0 && std::fabs(v - exact) < 1e-6 * exact);
}

CAD_TEST(other_directions_angles_and_bodies) {
  const t::Body b = stock();
  {  // from below, 82 degrees included: the cone is (4.5 - 2) / tan(41 deg) high
    const double half = 41.0 * kPi / 180.0;
    const double h = 2.5 / std::tan(half);
    const ops::CountersunkHoleResult r = ops::countersunk_hole(b, Vec3{0.0, 0.0, -1.0}, {30.0, 20.0}, 2.0, 8.0, 4.5, half, kTol);
    CAD_REQUIRE(r.error == E::none && valid(r.body));
    CAD_CHECK(near(r.sink.height, h) && near(t::at(r.body, r.sink.vertex).point.z, h));
    const g::Cone& k = r.body.cones[t::at(r.body, r.sink.cone).surface.index];
    CAD_CHECK(at_point(k.frame.origin, 30.0, 20.0, h) && near(k.half_angle, half) && k.frame.normal.z == -1.0);
    const double exact = 120000.0 - removed(2.0, 8.0, 4.5, h);
    const double v = volume(r.body);
    CAD_CHECK(v > 0.0 && std::fabs(v - exact) < 1e-6 * exact);
  }
  {  // from +X: the profile axes are (y, z)
    const ops::CountersunkHoleResult r = m5(b, Vec3{1.0, 0.0, 0.0}, {25.0, 10.0});
    CAD_REQUIRE(r.error == E::none && valid(r.body));
    const g::Cone& k = r.body.cones[t::at(r.body, r.sink.cone).surface.index];
    CAD_CHECK(at_point(k.frame.origin, 97.55, 25.0, 10.0) && k.frame.normal.x == 1.0);
  }
  {  // two side by side: the second is cut into the body the first made
    const ops::CountersunkHoleResult r1 = m5(b, kUp, {30.0, 30.0});
    CAD_REQUIRE(r1.error == E::none);
    const ops::CountersunkHoleResult r2 = m5(r1.body, kUp, {70.0, 30.0});
    CAD_REQUIRE(r2.error == E::none && valid(r2.body) && r2.body.faces.size() == 12u);
    CAD_CHECK(r2.face == r1.face && r2.sink.cone.index == 9u && r2.sink.bore.index == 11u);
    const double exact = 120000.0 - 2.0 * removed(2.75, 15.0, 5.2, 2.45);
    const double v = volume(r2.body);
    CAD_CHECK(v > 0.0 && std::fabs(v - exact) < 1e-6 * exact);
    // A third on top of the first: its centre is in the first one's opening.
    CAD_CHECK(fails(m5(r2.body, kUp, {30.0, 30.0}), E::no_face, true));
    // ... and one whose mouth would cut into the first one's opening, though its hole would not.
    CAD_CHECK(fails(m5(r2.body, kUp, {39.0, 30.0}), E::placement, true));
    CAD_CHECK(ops::round_hole(r2.body, kUp, {39.0, 30.0}, 2.75, 15.0, kTol).error == E::none);
  }
  {  // in the end of a round boss about (50, 30), radius 20, z 0..20
    ops::CylinderSolidBuild c = ops::make_cylinder_solid(g::Plane{}, 50.0, 30.0, 20.0, 20.0, kTol);
    CAD_REQUIRE(c.error == ops::CylinderSolidError::none);
    const ops::CountersunkHoleResult r = ops::countersunk_hole(c.body, kUp, {50.0, 30.0}, 4.0, 12.0, 7.0, k45, kTol);
    CAD_REQUIRE(r.error == E::none && valid(r.body) && r.body.faces.size() == 6u);
    const double exact = kPi * 400.0 * 20.0 - removed(4.0, 12.0, 7.0, 3.0);
    const double v = volume(r.body);
    CAD_CHECK(v > 0.0 && std::fabs(v - exact) < 1e-4 * exact);
  }
}

CAD_TEST(the_arguments_in_order) {
  const t::Body b = stock();
  const std::array<double, 2> c{50.0, 30.0};
  const Vec3 bad_access{0.0, 0.0, 2.0};
  auto run = [&](double radius, double depth, double sr, double half, double tol, Vec3 access = Vec3{0.0, 0.0, 2.0}) {
    return ops::countersunk_hole(b, access, c, radius, depth, sr, half, tol);
  };
  // The tolerance first, whatever else is wrong.
  for (const double tol : {0.0, -1e-6, kInf, kNan}) CAD_CHECK(fails(run(-1.0, -1.0, -1.0, -1.0, tol), E::bad_tolerance, false));
  // The radii: the countersink's finite, the hole's above 0, the countersink's more than tol wider.
  for (const double r : {0.0, -1.0, kInf, kNan, 5.2, 6.0, 5.2 - 0.5 * kTol}) {
    const ops::CountersunkHoleResult x = run(r, kNan, 5.2, kNan, kTol);
    CAD_CHECK(fails(x, E::ring, false) && x.ring == g::RingError::bad_radius);
  }
  for (const double sr : {0.0, -1.0, kInf, kNan, 2.75, 2.0}) {
    const ops::CountersunkHoleResult x = run(2.75, kNan, sr, kNan, kTol);
    CAD_CHECK(fails(x, E::ring, false) && x.ring == g::RingError::bad_radius);
  }
  // The angle: strictly between 0 and a quarter turn, and the cone more than tol high.
  for (const double half : {0.0, -0.5, kPi / 2.0, 2.0, kPi, 4.0, kInf, kNan})
    CAD_CHECK(fails(run(2.75, kNan, 5.2, half, kTol), E::build, true, S::bad_angle));
  CAD_CHECK(fails(run(2.75, kNan, 2.7501, 89.99 * kPi / 180.0, kTol), E::build, true, S::bad_angle));
  // The depth: finite, and the hole more than tol deeper than the cone (2.45 high here).
  for (const double d : {0.0, -3.0, kInf, kNan, 2.45, 2.0, 2.45 + 0.5 * kTol}) CAD_CHECK(fails(run(2.75, d, 5.2, k45, kTol), E::bad_depth, false));
  // Then the body: the access direction is the mouth test's to refuse.
  CAD_CHECK(fails(run(2.75, 15.0, 5.2, k45, kTol), E::bad_access, true));
  CAD_CHECK(fails(ops::countersunk_hole(t::Body{}, kUp, c, 2.75, 15.0, 5.2, k45, kTol), E::no_vertices, true));
  CAD_CHECK(run(2.75, 2.46, 5.2, k45, kTol, kUp).error == E::none);
  (void)bad_access;
}

CAD_TEST(which_step_refused) {
  const t::Body b = stock();
  {  // the mouth: no face holds the centre
    const ops::CountersunkHoleResult r = m5(b, kUp, {150.0, 30.0});
    CAD_CHECK(fails(r, E::no_face, true) && !r.face.valid());
  }
  {  // the mouth: it would cut the block's edge — and a plain hole of the hole's radius would not
    const ops::CountersunkHoleResult r = m5(b, kUp, {4.0, 30.0});
    CAD_CHECK(fails(r, E::placement, true) && r.placement.error == ops::PlacementError::crosses_edge && r.face.valid());
    CAD_CHECK(ops::round_hole(b, kUp, {4.0, 30.0}, 2.75, 15.0, kTol).error == E::none);
  }
  {  // the mouth: a countersink as high as the block — the hole deeper still
    const ops::CountersunkHoleResult r = ops::countersunk_hole(b, kUp, {50.0, 30.0}, 2.0, 40.0, 24.0, k45, kTol);
    CAD_CHECK(fails(r, E::placement, true) && r.placement.error == ops::PlacementError::too_close);
  }
  {  // the hole: it would come out of the bottom; the mouth alone fits
    const ops::CountersunkHoleResult r = m5(b, kUp, {50.0, 30.0}, 20.0);
    CAD_CHECK(fails(r, E::placement, false) && r.placement.error == ops::PlacementError::too_close && r.face.valid());
    CAD_CHECK(m5(b, kUp, {50.0, 30.0}, 19.9).error == E::none);
    CAD_CHECK(fails(m5(b, kUp, {50.0, 30.0}, 25.0), E::placement, false));
  }
}
