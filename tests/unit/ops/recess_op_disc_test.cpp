// recess_op_disc_test.cpp — acceptance tests for T-266: the recess ops find their access face on a
// disc — a planar face whose outer loop is one closed circle, the end of a round boss
// (cad/ops/recess_op.hpp, detail::find_access_face).
//
// The body: a cylinder of radius 20 about (50, 30), from z = 0 to z = 20 (make_cylinder_solid);
// face 2 is its end (facing +Z), face 1 its start (facing -Z).
//
// - find_access_face: a point inside the rim circle finds the disc, from above and from below; a
//   point on or outside the circle finds nothing; with a hole cut, a point in the hole's opening
//   finds nothing and a point beside it finds the disc;
// - round_hole, rounded_pocket and slot_pocket cut into the end: a round spacer is a valid solid
//   of the right volume; a hole off the end is no_face, one too near the rim is a placement error;
// - a rectangular plate is found as before, and a round hole's opening in it — also one closed
//   circle — is now seen as a hole of the face.
#include "cad/ops/recess_op.hpp"
#include "cad_test.hpp"

#include <array>
#include <cmath>
#include <cstdint>

#include "cad/geom/plane.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/mesh/curved_mesh.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/ops/cylinder_solid.hpp"
#include "cad/ops/prism.hpp"
#include "cad/ops/recess_check.hpp"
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
const Vec3 kUp{0.0, 0.0, 1.0};
const Vec3 kDown{0.0, 0.0, -1.0};
const t::FaceId kStart = t::make_handle<t::FaceTag>(1);
const t::FaceId kEnd = t::make_handle<t::FaceTag>(2);

t::Body boss() {
  ops::CylinderSolidBuild c = ops::make_cylinder_solid(g::Plane{}, 50.0, 30.0, 20.0, 20.0, kTol);
  return c.error == ops::CylinderSolidError::none ? std::move(c.body) : t::Body{};
}

double volume(const t::Body& b) {
  const cad::mesh::CurvedMesh cm = cad::mesh::mesh_body(b, 512);
  if (cm.error != cad::mesh::CurvedMeshError::none || !cad::mesh::is_closed_oriented(cm.mesh)) return -1.0;
  return cad::mesh::mesh_volume(cm.mesh);
}

}  // namespace

CAD_TEST(finding_a_disc) {
  const t::Body b = boss();
  CAD_REQUIRE(b.faces.size() == 3u);
  // From above: the end, for any point inside the rim circle.
  CAD_CHECK(ops::detail::find_access_face(b, kUp, Point3{50.0, 30.0, 20.0}, kTol) == kEnd);
  CAD_CHECK(ops::detail::find_access_face(b, kUp, Point3{64.0, 44.0, 20.0}, kTol) == kEnd);   // 19.8 out
  CAD_CHECK(ops::detail::find_access_face(b, kUp, Point3{30.5, 30.0, 20.0}, kTol) == kEnd);   // 19.5 out
  // On the circle or outside it: no face.
  CAD_CHECK(!ops::detail::find_access_face(b, kUp, Point3{70.0, 30.0, 20.0}, kTol).valid());
  CAD_CHECK(!ops::detail::find_access_face(b, kUp, Point3{65.0, 45.0, 20.0}, kTol).valid());  // 21.2 out
  CAD_CHECK(!ops::detail::find_access_face(b, kUp, Point3{150.0, 30.0, 20.0}, kTol).valid());
  // From below: the start. Not at the wrong level, and not the wrong way round.
  CAD_CHECK(ops::detail::find_access_face(b, kDown, Point3{50.0, 30.0, 0.0}, kTol) == kStart);
  CAD_CHECK(ops::detail::find_access_face(b, kDown, Point3{60.0, 40.0, 0.0}, kTol) == kStart);
  CAD_CHECK(!ops::detail::find_access_face(b, kDown, Point3{80.0, 30.0, 0.0}, kTol).valid());
  CAD_CHECK(!ops::detail::find_access_face(b, kUp, Point3{50.0, 30.0, 10.0}, kTol).valid());
  CAD_CHECK(!ops::detail::find_access_face(b, Vec3{1.0, 0.0, 0.0}, Point3{70.0, 30.0, 10.0}, kTol).valid());
}

CAD_TEST(a_round_spacer) {
  const t::Body b = boss();
  CAD_REQUIRE(b.faces.size() == 3u);
  // A bore of radius 8, 12 deep, into the end.
  const ops::RecessOpResult r = ops::round_hole(b, kUp, {50.0, 30.0}, 8.0, 12.0, kTol);
  CAD_REQUIRE(r.error == E::none);
  CAD_CHECK(r.face == kEnd && r.body.faces.size() == 5u);
  CAD_CHECK(t::check_topology(r.body).empty() && t::check_geometry(r.body).empty());
  const double exact = kPi * (400.0 * 20.0 - 64.0 * 12.0);
  const double v = volume(r.body);
  CAD_CHECK(v > 0.0 && std::fabs(v - exact) < 1e-4 * exact);
  // The end now has a hole loop: a point in the bore's opening is not on the face, one beside it is.
  CAD_CHECK(!ops::detail::find_access_face(r.body, kUp, Point3{50.0, 30.0, 20.0}, kTol).valid());
  CAD_CHECK(!ops::detail::find_access_face(r.body, kUp, Point3{55.0, 30.0, 20.0}, kTol).valid());
  CAD_CHECK(ops::detail::find_access_face(r.body, kUp, Point3{63.0, 30.0, 20.0}, kTol) == kEnd);
  // A second hole beside the bore, and one from below.
  const ops::RecessOpResult second = ops::round_hole(r.body, kUp, {63.0, 30.0}, 2.0, 5.0, kTol);
  CAD_CHECK(second.error == E::none && second.body.faces.size() == 7u && t::check_topology(second.body).empty());
  const ops::RecessOpResult under = ops::round_hole(r.body, kDown, {50.0, 30.0}, 3.0, 5.0, kTol);
  CAD_CHECK(under.error == E::none && under.face == kStart && t::check_topology(under.body).empty());
}

CAD_TEST(pockets_in_a_disc) {
  const t::Body b = boss();
  CAD_REQUIRE(b.faces.size() == 3u);
  const ops::RecessOpResult pocket = ops::rounded_pocket(b, kUp, {50.0, 30.0}, {20.0, 10.0}, 2.0, 5.0, kTol);
  CAD_REQUIRE(pocket.error == E::none);
  CAD_CHECK(pocket.face == kEnd && pocket.body.faces.size() == 12u);
  CAD_CHECK(t::check_topology(pocket.body).empty() && t::check_geometry(pocket.body).empty());
  const ops::RecessOpResult slot = ops::slot_pocket(b, kUp, {50.0, 30.0}, {24.0, 6.0}, 4.0, kTol);
  CAD_REQUIRE(slot.error == E::none);
  CAD_CHECK(slot.face == kEnd && slot.body.faces.size() == 8u && t::check_topology(slot.body).empty());
}

CAD_TEST(refused) {
  const t::Body b = boss();
  CAD_REQUIRE(b.faces.size() == 3u);
  // Centred off the end: no face holds the center.
  const ops::RecessOpResult off = ops::round_hole(b, kUp, {80.0, 30.0}, 2.0, 5.0, kTol);
  CAD_CHECK(off.error == E::no_face && off.body.faces.empty());
  // Centred on the end but reaching the rim: the placement check refuses, and names the rim.
  const ops::RecessOpResult rim = ops::round_hole(b, kUp, {66.0, 30.0}, 5.0, 5.0, kTol);
  CAD_CHECK(rim.error == E::placement && rim.placement.error == ops::PlacementError::crosses_edge &&
            rim.placement.index == 2u && rim.face == kEnd && rim.body.faces.empty());
  // Through the bottom.
  const ops::RecessOpResult through = ops::round_hole(b, kUp, {50.0, 30.0}, 3.0, 20.0, kTol);
  CAD_CHECK(through.error == E::placement && through.placement.error == ops::PlacementError::too_close);
}

CAD_TEST(a_plate) {
  const t::Body plate = ops::make_prism({Point3{0.0, 0.0, 0.0}, Point3{100.0, 0.0, 0.0}, Point3{100.0, 60.0, 0.0},
                                         Point3{0.0, 60.0, 0.0}},
                                        Vec3{0.0, 0.0, 20.0}, kTol)
                            .body;
  CAD_REQUIRE(plate.faces.size() == 6u);
  const t::FaceId top = t::make_handle<t::FaceTag>(0);
  CAD_CHECK(ops::detail::find_access_face(plate, kUp, Point3{50.0, 30.0, 20.0}, kTol) == top);
  CAD_CHECK(ops::detail::find_access_face(plate, kUp, Point3{1.0, 1.0, 20.0}, kTol) == top);
  CAD_CHECK(!ops::detail::find_access_face(plate, kUp, Point3{150.0, 30.0, 20.0}, kTol).valid());
  const ops::RecessOpResult hole = ops::round_hole(plate, kUp, {50.0, 30.0}, 3.0, 5.0, kTol);
  CAD_REQUIRE(hole.error == E::none);
  // The hole's floor is a disc facing +Z, but it is not at the body's top level, so a later op from
  // above still finds the plate's top and not the floor.
  CAD_CHECK(ops::detail::find_access_face(hole.body, kUp, Point3{80.0, 30.0, 20.0}, kTol) == top);
  CAD_CHECK(!ops::detail::find_access_face(hole.body, kUp, Point3{50.0, 30.0, 20.0}, kTol).valid());
  CAD_CHECK(!ops::detail::find_access_face(hole.body, kUp, Point3{52.9, 30.0, 20.0}, kTol).valid());
  CAD_CHECK(ops::detail::find_access_face(hole.body, kUp, Point3{53.1, 30.0, 20.0}, kTol) == top);
  // A hole centred in the earlier hole's opening: no face, where it used to be a placement error.
  CAD_CHECK(ops::round_hole(hole.body, kUp, {50.0, 30.0}, 1.0, 1.0, kTol).error == E::no_face);
  // The helper: the top's outer loop has four coedges; the hole's opening is a circle loop.
  CAD_CHECK(!ops::detail::circle_loop_edge(hole.body, t::at(hole.body, top).first_loop).valid());
  CAD_CHECK(ops::detail::circle_loop_edge(hole.body, hole.topo.top_loop) == hole.topo.top_edges[0]);
}
