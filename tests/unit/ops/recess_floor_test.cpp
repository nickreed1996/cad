// recess_floor_test.cpp — acceptance tests for T-298: a recess in the floor of a round hole
// (cad/ops/recess_check.hpp, detail::rim_wall) — a stepped hole, the shape of a counterbore.
//
// The body: a round boss about (50, 30), radius 20, z 0..20, with a bore of radius 8 cut 12 deep
// into its end, so the bore's floor is a disc at z = 8 whose rim leads to the bore's wall — a
// REVERSED cylinder that rises from the floor.
//
// - rim_wall of the floor is the bore's wall, and a recess inside the floor's rim passes;
// - the rim is still the rim (crosses_edge), and the far face still stops a recess that goes
//   through (too_close);
// - cut it: a valid body with the right volume; and a third step into the new floor;
// - the boss's own end is judged as before.
#include "cad/ops/recess_check.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstdint>
#include <utility>

#include "cad/geom/plane.hpp"
#include "cad/geom/ring2.hpp"
#include "cad/math/point2.hpp"
#include "cad/mesh/curved_mesh.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/ops/cylinder_solid.hpp"
#include "cad/ops/recess.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"

namespace t = cad::topo;
namespace g = cad::geom;
namespace ops = cad::ops;
using cad::math::Point2;
using E = ops::PlacementError;

namespace {

const double kTol = 1e-6;
const double kPi = 3.14159265358979323846;
const t::FaceId kStart = t::make_handle<t::FaceTag>(1);
const t::FaceId kEnd = t::make_handle<t::FaceTag>(2);

t::Body boss() {
  ops::CylinderSolidBuild c = ops::make_cylinder_solid(g::Plane{}, 50.0, 30.0, 20.0, 20.0, kTol);
  return c.error == ops::CylinderSolidError::none ? std::move(c.body) : t::Body{};
}

g::Ring hole(double x, double y, double r) { return g::circle_ring(Point2{x, y}, r).ring; }

bool is(const ops::PlacementCheck& c, E e, std::uint32_t index = 0) { return c.error == e && c.index == index; }

double volume(const t::Body& b) {
  const cad::mesh::CurvedMesh cm = cad::mesh::mesh_body(b, 512);
  if (cm.error != cad::mesh::CurvedMeshError::none || !cad::mesh::is_closed_oriented(cm.mesh)) return -1.0;
  return cad::mesh::mesh_volume(cm.mesh);
}

t::FaceId wall_of(const t::Body& b, t::FaceId f) { return ops::detail::rim_wall(b, f, ops::detail::rim_edge(b, f)); }

}  // namespace

CAD_TEST(a_recess_in_the_floor_of_a_bore) {
  t::Body b = boss();
  CAD_REQUIRE(b.faces.size() == 3u);
  const ops::RecessBuild bore = ops::add_recess(b, kEnd, hole(50.0, 30.0, 8.0), 12.0);
  CAD_REQUIRE(bore.error == ops::RecessError::none && bore.topo.walls.size() == 1u);
  const t::FaceId floor = bore.topo.floor;
  const t::EdgeId rim = ops::detail::rim_edge(b, floor);
  CAD_REQUIRE(rim.valid() && t::at(b, bore.topo.walls[0]).reversed);
  CAD_CHECK(wall_of(b, floor) == bore.topo.walls[0]);
  // Inside the rim (radius 8): in the middle, and off centre — the far corner of the padded box
  // of a radius-2 hole at (53, 30) is 5.39 from the axis.
  CAD_CHECK(is(ops::check_recess(b, floor, hole(50.0, 30.0, 4.0), 5.0, kTol), E::none));
  CAD_CHECK(is(ops::check_recess(b, floor, hole(53.0, 30.0, 2.0), 5.0, kTol), E::none));
  CAD_CHECK(is(ops::check_recess(b, floor, hole(50.0, 30.0, 4.0), 7.9, kTol), E::none));
  // The rim is still the rim.
  CAD_CHECK(is(ops::check_recess(b, floor, hole(54.0, 30.0, 4.0), 5.0, kTol), E::crosses_edge, rim.index));
  CAD_CHECK(is(ops::check_recess(b, floor, hole(50.0, 30.0, 8.0), 5.0, kTol), E::crosses_edge, rim.index));
  // The floor is at z = 8: a recess 8 deep would come out of the start face.
  CAD_CHECK(is(ops::check_recess(b, floor, hole(50.0, 30.0, 4.0), 8.0, kTol), E::too_close, kStart.index));
  CAD_CHECK(is(ops::check_recess(b, floor, hole(50.0, 30.0, 4.0), 30.0, kTol), E::too_close, kStart.index));
  // The boss's own end, beside the bore, is judged as before.
  CAD_CHECK(is(ops::check_recess(b, kEnd, hole(63.0, 30.0, 2.0), 3.0, kTol), E::none));
  CAD_CHECK(ops::check_recess(b, kEnd, hole(52.0, 30.0, 1.0), 3.0, kTol).error == E::crosses_edge);
}

CAD_TEST(cut_it) {
  t::Body b = boss();
  const ops::RecessBuild bore = ops::add_recess(b, kEnd, hole(50.0, 30.0, 8.0), 12.0);
  CAD_REQUIRE(bore.error == ops::RecessError::none);
  CAD_REQUIRE(ops::check_recess(b, bore.topo.floor, hole(50.0, 30.0, 4.0), 5.0, kTol).error == E::none);
  const ops::RecessBuild step = ops::add_recess(b, bore.topo.floor, hole(50.0, 30.0, 4.0), 5.0);
  CAD_REQUIRE(step.error == ops::RecessError::none && step.topo.walls.size() == 1u);
  CAD_CHECK(b.faces.size() == 7u && t::check_topology(b).empty() && t::check_geometry(b).empty());
  double exact = kPi * (400.0 * 20.0 - 64.0 * 12.0 - 16.0 * 5.0);
  double v = volume(b);
  CAD_CHECK(v > 0.0 && std::fabs(v - exact) < 1e-4 * exact);
  // The new floor (z = 3) is a disc too, and takes a third step.
  CAD_CHECK(wall_of(b, step.topo.floor) == step.topo.walls[0]);
  CAD_CHECK(is(ops::check_recess(b, step.topo.floor, hole(50.0, 30.0, 2.0), 2.0, kTol), E::none));
  CAD_CHECK(is(ops::check_recess(b, step.topo.floor, hole(50.0, 30.0, 2.0), 3.0, kTol), E::too_close, kStart.index));
  CAD_REQUIRE(ops::add_recess(b, step.topo.floor, hole(50.0, 30.0, 2.0), 2.0).error == ops::RecessError::none);
  CAD_CHECK(b.faces.size() == 9u && t::check_topology(b).empty() && t::check_geometry(b).empty());
  exact -= kPi * 4.0 * 2.0;
  v = volume(b);
  CAD_CHECK(v > 0.0 && std::fabs(v - exact) < 1e-4 * exact);
  // The first floor is now a ring: what is left of it still refuses a recess across its hole.
  CAD_CHECK(ops::check_recess(b, bore.topo.floor, hole(50.0, 30.0, 6.0), 1.0, kTol).error != E::none);
}
