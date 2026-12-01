// round_hole_through_test.cpp — acceptance tests for T-433: round_hole_through, a round hole from the
// access face through to the exit face (cad/ops/recess_op.hpp; D-065).
//
// - a block from the top, the bottom and the front: the exit and depth, the body exactly what
//   find_exit_face, check_through_recess and add_through_recess make, valid, one wall, no floor;
// - onto the floor of a round recess cut from below;
// - refusals in recess_op's order, then no_exit, then through_placement with the check's result; the
//   error names.
#include "cad/ops/recess_op.hpp"
#include "cad_test.hpp"

#include <array>
#include <cmath>
#include <numbers>

#include "cad/geom/plane.hpp"
#include "cad/geom/ring2.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/mesh/part_mesh.hpp"
#include "cad/ops/error_names.hpp"
#include "cad/ops/stock.hpp"
#include "cad/ops/through_check.hpp"
#include "cad/ops/through_exit.hpp"
#include "cad/ops/through_recess.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"

namespace o = cad::ops;
namespace t = cad::topo;
namespace g = cad::geom;
namespace m = cad::math;
using E = o::RecessOpError;

namespace {

constexpr double kTol = 1e-6;

t::Body block() { return o::make_stock({100.0, 60.0, 20.0}, kTol).body; }

t::FaceId face_at(const t::Body& b, m::Vec3 n, m::Point3 p) { return o::detail::find_access_face(b, n, p, kTol); }

bool valid(const t::Body& b) { return t::check_topology(b).empty() && t::check_geometry(b).empty(); }

double volume(const t::Body& b) {
  const cad::mesh::PartMesh pm = cad::mesh::part_mesh(b);
  return pm.ok ? cad::mesh::mesh_volume(pm.mesh) : -1.0;
}

bool same(double a, double b) { return !(a < b) && !(a > b); }

std::size_t alive_faces(const t::Body& b) {
  std::size_t n = 0;
  for (const t::Face& f : b.faces)
    if (f.alive) ++n;
  return n;
}

}  // namespace

CAD_TEST(from_the_top) {
  const t::Body b = block();
  const o::RecessOpResult r = o::round_hole_through(b, m::Vec3{0, 0, 1}, {50.0, 30.0}, 3.0, kTol);
  CAD_REQUIRE(r.error == E::none);
  const t::FaceId top = face_at(b, m::Vec3{0, 0, 1}, m::Point3{50, 30, 20});
  const t::FaceId bottom = face_at(b, m::Vec3{0, 0, -1}, m::Point3{50, 30, 0});
  CAD_CHECK(r.face == top && r.exit == bottom && same(r.depth, 20.0));
  CAD_CHECK(valid(r.body) && alive_faces(r.body) == 7u);
  CAD_CHECK(r.topo.walls.size() == 1u && !t::at(r.body, r.topo.floor).alive);
  CAD_CHECK(std::fabs(volume(r.body) - (120000.0 - std::numbers::pi * 9.0 * 20.0)) < 1.5);
  // Exactly the three steps by hand.
  t::Body by_hand = b;
  const g::Plane P = b.planes[t::at(b, top).surface.index];
  const std::array<double, 2> c = g::project(P, m::Point3{50, 30, 20});
  const g::Ring ring = g::circle_ring(g::Point2{c[0], c[1]}, 3.0).ring;
  const o::ExitFace ex = o::find_exit_face(b, top, ring, kTol);
  CAD_REQUIRE(ex.face == bottom);
  CAD_REQUIRE(o::check_through_recess(b, top, ring, ex.face, ex.depth, kTol).error == o::ThroughCheckError::none);
  CAD_REQUIRE(o::add_through_recess(by_hand, top, ring, ex.face, ex.depth).error == o::ThroughError::none);
  CAD_CHECK(by_hand.faces.size() == r.body.faces.size() && by_hand.edges.size() == r.body.edges.size());
  CAD_CHECK(same(volume(by_hand), volume(r.body)));
  // The input body is not touched.
  CAD_CHECK(alive_faces(b) == 6u);
}

CAD_TEST(other_sides) {
  const t::Body b = block();
  // From the bottom: out of the top.
  const o::RecessOpResult up = o::round_hole_through(b, m::Vec3{0, 0, -1}, {50.0, 30.0}, 3.0, kTol);
  CAD_REQUIRE(up.error == E::none);
  CAD_CHECK(up.exit == face_at(b, m::Vec3{0, 0, 1}, m::Point3{50, 30, 20}) && same(up.depth, 20.0) && valid(up.body));
  // From the front (-Y), centred at x = 50, z = 10: out of the back, 60 deep.
  const o::RecessOpResult across = o::round_hole_through(b, m::Vec3{0, -1, 0}, {50.0, 10.0}, 3.0, kTol);
  CAD_REQUIRE(across.error == E::none);
  CAD_CHECK(across.exit == face_at(b, m::Vec3{0, 1, 0}, m::Point3{50, 60, 10}) && same(across.depth, 60.0) &&
            valid(across.body));
  CAD_CHECK(std::fabs(volume(across.body) - (120000.0 - std::numbers::pi * 9.0 * 60.0)) < 4.0);
}

CAD_TEST(onto_a_recess_floor) {
  const o::RecessOpResult below = o::round_hole(block(), m::Vec3{0, 0, -1}, {50.0, 30.0}, 10.0, 5.0, kTol);
  CAD_REQUIRE(below.error == E::none);
  const o::RecessOpResult r = o::round_hole_through(below.body, m::Vec3{0, 0, 1}, {50.0, 30.0}, 3.0, kTol);
  CAD_REQUIRE(r.error == E::none);
  CAD_CHECK(r.exit == below.topo.floor && same(r.depth, 15.0) && valid(r.body));
}

CAD_TEST(refusals) {
  const t::Body b = block();
  const m::Vec3 up{0, 0, 1};
  CAD_CHECK(o::round_hole_through(b, up, {50.0, 30.0}, 3.0, 0.0).error == E::bad_tolerance);
  CAD_CHECK(o::round_hole_through(b, m::Vec3{0, 0.6, 0.8}, {50.0, 30.0}, 3.0, kTol).error == E::bad_access);
  {
    const o::RecessOpResult r = o::round_hole_through(b, up, {50.0, 30.0}, 0.0, kTol);
    CAD_CHECK(r.error == E::ring && r.ring == g::RingError::bad_radius);
  }
  CAD_CHECK(o::round_hole_through(t::Body{}, up, {50.0, 30.0}, 3.0, kTol).error == E::no_vertices);
  CAD_CHECK(o::round_hole_through(b, up, {150.0, 30.0}, 3.0, kTol).error == E::no_face);
  {
    // Too near the side: the access face's own condition, inside through_placement.
    const o::RecessOpResult r = o::round_hole_through(b, up, {2.0, 30.0}, 3.0, kTol);
    CAD_CHECK(r.error == E::through_placement && r.through.error == o::ThroughCheckError::face &&
              r.through.face.error == o::PlacementError::crosses_edge && r.body.faces.empty());
  }
  {
    // A small recess from below in the hole's column: in the way.
    const o::RecessOpResult below = o::round_hole(b, m::Vec3{0, 0, -1}, {50.0, 30.0}, 2.0, 5.0, kTol);
    CAD_REQUIRE(below.error == E::none);
    const o::RecessOpResult r = o::round_hole_through(below.body, up, {50.0, 30.0}, 3.0, kTol);
    CAD_CHECK(r.error == E::through_placement && r.through.face.error == o::PlacementError::too_close &&
              same(r.depth, 20.0) && r.exit.valid());
  }
  {
    // The ring's point on the rim of a recess from below: no face to come out of.
    const o::RecessOpResult below = o::round_hole(b, m::Vec3{0, 0, -1}, {50.0, 30.0}, 3.0, 5.0, kTol);
    CAD_REQUIRE(below.error == E::none);
    const o::RecessOpResult r = o::round_hole_through(below.body, up, {50.0, 30.0}, 3.0, kTol);
    CAD_CHECK(r.error == E::no_exit && r.face.valid() && !r.exit.valid());
  }
}

CAD_TEST(error_names) {
  CAD_CHECK(o::error_name(E::clockwise_arc) == "clockwise_arc");
  CAD_CHECK(o::error_name(E::no_exit) == "no_exit");
  CAD_CHECK(o::error_name(E::through_placement) == "through_placement");
  CAD_CHECK(o::error_name(E::through_build) == "through_build");
  CAD_CHECK(o::error_name(static_cast<E>(static_cast<int>(E::through_build) + 1)) == "unknown");
}
