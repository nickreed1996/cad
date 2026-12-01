// through_recess_test.cpp — acceptance tests for T-432: add_through_recess, a recess cut down to the
// exit face and its floor merged into it (cad/ops/through_recess.hpp; D-065 point 4).
//
// - a block: one hole, then a second; a hole landing on the floor of a round recess cut from below:
//   the bodies are valid, the floor is dead, the exit has one more loop (the last), the walls are
//   alive, the mesh volume is the exact one within the mesher's chords;
// - refusals before anything changes: a bad exit, the exit being the face, a recess error.
#include "cad/ops/through_recess.hpp"
#include "cad_test.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <vector>

#include "cad/geom/plane.hpp"
#include "cad/geom/ring2.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/mesh/part_mesh.hpp"
#include "cad/ops/recess_op.hpp"
#include "cad/ops/stock.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"

namespace o = cad::ops;
namespace t = cad::topo;
namespace g = cad::geom;
namespace m = cad::math;

namespace {

constexpr double kTol = 1e-6;
constexpr double kPi = std::numbers::pi;

t::Body block() { return o::make_stock({100.0, 60.0, 20.0}, kTol).body; }

t::FaceId face_at(const t::Body& b, m::Vec3 n, m::Point3 p) { return o::detail::find_access_face(b, n, p, kTol); }

g::Ring ring_on(const t::Body& b, t::FaceId f, double x, double y, double z, double r) {
  const g::Plane P = b.planes[t::at(b, f).surface.index];
  const std::array<double, 2> c = g::project(P, m::Point3{x, y, z});
  return g::circle_ring(g::Point2{c[0], c[1]}, r).ring;
}

std::size_t loops(const t::Body& b, t::FaceId f) {
  std::size_t n = 0;
  for (t::LoopId l = t::at(b, f).first_loop; l.valid(); l = t::at(b, l).next) ++n;
  return n;
}

t::LoopId last_loop(const t::Body& b, t::FaceId f) {
  t::LoopId l = t::at(b, f).first_loop;
  while (l.valid() && t::at(b, l).next.valid()) l = t::at(b, l).next;
  return l;
}

std::size_t alive_faces(const t::Body& b) {
  std::size_t n = 0;
  for (const t::Face& f : b.faces)
    if (f.alive) ++n;
  return n;
}

bool valid(const t::Body& b) { return t::check_topology(b).empty() && t::check_geometry(b).empty(); }

double volume(const t::Body& b) {
  const cad::mesh::PartMesh pm = cad::mesh::part_mesh(b);
  return pm.ok ? cad::mesh::mesh_volume(pm.mesh) : -1.0;
}

}  // namespace

CAD_TEST(holes_through_a_block) {
  t::Body b = block();
  const t::FaceId top = face_at(b, m::Vec3{0, 0, 1}, m::Point3{50, 30, 20});
  const t::FaceId bottom = face_at(b, m::Vec3{0, 0, -1}, m::Point3{50, 30, 0});
  CAD_REQUIRE(top.valid() && bottom.valid() && loops(b, bottom) == 1u);
  const o::ThroughBuild r = o::add_through_recess(b, top, ring_on(b, top, 50, 30, 20, 3), bottom, 20.0);
  CAD_REQUIRE(r.error == o::ThroughError::none && r.recess == o::RecessError::none);
  CAD_CHECK(valid(b));
  CAD_CHECK(!t::at(b, r.topo.floor).alive);
  CAD_CHECK(r.topo.walls.size() == 1u && t::at(b, r.topo.walls[0]).alive);
  CAD_CHECK(loops(b, bottom) == 2u && r.exit_loop == last_loop(b, bottom) && t::at(b, r.exit_loop).face == bottom);
  CAD_CHECK(loops(b, top) == 2u);
  CAD_CHECK(alive_faces(b) == 7u);
  CAD_CHECK(std::fabs(volume(b) - (120000.0 - kPi * 9.0 * 20.0)) < 1.5);
  // A second hole, smaller, elsewhere: the bottom has three loops, the new one last.
  const o::ThroughBuild s = o::add_through_recess(b, top, ring_on(b, top, 20, 20, 20, 2.5), bottom, 20.0);
  CAD_REQUIRE(s.error == o::ThroughError::none);
  CAD_CHECK(valid(b) && loops(b, bottom) == 3u && s.exit_loop == last_loop(b, bottom));
  CAD_CHECK(alive_faces(b) == 8u);
  CAD_CHECK(std::fabs(volume(b) - (120000.0 - kPi * 9.0 * 20.0 - kPi * 6.25 * 20.0)) < 3.0);
}

CAD_TEST(onto_a_recess_floor) {
  // A 10 mm recess 5 deep cut from below: a 3 mm hole from the top lands on its floor, 15 down.
  const o::RecessOpResult rr = o::round_hole(block(), m::Vec3{0, 0, -1}, {50.0, 30.0}, 10.0, 5.0, kTol);
  CAD_REQUIRE(rr.error == o::RecessOpError::none);
  t::Body b = rr.body;
  const t::FaceId floor = rr.topo.floor;
  const t::FaceId top = face_at(b, m::Vec3{0, 0, 1}, m::Point3{50, 30, 20});
  CAD_REQUIRE(loops(b, floor) == 1u);
  const o::ThroughBuild r = o::add_through_recess(b, top, ring_on(b, top, 50, 30, 20, 3), floor, 15.0);
  CAD_REQUIRE(r.error == o::ThroughError::none);
  CAD_CHECK(valid(b) && loops(b, floor) == 2u && r.exit_loop == last_loop(b, floor));
  CAD_CHECK(std::fabs(volume(b) - (120000.0 - kPi * 100.0 * 5.0 - kPi * 9.0 * 15.0)) < 5.0);  // 64 chords on a 10 mm circle: 2.5 mm^3
}

CAD_TEST(refusals) {
  const t::Body b0 = block();
  const t::FaceId top = face_at(b0, m::Vec3{0, 0, 1}, m::Point3{50, 30, 20});
  const t::FaceId bottom = face_at(b0, m::Vec3{0, 0, -1}, m::Point3{50, 30, 0});
  const g::Ring ring = ring_on(b0, top, 50, 30, 20, 3);
  const auto unchanged = [&b0](const t::Body& b) {
    return b.faces.size() == b0.faces.size() && b.edges.size() == b0.edges.size() &&
           b.vertices.size() == b0.vertices.size() && b.loops.size() == b0.loops.size() && alive_faces(b) == alive_faces(b0);
  };
  {
    t::Body b = b0;
    const o::ThroughBuild r = o::add_through_recess(b, top, ring, t::FaceId{}, 20.0);
    CAD_CHECK(r.error == o::ThroughError::bad_exit && unchanged(b));
  }
  {
    t::Body b = b0;
    t::at(b, bottom).alive = false;
    const o::ThroughBuild r = o::add_through_recess(b, top, ring, bottom, 20.0);
    CAD_CHECK(r.error == o::ThroughError::bad_exit && b.faces.size() == b0.faces.size());
  }
  {
    t::Body b = b0;
    const o::ThroughBuild r = o::add_through_recess(b, top, ring, top, 20.0);
    CAD_CHECK(r.error == o::ThroughError::same_face && unchanged(b));
  }
  {
    t::Body b = b0;
    const o::ThroughBuild r = o::add_through_recess(b, top, ring, bottom, -1.0);
    CAD_CHECK(r.error == o::ThroughError::recess && r.recess == o::RecessError::bad_depth && unchanged(b));
  }
  {
    t::Body b = b0;
    const o::ThroughBuild r = o::add_through_recess(b, top, g::Ring{}, bottom, 20.0);
    CAD_CHECK(r.error == o::ThroughError::recess && r.recess == o::RecessError::bad_ring && unchanged(b));
  }
}
