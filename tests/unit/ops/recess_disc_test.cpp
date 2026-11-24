// recess_disc_test.cpp — acceptance tests for T-262: check_recess on a disc — a planar face whose
// outer loop is one closed circle, the end of a round boss (cad/ops/recess_check.hpp).
//
// The body: a cylinder of radius 20 about (50, 30), 20 high (make_cylinder_solid); face 2 is its
// end, face 0 its wall, face 1 its start; edge 2 is the end's rim.
//
// - a recess whose padded box is inside the rim circle passes, anywhere on the disc; one whose box
//   reaches the circle is refused at the rim edge, on the tolerance boundary too;
// - the wall does not stop a recess (it is the boss's own side, and the recess stays inside it),
//   but the start face still does: a recess through the bottom is too_close;
// - a bored spacer: the hole is cut and the body is a valid solid of the right volume; a second
//   recess is then judged against the first hole's rim as on any face;
// - a pocket cut into the disc: its opening is a hole of the face, as on any face;
// - the helpers rim_edge and rim_wall: a disc, a face that is no disc, a hole's floor (a disc
//   whose rim leads to a reversed wall, which is not skipped: its recess is still refused);
// - a rectangular plate is judged exactly as before.
#include "cad/ops/recess_check.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstdint>

#include "cad/geom/plane.hpp"
#include "cad/geom/ring2.hpp"
#include "cad/math/point2.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec2.hpp"
#include "cad/math/vec3.hpp"
#include "cad/mesh/curved_mesh.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/ops/cylinder_solid.hpp"
#include "cad/ops/prism.hpp"
#include "cad/ops/recess.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"

namespace t = cad::topo;
namespace g = cad::geom;
namespace ops = cad::ops;
using cad::math::Point2;
using cad::math::Point3;
using cad::math::Vec2;
using cad::math::Vec3;
using E = ops::PlacementError;

namespace {

const double kTol = 1e-6;
const double kPi = 3.14159265358979323846;
const t::FaceId kWall = t::make_handle<t::FaceTag>(0);
const t::FaceId kStart = t::make_handle<t::FaceTag>(1);
const t::FaceId kEnd = t::make_handle<t::FaceTag>(2);
const t::EdgeId kRim = t::make_handle<t::EdgeTag>(2);

t::Body boss(const g::Plane& base = g::Plane{}) {
  ops::CylinderSolidBuild c = ops::make_cylinder_solid(base, 50.0, 30.0, 20.0, 20.0, kTol);
  return c.error == ops::CylinderSolidError::none ? std::move(c.body) : t::Body{};
}

g::Ring hole(double x, double y, double r) { return g::circle_ring(Point2{x, y}, r).ring; }

bool is(const ops::PlacementCheck& c, E e, std::uint32_t index = 0) { return c.error == e && c.index == index; }

double volume(const t::Body& b) {
  const cad::mesh::CurvedMesh cm = cad::mesh::mesh_body(b, 512);
  if (cm.error != cad::mesh::CurvedMeshError::none || !cad::mesh::is_closed_oriented(cm.mesh)) return -1.0;
  return cad::mesh::mesh_volume(cm.mesh);
}

}  // namespace

CAD_TEST(inside_the_rim) {
  const t::Body b = boss();
  CAD_REQUIRE(b.faces.size() == 3u);
  // In the middle, off centre, and close to the rim: the far corner of the hole's box (r = 2 at
  // (62, 42) gives (64, 44)) is 19.8 from the axis.
  CAD_CHECK(is(ops::check_recess(b, kEnd, hole(50.0, 30.0, 3.0), 5.0, kTol), E::none));
  CAD_CHECK(is(ops::check_recess(b, kEnd, hole(58.0, 30.0, 2.0), 5.0, kTol), E::none));
  CAD_CHECK(is(ops::check_recess(b, kEnd, hole(62.0, 42.0, 2.0), 5.0, kTol), E::none));
  CAD_CHECK(is(ops::check_recess(b, kEnd, hole(38.0, 18.0, 2.0), 5.0, kTol), E::none));
  // A pocket: a rounded rectangle 20 x 10 about the centre (its box's corners are 11.2 out).
  CAD_CHECK(is(ops::check_recess(b, kEnd, g::rounded_rect_ring(Point2{50.0, 30.0}, Vec2{20.0, 10.0}, 2.0).ring, 5.0, kTol),
               E::none));
  // Reaching the circle: refused at the rim edge. Off the disc entirely, across it, and with only
  // the box's corner outside (the hole itself, r = 2 at (63, 43), ends 20.4 - 2 = 18.4 out — the
  // test is on the box, so it is conservative).
  CAD_CHECK(is(ops::check_recess(b, kEnd, hole(80.0, 30.0, 2.0), 5.0, kTol), E::crosses_edge, kRim.index));
  CAD_CHECK(is(ops::check_recess(b, kEnd, hole(69.0, 30.0, 2.0), 5.0, kTol), E::crosses_edge, kRim.index));
  CAD_CHECK(is(ops::check_recess(b, kEnd, hole(63.0, 43.0, 2.0), 5.0, kTol), E::crosses_edge, kRim.index));
  CAD_CHECK(is(ops::check_recess(b, kEnd, hole(50.0, 30.0, 25.0), 5.0, kTol), E::crosses_edge, kRim.index));
  // The tolerance boundary along +X: the box's corners are at (cx + r + tol, 30 +- (r + tol)). With
  // r = 3 the corner is inside the circle while cx + 3 + tol < 50 + sqrt(400 - (3 + tol)^2).
  const double reach = std::sqrt(400.0 - (3.0 + kTol) * (3.0 + kTol));
  CAD_CHECK(is(ops::check_recess(b, kEnd, hole(50.0 + reach - 3.0 - 3.0 * kTol, 30.0, 3.0), 5.0, kTol), E::none));
  CAD_CHECK(is(ops::check_recess(b, kEnd, hole(50.0 + reach - 3.0 + 1.0 * kTol, 30.0, 3.0), 5.0, kTol), E::crosses_edge,
               kRim.index));
  // The padding counts: half a tol inside that limit the hole's own box would fit, the padded one
  // does not.
  CAD_CHECK(is(ops::check_recess(b, kEnd, hole(50.0 + reach - 3.0 - 0.5 * kTol, 30.0, 3.0), 5.0, kTol), E::crosses_edge,
               kRim.index));
}

CAD_TEST(the_wall_and_the_start) {
  const t::Body b = boss();
  CAD_REQUIRE(b.faces.size() == 3u);
  // The wall's box is the whole boss, yet it does not stop a recess: almost through is fine.
  CAD_CHECK(is(ops::check_recess(b, kEnd, hole(50.0, 30.0, 3.0), 19.0, kTol), E::none));
  CAD_CHECK(is(ops::check_recess(b, kEnd, hole(62.0, 42.0, 2.0), 19.9, kTol), E::none));
  // Through the bottom: the start face is in the way.
  CAD_CHECK(is(ops::check_recess(b, kEnd, hole(50.0, 30.0, 3.0), 20.0, kTol), E::too_close, kStart.index));
  CAD_CHECK(is(ops::check_recess(b, kEnd, hole(50.0, 30.0, 3.0), 30.0, kTol), E::too_close, kStart.index));
  // The start face is a disc too (its normal points down, so its ring coordinates are its own
  // plane's): a recess into it from below passes, and through the top it is stopped by the end.
  const g::Plane& sp = b.planes[t::at(b, kStart).surface.index];
  const Point3 c{50.0, 30.0, 0.0};
  const double su = cad::math::dot(c - sp.origin, sp.x_dir), sv = cad::math::dot(c - sp.origin, sp.y_dir);
  CAD_CHECK(is(ops::check_recess(b, kStart, hole(su, sv, 3.0), 5.0, kTol), E::none));
  CAD_CHECK(is(ops::check_recess(b, kStart, hole(su, sv, 3.0), 20.0, kTol), E::too_close, kEnd.index));
  // The wall itself is not planar.
  CAD_CHECK(ops::check_recess(b, kWall, hole(50.0, 30.0, 3.0), 5.0, kTol).error == E::not_planar);
}

CAD_TEST(a_bored_spacer) {
  t::Body b = boss();
  CAD_REQUIRE(b.faces.size() == 3u);
  CAD_REQUIRE(is(ops::check_recess(b, kEnd, hole(50.0, 30.0, 8.0), 12.0, kTol), E::none));
  const ops::RecessBuild bore = ops::add_recess(b, kEnd, hole(50.0, 30.0, 8.0), 12.0);
  CAD_REQUIRE(bore.error == ops::RecessError::none);
  CAD_CHECK(b.faces.size() == 5u && t::check_topology(b).empty() && t::check_geometry(b).empty());
  const double exact = kPi * (400.0 * 20.0 - 64.0 * 12.0);
  const double v = volume(b);
  CAD_CHECK(v > 0.0 && std::fabs(v - exact) < 1e-4 * exact);
  // A second hole is judged against the bore's rim as on any face (its whole circle's box,
  // 42 .. 58), and against the outer rim as before.
  CAD_CHECK(ops::check_recess(b, kEnd, hole(52.0, 30.0, 1.0), 3.0, kTol).error == E::crosses_edge);
  CAD_CHECK(is(ops::check_recess(b, kEnd, hole(63.0, 30.0, 2.0), 3.0, kTol), E::none));
  CAD_CHECK(is(ops::check_recess(b, kEnd, hole(69.0, 30.0, 2.0), 3.0, kTol), E::crosses_edge, kRim.index));
  // From below, into the start face under the bore (whose floor is at z = 8): short of it passes,
  // into it is stopped by the bore's wall — a cylinder, but not this disc's own wall.
  {
    const g::Plane& sp = b.planes[t::at(b, kStart).surface.index];
    const Point3 c{50.0, 30.0, 0.0};
    const double su = cad::math::dot(c - sp.origin, sp.x_dir), sv = cad::math::dot(c - sp.origin, sp.y_dir);
    CAD_CHECK(is(ops::check_recess(b, kStart, hole(su, sv, 3.0), 7.9, kTol), E::none));
    CAD_CHECK(is(ops::check_recess(b, kStart, hole(su, sv, 3.0), 8.5, kTol), E::too_close, bore.topo.walls[0].index));
  }
  // The bore's floor is a disc as well, but its rim leads to the bore's wall, which is reversed
  // (the material is outside it): that wall is not skipped, so a recess in the floor is refused
  // as it was before this task.
  CAD_CHECK(ops::detail::rim_edge(b, bore.topo.floor).valid());
  CAD_CHECK(!ops::detail::rim_wall(b, bore.topo.floor, ops::detail::rim_edge(b, bore.topo.floor)).valid());
  CAD_CHECK(ops::check_recess(b, bore.topo.floor, hole(50.0, 30.0, 2.0), 3.0, kTol).error == E::too_close);
}

CAD_TEST(a_pocket_in_the_disc) {
  // A rounded pocket 20 x 10 in the middle of the end. Its opening is a hole loop of the disc: a
  // recess inside the opening is off the face, one beside the pocket is on it.
  t::Body b = boss();
  CAD_REQUIRE(b.faces.size() == 3u);
  const ops::RecessBuild pocket = ops::add_recess(b, kEnd, g::rounded_rect_ring(Point2{50.0, 30.0}, Vec2{20.0, 10.0}, 2.0).ring, 5.0);
  CAD_REQUIRE(pocket.error == ops::RecessError::none);
  CAD_CHECK(t::check_topology(b).empty() && t::check_geometry(b).empty());
  CAD_CHECK(is(ops::check_recess(b, kEnd, hole(50.0, 30.0, 1.0), 3.0, kTol), E::outside_face, pocket.topo.top_loop.index));
  CAD_CHECK(is(ops::check_recess(b, kEnd, hole(50.0, 43.0, 2.0), 3.0, kTol), E::none));
  CAD_CHECK(ops::check_recess(b, kEnd, hole(50.0, 36.0, 2.0), 3.0, kTol).error == E::crosses_edge);
}

CAD_TEST(helpers) {
  const t::Body b = boss();
  CAD_REQUIRE(b.faces.size() == 3u);
  CAD_CHECK(ops::detail::rim_edge(b, kEnd) == kRim);
  CAD_CHECK(ops::detail::rim_edge(b, kStart) == t::make_handle<t::EdgeTag>(0));
  // The wall's loop has four coedges: no disc.
  CAD_CHECK(!ops::detail::rim_edge(b, kWall).valid());
  CAD_CHECK(ops::detail::rim_wall(b, kEnd, kRim) == kWall);
  CAD_CHECK(ops::detail::rim_wall(b, kStart, t::make_handle<t::EdgeTag>(0)) == kWall);
  CAD_CHECK(!ops::detail::rim_wall(b, kEnd, t::EdgeId{}).valid());
  // A rectangular plate: no face of it is a disc.
  const t::Body plate = ops::make_prism({Point3{0.0, 0.0, 0.0}, Point3{100.0, 0.0, 0.0}, Point3{100.0, 60.0, 0.0},
                                         Point3{0.0, 60.0, 0.0}},
                                        Vec3{0.0, 0.0, 20.0}, kTol)
                            .body;
  CAD_REQUIRE(plate.faces.size() == 6u);
  for (std::uint32_t f = 0; f < 6u; ++f) CAD_CHECK(!ops::detail::rim_edge(plate, t::make_handle<t::FaceTag>(f)).valid());
  // ... and it is judged as before: on the face, over an edge, off it, through it.
  const t::FaceId top = t::make_handle<t::FaceTag>(0);
  CAD_CHECK(is(ops::check_recess(plate, top, hole(50.0, 30.0, 3.0), 5.0, kTol), E::none));
  CAD_CHECK(ops::check_recess(plate, top, hole(1.0, 30.0, 3.0), 5.0, kTol).error == E::crosses_edge);
  CAD_CHECK(ops::check_recess(plate, top, hole(150.0, 30.0, 3.0), 5.0, kTol).error == E::outside_face);
  CAD_CHECK(ops::check_recess(plate, top, hole(50.0, 30.0, 3.0), 20.0, kTol).error == E::too_close);
}

CAD_TEST(on_another_plane) {
  // The boss on a plane facing +X whose frame origin is away from the world origin.
  const g::Plane base{Point3{5.0, 100.0, -40.0}, Vec3{0.0, 1.0, 0.0}, Vec3{0.0, 0.0, 1.0}, Vec3{1.0, 0.0, 0.0}};
  const t::Body b = boss(base);
  CAD_REQUIRE(b.faces.size() == 3u);
  CAD_CHECK(is(ops::check_recess(b, kEnd, hole(50.0, 30.0, 3.0), 19.0, kTol), E::none));
  CAD_CHECK(is(ops::check_recess(b, kEnd, hole(62.0, 42.0, 2.0), 5.0, kTol), E::none));
  CAD_CHECK(is(ops::check_recess(b, kEnd, hole(69.0, 30.0, 2.0), 5.0, kTol), E::crosses_edge, kRim.index));
  CAD_CHECK(is(ops::check_recess(b, kEnd, hole(50.0, 30.0, 3.0), 20.0, kTol), E::too_close, kStart.index));
}
