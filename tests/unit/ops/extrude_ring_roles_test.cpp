// extrude_ring_roles_test.cpp — acceptance tests for T-251: extrude_ring_roles
// (cad/ops/extrude_roles.hpp), the roles of the faces of a rounded rectangle extruded with
// make_ring_prism: "end", "start", "side[<side>]" for a plane side and "corner[<signs>]" for a
// cylinder side.
//
// - on the XY plane, the YZ plane and the ZX plane: every face's role, in face order;
// - the names come from where the faces are in the world, not from the ring's own coordinates: a
//   base frame turned a quarter turn in its plane gives the same set of names on the same faces of
//   the world; a rectangle off the origin gives the same names;
// - a ring whose lines and arcs do not alternate (an L with one sharp corner): each cylinder is
//   named from its own arc, whichever position it has in the ring;
// - a ring with no arcs gives sides only; an empty body gives no roles.
#include "cad/ops/extrude_roles.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "cad/geom/plane.hpp"
#include "cad/geom/polygon_ring.hpp"
#include "cad/geom/ring2.hpp"
#include "cad/geom/rounded_polygon_ring.hpp"
#include "cad/math/point2.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/ops/ring_prism.hpp"
#include "cad/topo/body.hpp"

namespace g = cad::geom;
namespace o = cad::ops;
using cad::math::Point2;
using cad::math::Point3;
using cad::math::Vec3;
using Names = std::vector<std::string>;

namespace {

// The rounded rectangle centered at (cx, cy) in the base's coordinates, 40 x 20, corner radius 4,
// extruded 10 from `base`.
cad::topo::Body solid(const g::Plane& base, double cx, double cy) {
  const g::RingResult rr = g::rounded_rect_ring({cx, cy}, {40.0, 20.0}, 4.0);
  if (rr.error != g::RingError::none) return {};
  o::RingPrismBuild p = o::make_ring_prism(rr.ring, base, 10.0, 1e-6);
  return p.error == o::RingPrismError::none ? std::move(p.body) : cad::topo::Body{};
}

}  // namespace

CAD_TEST(on_the_xy_plane) {
  const cad::topo::Body b = solid(g::Plane{}, 50.0, 30.0);
  CAD_REQUIRE(b.faces.size() == 10u);
  // The ring starts on the bottom line and runs anticlockwise: line, corner, line, corner, ...
  CAD_CHECK(o::extrude_ring_roles(b, 2) == Names({"end", "start", "side[-Y]", "corner[+X-Y]", "side[+X]", "corner[+X+Y]",
                                                  "side[+Y]", "corner[-X+Y]", "side[-X]", "corner[-X-Y]"}));
  // Off to the other side of the origin: the same names — a corner is named by where it is on its
  // own rectangle, not by its coordinates.
  const cad::topo::Body far = solid(g::Plane{}, -500.0, -300.0);
  CAD_REQUIRE(far.faces.size() == 10u);
  CAD_CHECK(o::extrude_ring_roles(far, 2) == o::extrude_ring_roles(b, 2));
  // Moved along Z: the same names.
  const cad::topo::Body up = solid(g::Plane{Point3{0.0, 0.0, 75.0}, Vec3{1.0, 0.0, 0.0}, Vec3{0.0, 1.0, 0.0}, Vec3{0.0, 0.0, 1.0}}, 50.0, 30.0);
  CAD_REQUIRE(up.faces.size() == 10u);
  CAD_CHECK(o::extrude_ring_roles(up, 2) == o::extrude_ring_roles(b, 2));
}

CAD_TEST(on_the_other_planes) {
  {  // YZ: ring x is world Y, ring y is world Z; the solid grows along +X (axis 0)
    const g::Plane yz{Point3{5.0, 0.0, 0.0}, Vec3{0.0, 1.0, 0.0}, Vec3{0.0, 0.0, 1.0}, Vec3{1.0, 0.0, 0.0}};
    const cad::topo::Body b = solid(yz, 50.0, 30.0);
    CAD_REQUIRE(b.faces.size() == 10u);
    CAD_CHECK(o::extrude_ring_roles(b, 0) == Names({"end", "start", "side[-Z]", "corner[+Y-Z]", "side[+Y]", "corner[+Y+Z]",
                                                    "side[+Z]", "corner[-Y+Z]", "side[-Y]", "corner[-Y-Z]"}));
  }
  {  // ZX: ring x is world Z, ring y is world X; the solid grows along +Y (axis 1). The signs are
     // always written in X, Y, Z order, so X comes before Z although the ring's x is Z.
    const g::Plane zx{Point3{0.0, -2.0, 0.0}, Vec3{0.0, 0.0, 1.0}, Vec3{1.0, 0.0, 0.0}, Vec3{0.0, 1.0, 0.0}};
    const cad::topo::Body b = solid(zx, 50.0, 30.0);
    CAD_REQUIRE(b.faces.size() == 10u);
    CAD_CHECK(o::extrude_ring_roles(b, 1) == Names({"end", "start", "side[-X]", "corner[-X+Z]", "side[+Z]", "corner[+X+Z]",
                                                    "side[+X]", "corner[+X-Z]", "side[-Z]", "corner[-X-Z]"}));
  }
}

CAD_TEST(names_follow_the_world) {
  // The XY plane with its frame turned a quarter turn: ring x is world +Y, ring y is world -X. The
  // first ring edge (the ring's own bottom line) now faces world +X.
  const g::Plane turned{Point3{0.0, 0.0, 0.0}, Vec3{0.0, 1.0, 0.0}, Vec3{-1.0, 0.0, 0.0}, Vec3{0.0, 0.0, 1.0}};
  const cad::topo::Body b = solid(turned, 50.0, 30.0);
  CAD_REQUIRE(b.faces.size() == 10u);
  CAD_CHECK(o::extrude_ring_roles(b, 2) == Names({"end", "start", "side[+X]", "corner[+X+Y]", "side[+Y]", "corner[-X+Y]",
                                                  "side[-X]", "corner[-X-Y]", "side[-Y]", "corner[+X-Y]"}));
  // The axis only says which letter a corner leaves out: read with another axis, the same solid's
  // sides keep their names and its corners change.
  const Names other = o::extrude_ring_roles(solid(g::Plane{}, 50.0, 30.0), 0);
  CAD_REQUIRE(other.size() == 10u);
  CAD_CHECK(other[2] == "side[-Y]" && other[4] == "side[+X]" && other[3] == "corner[-Y-Z]");
}

CAD_TEST(no_arcs_and_no_body) {
  const std::vector<Point2> pts = {{0.0, 0.0}, {30.0, 0.0}, {30.0, 10.0}, {0.0, 10.0}};
  const g::RingResult rr = g::polygon_ring(pts);
  CAD_REQUIRE(rr.error == g::RingError::none);
  const o::RingPrismBuild p = o::make_ring_prism(rr.ring, g::Plane{}, 5.0, 1e-6);
  CAD_REQUIRE(p.error == o::RingPrismError::none);
  CAD_CHECK(o::extrude_ring_roles(p.body, 2) == Names({"end", "start", "side[-Y]", "side[+X]", "side[+Y]", "side[-X]"}));
  CAD_CHECK(o::extrude_ring_roles(cad::topo::Body{}, 2).empty());
}

CAD_TEST(lines_and_arcs_in_any_order) {
  // An L with its convex corners rounded and its one reflex corner sharp, so two lines follow each
  // other there. Each cylinder face is named by the direction its own arc bulges to.
  const std::vector<Point2> pts = {{0.0, 0.0}, {60.0, 0.0}, {60.0, 20.0}, {20.0, 20.0}, {20.0, 50.0}, {0.0, 50.0}};
  const g::RingResult rr = g::rounded_polygon_ring(pts, 4.0);
  CAD_REQUIRE(rr.error == g::RingError::none && rr.ring.edges.size() == 11u);
  const o::RingPrismBuild p = o::make_ring_prism(rr.ring, g::Plane{}, 5.0, 1e-6);
  CAD_REQUIRE(p.error == o::RingPrismError::none);
  const Names roles = o::extrude_ring_roles(p.body, 2);
  CAD_REQUIRE(roles.size() == 13u);
  CAD_CHECK(roles[0] == "end" && roles[1] == "start");
  std::size_t corners = 0, plus_plus = 0;
  for (std::size_t k = 0; k < rr.ring.edges.size(); ++k) {
    const g::RingEdge& e = rr.ring.edges[k];
    if (!e.arc) {
      CAD_CHECK(roles[2 + k].rfind("side[", 0) == 0);
      continue;
    }
    ++corners;
    const double mid = 0.5 * (e.t0 + e.t1);
    const std::string want = std::string("corner[") + (std::cos(mid) > 0.0 ? "+X" : "-X") + (std::sin(mid) > 0.0 ? "+Y" : "-Y") + "]";
    CAD_CHECK(roles[2 + k] == want);
    if (want == "corner[+X+Y]") ++plus_plus;
  }
  // Five rounded corners; the L has two that bulge to +X+Y (at (60, 20) and at (20, 50)).
  CAD_CHECK(corners == 5u && plus_plus == 2u);
}
