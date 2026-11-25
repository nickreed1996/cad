// recess_axis_test.cpp — acceptance tests for T-297: check_recess on the end of a turned solid lets
// a recess pass the coaxial walls and shoulders it stays clear of (cad/ops/recess_check.hpp step 6,
// cad/ops/axis_clear.hpp).
//
// The body: a turned solid about the Z axis —
//   section 0  cone      radius 9 -> 10, z 0..1    (a chamfer)
//   section 1  cylinder  radius 10,      z 1..21
//   shoulder             radii 10 and 6, z = 21
//   section 2  cylinder  radius 6,       z 21..51
//   section 3  cone      radius 6 -> 4,  z 51..56
// with a start disc (radius 9, z = 0) and an end disc (radius 4, z = 56).
//
// - a centre hole from either end may be deeper than the end section: it passes the walls and the
//   shoulder as long as the padded box of its ring stays inside each of them;
// - the far end still stops it; a wall or shoulder the box does not stay inside still stops it;
// - "inside" is judged by the box's far corner from the axis, so off-centre holes count too;
// - the axis is the rim's, wherever the face's plane has its origin;
// - a reversed wall is not passed; the hole is cut and the body is valid with the right volume.
#include "cad/ops/recess_check.hpp"
#include "cad_test.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

#include "cad/geom/plane.hpp"
#include "cad/geom/ring2.hpp"
#include "cad/math/point2.hpp"
#include "cad/mesh/curved_mesh.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/ops/recess.hpp"
#include "cad/ops/turned_solid.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"

namespace g = cad::geom;
namespace o = cad::ops;
namespace t = cad::topo;
using cad::math::Point2;
using E = o::PlacementError;
using K = o::TurnFaceKind;

namespace {

const double kTol = 1e-6;
const double kPi = 3.14159265358979323846;

struct Shaft {
  t::Body body;
  t::FaceId chamfer, big, shoulder, small, taper, start, end;
  bool ok = false;
};

t::FaceId find(const o::TurnedSolidBuild& r, K kind, std::uint32_t section) {
  for (std::size_t f = 0; f < r.faces.size(); ++f)
    if (r.faces[f].kind == kind && r.faces[f].section == section) return t::make_handle<t::FaceTag>(f);
  return t::FaceId{};
}

Shaft shaft(double cu = 0.0, double cv = 0.0) {
  const std::vector<o::TurnSection> s = {{9, 10, 1}, {10, 10, 20}, {6, 6, 30}, {6, 4, 5}};
  o::TurnedSolidBuild r = o::make_turned_solid(g::Plane{}, cu, cv, s, kTol);
  Shaft out;
  if (r.error != o::TurnedSolidError::none || r.faces.size() != 7u) return out;
  out.chamfer = find(r, K::wall, 0);
  out.big = find(r, K::wall, 1);
  out.shoulder = find(r, K::shoulder, 1);
  out.small = find(r, K::wall, 2);
  out.taper = find(r, K::wall, 3);
  out.start = find(r, K::start, 0);
  out.end = find(r, K::end, 3);
  out.ok = out.chamfer.valid() && out.big.valid() && out.shoulder.valid() && out.small.valid() && out.taper.valid() &&
           out.start.valid() && out.end.valid();
  out.body = std::move(r.body);
  return out;
}

g::Ring hole(double x, double y, double r) { return g::circle_ring(Point2{x, y}, r).ring; }

bool is(const o::PlacementCheck& c, E e, std::uint32_t index = 0) { return c.error == e && c.index == index; }

double volume(const t::Body& b) {
  const cad::mesh::CurvedMesh cm = cad::mesh::mesh_body(b, 512);
  if (cm.error != cad::mesh::CurvedMeshError::none || !cad::mesh::is_closed_oriented(cm.mesh)) return -1.0;
  return cad::mesh::mesh_volume(cm.mesh);
}

}  // namespace

CAD_TEST(a_centre_hole_from_the_small_end) {
  const Shaft s = shaft();
  CAD_REQUIRE(s.ok);
  const g::Ring h = hole(0.0, 0.0, 1.0);
  CAD_CHECK(is(o::check_recess(s.body, s.end, h, 2.0, kTol), E::none));    // inside the taper
  CAD_CHECK(is(o::check_recess(s.body, s.end, h, 10.0, kTol), E::none));   // past it, into the small cylinder
  CAD_CHECK(is(o::check_recess(s.body, s.end, h, 40.0, kTol), E::none));   // past the shoulder
  CAD_CHECK(is(o::check_recess(s.body, s.end, h, 55.5, kTol), E::none));   // into the chamfer's section
  // The far end still stops it: at it, and beyond it.
  CAD_CHECK(is(o::check_recess(s.body, s.end, h, 56.0, kTol), E::too_close, s.start.index));
  CAD_CHECK(is(o::check_recess(s.body, s.end, h, 60.0, kTol), E::too_close, s.start.index));
}

CAD_TEST(a_centre_hole_from_the_big_end) {
  const Shaft s = shaft();
  CAD_REQUIRE(s.ok);
  // Radius 3: its padded box reaches 3 * sqrt(2) = 4.243 from the axis — inside the shoulder's
  // inner circle and the small cylinder (6), not inside the taper's narrow end (4).
  CAD_CHECK(is(o::check_recess(s.body, s.start, hole(0.0, 0.0, 3.0), 30.0, kTol), E::none));
  CAD_CHECK(is(o::check_recess(s.body, s.start, hole(0.0, 0.0, 3.0), 50.9, kTol), E::none));
  CAD_CHECK(is(o::check_recess(s.body, s.start, hole(0.0, 0.0, 3.0), 52.0, kTol), E::too_close, s.taper.index));
  // Radius 2.5 reaches 3.536: inside the taper too, so only the far end stops it.
  CAD_CHECK(is(o::check_recess(s.body, s.start, hole(0.0, 0.0, 2.5), 52.0, kTol), E::none));
  CAD_CHECK(is(o::check_recess(s.body, s.start, hole(0.0, 0.0, 2.5), 56.0, kTol), E::too_close, s.end.index));
  // Radius 4.5 reaches 6.364: fine while it stays in the big cylinder, stopped where the part
  // steps down — by whichever of the shoulder and the small cylinder comes first in face order.
  CAD_CHECK(is(o::check_recess(s.body, s.start, hole(0.0, 0.0, 4.5), 10.0, kTol), E::none));
  CAD_CHECK(is(o::check_recess(s.body, s.start, hole(0.0, 0.0, 4.5), 25.0, kTol), E::too_close,
               std::min(s.shoulder.index, s.small.index)));
}

CAD_TEST(off_centre) {
  const Shaft s = shaft();
  CAD_REQUIRE(s.ok);
  // From the big end, radius 1.5 at (4, 0): the far corner of its box is (5.5, 1.5), 5.701 from the
  // axis — inside 6. At (4.5, 0) it is (6, 1.5), 6.185 — not inside.
  CAD_CHECK(is(o::check_recess(s.body, s.start, hole(4.0, 0.0, 1.5), 30.0, kTol), E::none));
  CAD_CHECK(is(o::check_recess(s.body, s.start, hole(-4.0, 0.0, 1.5), 30.0, kTol), E::none));
  CAD_CHECK(is(o::check_recess(s.body, s.start, hole(0.0, -4.0, 1.5), 30.0, kTol), E::none));
  CAD_CHECK(o::check_recess(s.body, s.start, hole(4.5, 0.0, 1.5), 30.0, kTol).error == E::too_close);
  CAD_CHECK(o::check_recess(s.body, s.start, hole(0.0, 4.5, 1.5), 30.0, kTol).error == E::too_close);
  CAD_CHECK(o::check_recess(s.body, s.start, hole(-4.5, 0.0, 1.5), 30.0, kTol).error == E::too_close);
  CAD_CHECK(is(o::check_recess(s.body, s.start, hole(4.5, 0.0, 1.5), 15.0, kTol), E::none));
  // From the small end (rim radius 4), radius 1 at (1.5, 0): far corner (2.5, 1), 2.693.
  CAD_CHECK(is(o::check_recess(s.body, s.end, hole(1.5, 0.0, 1.0), 40.0, kTol), E::none));
  // The rim is still judged first.
  CAD_CHECK(o::check_recess(s.body, s.end, hole(3.0, 0.0, 1.0), 40.0, kTol).error == E::crosses_edge);
}

CAD_TEST(an_axis_away_from_the_plane_origin) {
  // The shaft's axis is at (30, -20); the end face's plane still has its origin on the Z axis, so
  // the hole's centre is (30, -20) in it. Distances are from the rim's centre, not the plane's.
  const Shaft s = shaft(30.0, -20.0);
  CAD_REQUIRE(s.ok);
  CAD_CHECK(is(o::check_recess(s.body, s.end, hole(30.0, -20.0, 1.0), 40.0, kTol), E::none));
  CAD_CHECK(is(o::check_recess(s.body, s.end, hole(31.5, -20.0, 1.0), 40.0, kTol), E::none));
  CAD_CHECK(is(o::check_recess(s.body, s.end, hole(30.0, -20.0, 1.0), 56.0, kTol), E::too_close, s.start.index));
}

CAD_TEST(a_reversed_wall_is_not_passed) {
  Shaft s = shaft();
  CAD_REQUIRE(s.ok);
  t::at(s.body, s.small).reversed = true;
  CAD_CHECK(is(o::check_recess(s.body, s.end, hole(0.0, 0.0, 1.0), 4.0, kTol), E::none));
  CAD_CHECK(is(o::check_recess(s.body, s.end, hole(0.0, 0.0, 1.0), 10.0, kTol), E::too_close, s.small.index));
}

CAD_TEST(cut_it) {
  Shaft s = shaft();
  CAD_REQUIRE(s.ok && t::check_topology(s.body).empty() && t::check_geometry(s.body).empty());
  const double solid = kPi * (271.0 / 3.0 + 2000.0 + 1080.0 + 380.0 / 3.0);
  CAD_CHECK(std::fabs(volume(s.body) - solid) < 1e-4 * solid);
  CAD_REQUIRE(o::check_recess(s.body, s.end, hole(0.0, 0.0, 1.0), 40.0, kTol).error == E::none);
  CAD_REQUIRE(o::add_recess(s.body, s.end, hole(0.0, 0.0, 1.0), 40.0).error == o::RecessError::none);
  CAD_CHECK(s.body.faces.size() == 9u && t::check_topology(s.body).empty() && t::check_geometry(s.body).empty());
  const double exact = solid - kPi * 40.0;
  const double v = volume(s.body);
  CAD_CHECK(v > 0.0 && std::fabs(v - exact) < 1e-4 * exact);
  // A second hole, from the other end, stops at the first one's floor (z = 16).
  CAD_CHECK(is(o::check_recess(s.body, s.start, hole(0.0, 0.0, 1.0), 15.0, kTol), E::none));
  CAD_CHECK(o::check_recess(s.body, s.start, hole(0.0, 0.0, 1.0), 16.0, kTol).error == E::too_close);
}
