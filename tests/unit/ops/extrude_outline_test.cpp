// extrude_outline_test.cpp — acceptance tests for T-396: extrude_outline (cad/ops/extrude_outline.hpp),
// a sketch outline of lines and arcs (D-056) extruded from one of the three coordinate planes, with
// the role of every face.
//
// - four outlines (a bulge, a dent, a stadium that starts with an arc, a quarter round) on XY, YZ
//   and XZ, listed either way round: a valid solid of the exact area times the height, one face per
//   edge plus the two ends, one cylinder per arc;
// - the roles in face order, side[k] numbered by the given list's edges whatever their kind, and the
//   same face keeping the same file edge when the list is walked the other way or the plane mirrors;
// - the names are true of the geometry: the plane of side[k] holds edge k's ends, the cylinder of
//   side[k] has edge k's radius and its axis through edge k's center, and only a dent's face is
//   reversed;
// - errors, in order: tolerance, axis, offset, height, the ring's reason, the prism's reason; body
//   and roles are empty on failure.
#include "cad/ops/extrude_outline.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include "cad/geom/cylinder.hpp"
#include "cad/geom/outline_ring.hpp"
#include "cad/geom/plane.hpp"
#include "cad/geom/ring2.hpp"
#include "cad/math/point2.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/mesh/curved_mesh.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/ops/extrude.hpp"
#include "cad/ops/ring_prism.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"

namespace o = cad::ops;
namespace t = cad::topo;
namespace g = cad::geom;
using cad::math::Point2;
using cad::math::Point3;
using cad::math::Vec3;
using Names = std::vector<std::string>;
using Edges = std::vector<g::OutlineEdge>;

namespace {

constexpr double kTol = 1e-6;
constexpr double kPi = 3.14159265358979323846;

g::OutlineEdge line(double u, double v) { return g::OutlineEdge{Point2{u, v}, false, Point2{}, true}; }
g::OutlineEdge arc(double u, double v, double cu, double cv, bool ccw) {
  return g::OutlineEdge{Point2{u, v}, true, Point2{cu, cv}, ccw};
}

// A 40 x 20 rectangle whose right side is a half circle bulging out (edge 2, anticlockwise).
const Edges kBulge = {line(0, 0), arc(40, 0, 40, 10, true), line(40, 20), line(0, 20)};
const double kBulgeArea = 800.0 + 50.0 * kPi;
// A 60 x 30 rectangle with a half circle dent in its top (edge 4, clockwise: material is lost).
const Edges kDent = {line(0, 0), line(60, 0), line(60, 30), arc(40, 30, 30, 30, false), line(20, 30), line(0, 30)};
const double kDentArea = 1800.0 - 50.0 * kPi;
// A stadium whose first edge is an arc: two half circles of radius 10 joined by two lines.
const Edges kStadium = {arc(0, 20, 0, 10, true), line(0, 0), arc(40, 0, 40, 10, true), line(40, 20)};
const double kStadiumArea = 800.0 + 100.0 * kPi;
// A quarter of a disc of radius 30 about the origin; the arc is edge 2.
const Edges kQuarter = {line(0, 0), arc(30, 0, 0, 0, true), line(0, 30)};
const double kQuarterArea = 225.0 * kPi;

// The same outline walked the other way: edge i of the result is edge n - 1 - i of `e` run
// backwards, so it starts where that edge ended and each arc turns the other way. The first point
// stays first.
Edges backwards(const Edges& e) {
  const std::size_t n = e.size();
  Edges r(n);
  for (std::size_t i = 0; i < n; ++i) {
    const g::OutlineEdge& from = e[n - 1 - i];
    r[i].start = (i == 0) ? e[0].start : e[n - i].start;
    r[i].arc = from.arc;
    r[i].center = from.center;
    r[i].ccw = !from.ccw;
  }
  return r;
}

Point3 place(std::uint8_t axis, Point2 p, double level) {
  return axis == 0 ? Point3{level, p.x, p.y} : axis == 1 ? Point3{p.x, level, p.y} : Point3{p.x, p.y, level};
}

double volume(const t::Body& b) {
  const cad::mesh::CurvedMesh cm = cad::mesh::mesh_body(b, 512);
  if (cm.error != cad::mesh::CurvedMeshError::none || !cad::mesh::is_closed_oriented(cm.mesh)) return -1.0;
  return cad::mesh::mesh_volume(cm.mesh);
}

// The number in "side[7]"; 0 when `role` is not a side.
std::size_t side_number(const std::string& role) {
  if (role.rfind("side[", 0) != 0) return 0;
  return static_cast<std::size_t>(std::stoul(role.substr(5)));
}

// Everything that must hold for outline `e` of area `area` extruded by h from `offset` on `axis`.
// `dent` is the 1-based number of the edge that is a dent (0 for none): its face alone is reversed.
bool sound(const o::ExtrudeOutlineResult& r, const Edges& e, double area, std::size_t dent, std::uint8_t axis,
           double offset, double h) {
  if (r.error != o::ExtrudeError::none || r.ring != g::RingError::none || r.prism != o::RingPrismError::none)
    return false;
  const t::Body& b = r.body;
  const std::size_t n = e.size();
  std::size_t arcs = 0;
  for (const g::OutlineEdge& x : e) arcs += x.arc ? 1u : 0u;
  if (b.faces.size() != n + 2 || r.roles.size() != n + 2 || b.cylinders.size() != arcs) return false;
  if (!t::check_topology(b).empty() || !t::check_geometry(b).empty()) return false;
  if (std::fabs(b.tol - kTol) > 0.0) return false;
  if (r.roles[0] != "end" || r.roles[1] != "start") return false;
  const double v = volume(b);
  const double exact = area * h;
  if (!(v > 0.0) || std::fabs(v - exact) > 1e-4 * exact) return false;
  // The end is at offset + height facing +axis; the start in the profile plane facing -axis.
  const g::Plane& end = b.planes[b.faces[0].surface.index];
  const g::Plane& start = b.planes[b.faces[1].surface.index];
  const double eo[3] = {end.origin.x, end.origin.y, end.origin.z};
  const double en[3] = {end.normal.x, end.normal.y, end.normal.z};
  const double so[3] = {start.origin.x, start.origin.y, start.origin.z};
  if (std::fabs(eo[axis] - (offset + h)) > 1e-9 || std::fabs(so[axis] - offset) > 1e-9) return false;
  if (std::fabs(en[axis] * (b.faces[0].reversed ? -1.0 : 1.0) - 1.0) > 1e-12) return false;
  // Each side once, and each name true of its face.
  std::vector<bool> seen(n + 1, false);
  for (std::size_t f = 2; f < n + 2; ++f) {
    const std::size_t k = side_number(r.roles[f]);
    if (k == 0 || k > n || seen[k]) return false;
    seen[k] = true;
    const g::OutlineEdge& x = e[k - 1];
    const Point2 to = e[k % n].start;
    const t::Face& face = b.faces[f];
    if (face.reversed != (k == dent)) return false;
    if (!x.arc) {
      if (face.surface.kind != t::SurfaceKind::plane) return false;
      const g::Plane& pl = b.planes[face.surface.index];
      for (const Point3 p : {place(axis, x.start, offset), place(axis, to, offset + h)})
        if (std::fabs(cad::math::dot(p - pl.origin, pl.normal)) > 1e-9) return false;
      continue;
    }
    if (face.surface.kind != t::SurfaceKind::cylinder) return false;
    const g::Cylinder& c = b.cylinders[face.surface.index];
    const double radius = std::hypot(x.start.x - x.center.x, x.start.y - x.center.y);
    if (std::fabs(c.radius - radius) > 1e-9) return false;
    const Vec3 d = place(axis, x.center, offset + 0.5 * h) - c.frame.origin;
    const Vec3 across = d - c.frame.normal * cad::math::dot(d, c.frame.normal);
    if (cad::math::length(across) > 1e-9) return false;
  }
  return true;
}

bool failed(const o::ExtrudeOutlineResult& r) { return r.body.faces.empty() && r.roles.empty(); }

}  // namespace

CAD_TEST(a_bulge_on_xy) {
  const o::ExtrudeOutlineResult r = o::extrude_outline(kBulge, 2, 2.5, 5.0, kTol);
  CAD_REQUIRE(sound(r, kBulge, kBulgeArea, 0, 2, 2.5, 5.0));
  CAD_CHECK(r.roles == Names({"end", "start", "side[1]", "side[2]", "side[3]", "side[4]"}));
  CAD_CHECK(r.body.faces[3].surface.kind == t::SurfaceKind::cylinder);
  // Walked the other way: the same faces in the same order, each keeping its edge of the outline —
  // the half circle, edge 2 above, is edge 3 of the backwards list.
  const Edges back = backwards(kBulge);
  const o::ExtrudeOutlineResult q = o::extrude_outline(back, 2, 2.5, 5.0, kTol);
  CAD_REQUIRE(sound(q, back, kBulgeArea, 0, 2, 2.5, 5.0));
  CAD_CHECK(q.roles == Names({"end", "start", "side[4]", "side[3]", "side[2]", "side[1]"}));
  CAD_CHECK(q.body.faces[3].surface.kind == t::SurfaceKind::cylinder);
}

CAD_TEST(a_dent_is_the_reversed_face) {
  const o::ExtrudeOutlineResult r = o::extrude_outline(kDent, 2, 0.0, 8.0, kTol);
  CAD_REQUIRE(sound(r, kDent, kDentArea, 4, 2, 0.0, 8.0));
  CAD_CHECK(r.roles == Names({"end", "start", "side[1]", "side[2]", "side[3]", "side[4]", "side[5]", "side[6]"}));
  const Edges back = backwards(kDent);  // the dent is its edge 3
  const o::ExtrudeOutlineResult q = o::extrude_outline(back, 2, 0.0, 8.0, kTol);
  CAD_REQUIRE(sound(q, back, kDentArea, 3, 2, 0.0, 8.0));
  CAD_CHECK(q.roles == Names({"end", "start", "side[6]", "side[5]", "side[4]", "side[3]", "side[2]", "side[1]"}));
}

CAD_TEST(a_stadium_that_starts_with_an_arc) {
  for (std::uint8_t axis = 0; axis < 3; ++axis) {
    const o::ExtrudeOutlineResult r = o::extrude_outline(kStadium, axis, -4.0, 12.0, kTol);
    CAD_CHECK(sound(r, kStadium, kStadiumArea, 0, axis, -4.0, 12.0));
    const Edges back = backwards(kStadium);
    const o::ExtrudeOutlineResult q = o::extrude_outline(back, axis, -4.0, 12.0, kTol);
    CAD_CHECK(sound(q, back, kStadiumArea, 0, axis, -4.0, 12.0));
  }
}

CAD_TEST(the_other_planes) {
  {  // YZ, moved along X
    const o::ExtrudeOutlineResult r = o::extrude_outline(kQuarter, 0, -3.0, 5.0, kTol);
    CAD_REQUIRE(sound(r, kQuarter, kQuarterArea, 0, 0, -3.0, 5.0));
    CAD_CHECK(r.roles == Names({"end", "start", "side[1]", "side[2]", "side[3]"}));
    const o::ExtrudeOutlineResult d = o::extrude_outline(kDent, 0, -3.0, 5.0, kTol);
    CAD_CHECK(sound(d, kDent, kDentArea, 4, 0, -3.0, 5.0));
  }
  {  // XZ: u is X and v is Z, so a list that is anticlockwise in (u, v) runs the other way round +Y,
     // and every arc's turn flips with it.
    const o::ExtrudeOutlineResult r = o::extrude_outline(kQuarter, 1, 7.0, 5.0, kTol);
    CAD_REQUIRE(sound(r, kQuarter, kQuarterArea, 0, 1, 7.0, 5.0));
    CAD_CHECK(r.roles == Names({"end", "start", "side[3]", "side[2]", "side[1]"}));
    const Edges back = backwards(kQuarter);
    const o::ExtrudeOutlineResult q = o::extrude_outline(back, 1, 7.0, 5.0, kTol);
    CAD_REQUIRE(sound(q, back, kQuarterArea, 0, 1, 7.0, 5.0));
    CAD_CHECK(q.roles == Names({"end", "start", "side[1]", "side[2]", "side[3]"}));
    const o::ExtrudeOutlineResult d = o::extrude_outline(kDent, 1, 7.0, 5.0, kTol);
    CAD_REQUIRE(sound(d, kDent, kDentArea, 4, 1, 7.0, 5.0));
    CAD_CHECK(d.roles == Names({"end", "start", "side[6]", "side[5]", "side[4]", "side[3]", "side[2]", "side[1]"}));
    const o::ExtrudeOutlineResult b = o::extrude_outline(kBulge, 1, 7.0, 5.0, kTol);
    CAD_CHECK(sound(b, kBulge, kBulgeArea, 0, 1, 7.0, 5.0));
  }
}

CAD_TEST(errors) {
  using E = o::ExtrudeError;
  using G = g::RingError;
  using P = o::RingPrismError;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  const auto fails = [](const o::ExtrudeOutlineResult& r, E e, G ring, P prism) {
    return r.error == e && r.ring == ring && r.prism == prism && failed(r);
  };
  // In order: each call breaks this rule and every later one.
  CAD_CHECK(fails(o::extrude_outline(Edges{}, 3, nan, 0.0, nan), E::bad_tolerance, G::none, P::none));
  CAD_CHECK(fails(o::extrude_outline(kBulge, 2, 0.0, 5.0, 0.0), E::bad_tolerance, G::none, P::none));
  CAD_CHECK(fails(o::extrude_outline(kBulge, 2, 0.0, 5.0, -1.0), E::bad_tolerance, G::none, P::none));
  CAD_CHECK(fails(o::extrude_outline(kBulge, 2, 0.0, 5.0, inf), E::bad_tolerance, G::none, P::none));
  CAD_CHECK(fails(o::extrude_outline(Edges{}, 3, nan, 0.0, kTol), E::bad_axis, G::none, P::none));
  CAD_CHECK(fails(o::extrude_outline(Edges{}, 2, inf, 0.0, kTol), E::bad_offset, G::none, P::none));
  CAD_CHECK(fails(o::extrude_outline(kBulge, 2, nan, 5.0, kTol), E::bad_offset, G::none, P::none));
  CAD_CHECK(fails(o::extrude_outline(Edges{}, 2, 0.0, 0.0, kTol), E::bad_height, G::none, P::none));
  CAD_CHECK(fails(o::extrude_outline(kBulge, 2, 0.0, -5.0, kTol), E::bad_height, G::none, P::none));
  CAD_CHECK(fails(o::extrude_outline(kBulge, 2, 0.0, nan, kTol), E::bad_height, G::none, P::none));
  // The ring's reasons, passed through.
  CAD_CHECK(fails(o::extrude_outline(Edges{}, 2, 0.0, 5.0, kTol), E::ring, G::too_few, P::none));
  CAD_CHECK(fails(o::extrude_outline(Edges{line(0, 0), line(10, 0)}, 2, 0.0, 5.0, kTol), E::ring, G::too_few,
                  P::none));
  const Edges off_circle = {line(0, 0), arc(40, 0, 40, 11, true), line(40, 20), line(0, 20)};
  CAD_CHECK(fails(o::extrude_outline(off_circle, 0, 0.0, 5.0, kTol), E::ring, G::bad_arc, P::none));
  const Edges repeated = {line(0, 0), line(10, 0), line(10, 0), line(0, 10)};
  CAD_CHECK(fails(o::extrude_outline(repeated, 1, 0.0, 5.0, kTol), E::ring, G::degenerate, P::none));
  // A height above 0 but not above the tolerance passes this function's check and is the prism's.
  CAD_CHECK(fails(o::extrude_outline(kBulge, 2, 0.0, 0.5 * kTol, kTol), E::prism, G::none, P::bad_height));
  // A bad outline is reported before a bad prism height.
  CAD_CHECK(fails(o::extrude_outline(off_circle, 2, 0.0, 0.5 * kTol, kTol), E::ring, G::bad_arc, P::none));
}
