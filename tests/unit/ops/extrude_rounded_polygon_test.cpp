// extrude_rounded_polygon_test.cpp — acceptance tests for T-256: extrude_rounded_polygon
// (cad/ops/extrude_rounded_polygon.hpp), a polygon whose convex corners are rounded, extruded from
// one of the three coordinate planes, with the role of every face.
//
// - an L on XY, YZ and XZ, its points listed either way round: a valid solid of the right volume in
//   the same box as the sharp extrude; the roles in face order; the sides named exactly as
//   extrude_polygon names them (by the file's edge), the corners by the file's point; the reflex
//   corner has no face;
// - the names are true of the geometry: the plane of side[e] holds the middle of the file's edge
//   e, and the axis of corner[p] stands r * sqrt(2) from the file's point p;
// - errors, in order: tolerance, axis, offset, height, the polygon's reason, the radius, a radius
//   too large; body and roles are empty on failure.
#include "cad/ops/extrude_rounded_polygon.hpp"
#include "cad_test.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include "cad/geom/cylinder.hpp"
#include "cad/geom/plane.hpp"
#include "cad/geom/ring2.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/mesh/curved_mesh.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/ops/extrude.hpp"
#include "cad/ops/extrude_roles.hpp"
#include "cad/ops/ring_prism.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"

namespace o = cad::ops;
namespace t = cad::topo;
using cad::math::Point3;
using cad::math::Vec3;
using Names = std::vector<std::string>;
using Points = std::vector<std::array<double, 2>>;

namespace {

constexpr double kTol = 1e-6;
constexpr double kPi = 3.14159265358979323846;

// An L: six points, anticlockwise in (u, v); point 4 — (20, 20) — is the reflex corner.
const Points kEll = {{0.0, 0.0}, {60.0, 0.0}, {60.0, 20.0}, {20.0, 20.0}, {20.0, 50.0}, {0.0, 50.0}};
Points reversed(const Points& p) { return Points(p.rbegin(), p.rend()); }

// The part point of profile point (u, v) at `level` along the axis, as extrude_polygon places it.
Point3 place(std::uint8_t axis, double u, double v, double level) {
  return axis == 0 ? Point3{level, u, v} : axis == 1 ? Point3{u, level, v} : Point3{u, v, level};
}

struct Box {
  double lo[3] = {1e300, 1e300, 1e300};
  double hi[3] = {-1e300, -1e300, -1e300};
};
Box box_of(const t::Body& b) {
  Box x;
  for (const t::Vertex& v : b.vertices) {
    const double p[3] = {v.point.x, v.point.y, v.point.z};
    for (int k = 0; k < 3; ++k) {
      x.lo[k] = std::min(x.lo[k], p[k]);
      x.hi[k] = std::max(x.hi[k], p[k]);
    }
  }
  return x;
}
bool same(const Box& a, const Box& b) {
  for (int k = 0; k < 3; ++k)
    if (std::fabs(a.lo[k] - b.lo[k]) > 1e-9 || std::fabs(a.hi[k] - b.hi[k]) > 1e-9) return false;
  return true;
}

double volume(const t::Body& b) {
  const cad::mesh::CurvedMesh cm = cad::mesh::mesh_body(b, 512);
  if (cm.error != cad::mesh::CurvedMeshError::none || !cad::mesh::is_closed_oriented(cm.mesh)) return -1.0;
  return cad::mesh::mesh_volume(cm.mesh);
}

// The number in "side[7]" or "corner[7]"; 0 when `role` does not start with `kind`.
std::size_t number(const std::string& role, const std::string& kind) {
  if (role.rfind(kind + "[", 0) != 0) return 0;
  return static_cast<std::size_t>(std::stoul(role.substr(kind.size() + 1)));
}

// Everything that must hold for the L with radius r extruded by h from `offset` on `axis`.
bool sound(const o::ExtrudeRoundedPolygonResult& r, const Points& pts, double radius, std::uint8_t axis, double offset,
           double h) {
  if (r.error != o::ExtrudeError::none || r.ring != cad::geom::RingError::none || r.prism != o::RingPrismError::none)
    return false;
  const t::Body& b = r.body;
  // 6 sides + 6 rounded corners (D-020: the reflex one too) + 2 ends.
  if (b.faces.size() != 14u || r.roles.size() != 14u || b.cylinders.size() != 6u) return false;
  if (!t::check_topology(b).empty() || !t::check_geometry(b).empty()) return false;
  if (r.roles[0] != "end" || r.roles[1] != "start") return false;
  // The same box as the sharp extrude, and the volume of the L less five corner slivers plus the
  // one the reflex corner's rounding fills in.
  const o::ExtrudeResult sharp = o::extrude_polygon(pts, axis, offset, h, kTol);
  if (sharp.error != o::ExtrudeError::none || !same(box_of(b), box_of(sharp.body))) return false;
  const double exact = (1800.0 - 4.0 * radius * radius * (1.0 - kPi / 4.0)) * h;
  const double v = volume(b);
  if (!(v > 0.0) || std::fabs(v - exact) > 1e-4 * exact) return false;
  // The sides, in face order, are named as extrude_polygon names them.
  Names sides;
  for (const std::string& role : r.roles)
    if (role.rfind("side[", 0) == 0) sides.push_back(role);
  const Names sharp_roles = o::extrude_polygon_roles(sharp.side_edge);
  if (sides != Names(sharp_roles.begin() + 2, sharp_roles.end())) return false;
  // Each name is true of the face that carries it.
  std::size_t corners = 0;
  const std::size_t n = pts.size();
  for (std::size_t f = 2; f < r.roles.size(); ++f) {
    const t::Face& face = b.faces[f];
    if (const std::size_t e = number(r.roles[f], "side"); e != 0) {
      if (face.surface.kind != t::SurfaceKind::plane || e > n) return false;
      const std::array<double, 2>& a = pts[e - 1];
      const std::array<double, 2>& z = pts[e % n];
      const Point3 mid = place(axis, 0.5 * (a[0] + z[0]), 0.5 * (a[1] + z[1]), offset + 0.5 * h);
      const cad::geom::Plane& pl = b.planes[face.surface.index];
      if (std::fabs(cad::math::dot(mid - pl.origin, pl.normal)) > 1e-9) return false;
      continue;
    }
    const std::size_t p = number(r.roles[f], "corner");
    if (p == 0 || p > n || face.surface.kind != t::SurfaceKind::cylinder) return false;
    ++corners;
    const cad::geom::Cylinder& c = b.cylinders[face.surface.index];
    if (std::fabs(c.radius - radius) > 1e-9) return false;
    // Every corner of the L is a right angle: the axis is r * sqrt(2) from the corner point.
    const Point3 corner = place(axis, pts[p - 1][0], pts[p - 1][1], offset);
    const Vec3 d = corner - c.frame.origin;
    const Vec3 across = d - c.frame.normal * cad::math::dot(d, c.frame.normal);
    if (std::fabs(cad::math::length(across) - radius * std::sqrt(2.0)) > 1e-9) return false;
  }
  return corners == 6u;
}

}  // namespace

CAD_TEST(the_ell_on_xy) {
  const o::ExtrudeRoundedPolygonResult r = o::extrude_rounded_polygon(kEll, 4.0, 2, 2.5, 5.0, kTol);
  CAD_REQUIRE(sound(r, kEll, 4.0, 2, 2.5, 5.0));
  // Each rounded corner, then the side that leaves it; point 4 is reflex and is rounded like the rest.
  CAD_CHECK(r.roles == Names({"end", "start", "corner[1]", "side[1]", "corner[2]", "side[2]", "corner[3]", "side[3]",
                              "corner[4]", "side[4]", "corner[5]", "side[5]", "corner[6]", "side[6]"}));
  // The reflex corner's face is the one reversed cylinder.
  for (std::size_t f = 0; f < r.body.faces.size(); ++f) CAD_CHECK(r.body.faces[f].reversed == (r.roles[f] == "corner[4]"));
  // The same shape with its points listed the other way round: the faces come in another order, and
  // every one keeps the number of the file's edge or point it belongs to.
  const Points back = reversed(kEll);   // its reflex corner is its point 3
  const o::ExtrudeRoundedPolygonResult q = o::extrude_rounded_polygon(back, 4.0, 2, 2.5, 5.0, kTol);
  CAD_REQUIRE(sound(q, back, 4.0, 2, 2.5, 5.0));
  CAD_CHECK(q.roles == Names({"end", "start", "corner[1]", "side[6]", "corner[6]", "side[5]", "corner[5]", "side[4]",
                              "corner[4]", "side[3]", "corner[3]", "side[2]", "corner[2]", "side[1]"}));
}

CAD_TEST(the_other_planes) {
  {  // YZ, moved along X
    const o::ExtrudeRoundedPolygonResult r = o::extrude_rounded_polygon(kEll, 4.0, 0, -3.0, 5.0, kTol);
    CAD_REQUIRE(sound(r, kEll, 4.0, 0, -3.0, 5.0));
    CAD_CHECK(r.roles[2] == "corner[1]" && r.roles[3] == "side[1]" && r.roles[8] == "corner[4]" && r.roles[9] == "side[4]");
    const o::ExtrudeRoundedPolygonResult q = o::extrude_rounded_polygon(reversed(kEll), 4.0, 0, -3.0, 5.0, kTol);
    CAD_CHECK(sound(q, reversed(kEll), 4.0, 0, -3.0, 5.0));
  }
  {  // XZ: u is X and v is Z, so the list that is anticlockwise in (u, v) runs the other way round +Y
    const o::ExtrudeRoundedPolygonResult r = o::extrude_rounded_polygon(kEll, 4.0, 1, 7.0, 5.0, kTol);
    CAD_REQUIRE(sound(r, kEll, 4.0, 1, 7.0, 5.0));
    CAD_CHECK(r.roles == Names({"end", "start", "corner[1]", "side[6]", "corner[6]", "side[5]", "corner[5]", "side[4]",
                                "corner[4]", "side[3]", "corner[3]", "side[2]", "corner[2]", "side[1]"}));
    const o::ExtrudeRoundedPolygonResult q = o::extrude_rounded_polygon(reversed(kEll), 4.0, 1, 7.0, 5.0, kTol);
    CAD_CHECK(sound(q, reversed(kEll), 4.0, 1, 7.0, 5.0));
    // The end is at offset + height and faces +Y.
    const cad::geom::Plane& end = r.body.planes[r.body.faces[0].surface.index];
    CAD_CHECK(std::fabs(end.origin.y - 12.0) < 1e-12 && std::fabs(end.normal.y - 1.0) < 1e-12);
  }
}

CAD_TEST(a_convex_polygon) {
  // A triangle: three corners, three sides, nothing reflex.
  const Points tri = {{0.0, 0.0}, {40.0, 0.0}, {0.0, 30.0}};
  const o::ExtrudeRoundedPolygonResult r = o::extrude_rounded_polygon(tri, 2.0, 2, 0.0, 10.0, kTol);
  CAD_REQUIRE(r.error == o::ExtrudeError::none);
  CAD_CHECK(r.roles == Names({"end", "start", "corner[1]", "side[1]", "corner[2]", "side[2]", "corner[3]", "side[3]"}));
  CAD_CHECK(r.body.faces.size() == 8u && r.body.cylinders.size() == 3u);
  CAD_CHECK(t::check_topology(r.body).empty() && t::check_geometry(r.body).empty());
  CAD_CHECK(std::fabs(r.body.tol - kTol) <= 0.0);
}

CAD_TEST(errors) {
  using E = o::ExtrudeError;
  using G = cad::geom::RingError;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  const auto fails = [](const o::ExtrudeRoundedPolygonResult& r, E e) {
    return r.error == e && r.body.faces.empty() && r.body.vertices.empty() && r.roles.empty();
  };
  for (const double tol : {0.0, -1.0, nan, inf}) CAD_CHECK(fails(o::extrude_rounded_polygon(kEll, 4.0, 2, 0.0, 5.0, tol), E::bad_tolerance));
  CAD_CHECK(fails(o::extrude_rounded_polygon(kEll, 4.0, 3, 0.0, 5.0, kTol), E::bad_axis));
  for (const double off : {nan, inf}) CAD_CHECK(fails(o::extrude_rounded_polygon(kEll, 4.0, 2, off, 5.0, kTol), E::bad_offset));
  for (const double h : {0.0, -5.0, nan, inf}) CAD_CHECK(fails(o::extrude_rounded_polygon(kEll, 4.0, 2, 0.0, h, kTol), E::bad_height));
  // The polygon's own reasons.
  {
    const Points two = {{0.0, 0.0}, {10.0, 0.0}};
    const o::ExtrudeRoundedPolygonResult r = o::extrude_rounded_polygon(two, 4.0, 2, 0.0, 5.0, kTol);
    CAD_CHECK(fails(r, E::ring) && r.ring == G::too_few && r.prism == o::RingPrismError::none);
  }
  {
    const Points bow = {{0.0, 0.0}, {10.0, 10.0}, {10.0, 0.0}, {0.0, 10.0}};
    const o::ExtrudeRoundedPolygonResult r = o::extrude_rounded_polygon(bow, 1.0, 1, 0.0, 5.0, kTol);
    CAD_CHECK(fails(r, E::ring) && r.ring == G::crossing);
  }
  // The radius: not positive; too large for a side (the L's side of 20 between two rounded right
  // angles has room for a radius below 10).
  for (const double rad : {0.0, -1.0, nan}) {
    const o::ExtrudeRoundedPolygonResult r = o::extrude_rounded_polygon(kEll, rad, 2, 0.0, 5.0, kTol);
    CAD_CHECK(fails(r, E::ring) && r.ring == G::bad_radius);
  }
  {
    const o::ExtrudeRoundedPolygonResult r = o::extrude_rounded_polygon(kEll, 10.0, 2, 0.0, 5.0, kTol);
    CAD_CHECK(fails(r, E::ring) && r.ring == G::too_round);
    CAD_CHECK(o::extrude_rounded_polygon(kEll, 9.5, 2, 0.0, 5.0, kTol).error == E::none);
  }
  // The polygon is judged before the radius.
  {
    const Points two = {{0.0, 0.0}, {10.0, 0.0}};
    CAD_CHECK(o::extrude_rounded_polygon(two, 0.0, 2, 0.0, 5.0, kTol).ring == G::too_few);
  }
  // The prism's reason: a height that is positive but not more than tol.
  {
    const o::ExtrudeRoundedPolygonResult r = o::extrude_rounded_polygon(kEll, 4.0, 2, 0.0, 0.5e-6, kTol);
    CAD_CHECK(fails(r, E::prism) && r.prism == o::RingPrismError::bad_height && r.ring == G::none);
  }
  // The first rule that applies is the one reported.
  CAD_CHECK(fails(o::extrude_rounded_polygon(Points{}, 0.0, 9, nan, 0.0, 0.0), E::bad_tolerance));
  CAD_CHECK(fails(o::extrude_rounded_polygon(Points{}, 0.0, 9, nan, 0.0, kTol), E::bad_axis));
  CAD_CHECK(fails(o::extrude_rounded_polygon(Points{}, 0.0, 2, nan, 0.0, kTol), E::bad_offset));
  CAD_CHECK(fails(o::extrude_rounded_polygon(Points{}, 0.0, 2, 0.0, 0.0, kTol), E::bad_height));
  CAD_CHECK(fails(o::extrude_rounded_polygon(Points{}, 0.0, 2, 0.0, 5.0, kTol), E::ring));
}
