// extrude_rect_test.cpp — acceptance tests for T-253: extrude_rounded_rect (cad/ops/extrude_rect.hpp),
// a rectangle with rounded corners extruded from one of the three coordinate planes (D-015).
//
// - on XY, YZ and XZ: the solid occupies the box the profile and the height give — the same box as
//   extrude_polygon gives for the sharp rectangle with the same profile coordinates — it is a valid
//   solid, its volume is the rounded rectangle's area times the height, and its faces get the
//   roles end, start, four sides and four corners;
// - the profile's (u, v) mean what they mean for extrude_polygon on each plane, so on XZ a profile
//   wider in u is wider in X;
// - errors, in order: tolerance, axis, offset, height, the ring's reason, the prism's reason; the
//   body is empty on failure.
#include "cad/ops/extrude_rect.hpp"
#include "cad_test.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include "cad/geom/ring2.hpp"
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
using Names = std::vector<std::string>;

namespace {

constexpr double kTol = 1e-6;
constexpr double kPi = 3.14159265358979323846;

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

bool is(const Box& a, double x0, double y0, double z0, double x1, double y1, double z1) {
  Box w;
  w.lo[0] = x0, w.lo[1] = y0, w.lo[2] = z0, w.hi[0] = x1, w.hi[1] = y1, w.hi[2] = z1;
  return same(a, w);
}

double volume(const t::Body& b) {
  const cad::mesh::CurvedMesh cm = cad::mesh::mesh_body(b, 512);
  if (cm.error != cad::mesh::CurvedMeshError::none || !cad::mesh::is_closed_oriented(cm.mesh)) return -1.0;
  return cad::mesh::mesh_volume(cm.mesh);
}

// The profile used throughout: center (50, 30), 100 wide in u and 60 in v, corner radius 5.
const std::array<double, 2> kCenter = {50.0, 30.0};
const std::array<double, 2> kSize = {100.0, 60.0};
const double kArea = 6000.0 - (100.0 - 25.0 * kPi);

// The sharp rectangle with the same profile, through extrude_polygon.
Box sharp_box(std::uint8_t axis, double offset, double height) {
  const std::vector<std::array<double, 2>> pts = {{0.0, 0.0}, {100.0, 0.0}, {100.0, 60.0}, {0.0, 60.0}};
  return box_of(o::extrude_polygon(pts, axis, offset, height, kTol).body);
}

bool sound(const o::ExtrudeRectResult& r, double height) {
  if (r.error != o::ExtrudeError::none || r.ring != cad::geom::RingError::none || r.prism != o::RingPrismError::none)
    return false;
  const t::Body& b = r.body;
  if (b.faces.size() != 10u || b.vertices.size() != 16u || b.edges.size() != 24u || b.cylinders.size() != 4u) return false;
  if (!t::check_topology(b).empty() || !t::check_geometry(b).empty()) return false;
  const double v = volume(b);
  return v > 0.0 && std::fabs(v - kArea * height) < 1e-4 * kArea * height;
}

std::vector<std::string> sorted(Names n) {
  std::sort(n.begin(), n.end());
  return n;
}

}  // namespace

CAD_TEST(on_xy) {
  const o::ExtrudeRectResult r = o::extrude_rounded_rect(kCenter, kSize, 5.0, 2, 3.0, 20.0, kTol);
  CAD_REQUIRE(sound(r, 20.0));
  const Box b = box_of(r.body);
  CAD_CHECK(is(b, 0.0, 0.0, 3.0, 100.0, 60.0, 23.0) && same(b, sharp_box(2, 3.0, 20.0)));
  CAD_CHECK(o::extrude_ring_roles(r.body, 2) == Names({"end", "start", "side[-Y]", "corner[+X-Y]", "side[+X]", "corner[+X+Y]",
                                                       "side[+Y]", "corner[-X+Y]", "side[-X]", "corner[-X-Y]"}));
  // Face 0 is the end, at offset + height; face 1 the start, in the profile plane.
  CAD_CHECK(std::fabs(r.body.planes[r.body.faces[0].surface.index].origin.z - 23.0) < 1e-12);
  CAD_CHECK(std::fabs(r.body.planes[r.body.faces[1].surface.index].origin.z - 3.0) < 1e-12);
  CAD_CHECK(std::fabs(r.body.tol - kTol) <= 0.0);
}

CAD_TEST(on_yz) {
  // u is Y and v is Z; the solid runs from x = -4 to x = 3.
  const o::ExtrudeRectResult r = o::extrude_rounded_rect(kCenter, kSize, 5.0, 0, -4.0, 7.0, kTol);
  CAD_REQUIRE(sound(r, 7.0));
  const Box b = box_of(r.body);
  CAD_CHECK(is(b, -4.0, 0.0, 0.0, 3.0, 100.0, 60.0) && same(b, sharp_box(0, -4.0, 7.0)));
  const Names roles = o::extrude_ring_roles(r.body, 0);
  CAD_CHECK(roles == Names({"end", "start", "side[-Z]", "corner[+Y-Z]", "side[+Y]", "corner[+Y+Z]", "side[+Z]",
                            "corner[-Y+Z]", "side[-Y]", "corner[-Y-Z]"}));
  CAD_CHECK(std::fabs(r.body.planes[r.body.faces[0].surface.index].normal.x - 1.0) < 1e-12);
}

CAD_TEST(on_xz) {
  // u is X and v is Z, as for extrude_polygon; the solid runs from y = 5 to y = 12. The profile is
  // wider in u, so the solid is 100 along X and 60 along Z.
  const o::ExtrudeRectResult r = o::extrude_rounded_rect(kCenter, kSize, 5.0, 1, 5.0, 7.0, kTol);
  CAD_REQUIRE(sound(r, 7.0));
  const Box b = box_of(r.body);
  CAD_CHECK(is(b, 0.0, 5.0, 0.0, 100.0, 12.0, 60.0) && same(b, sharp_box(1, 5.0, 7.0)));
  const Names roles = o::extrude_ring_roles(r.body, 1);
  CAD_REQUIRE(roles.size() == 10u);
  CAD_CHECK(roles[0] == "end" && roles[1] == "start");
  CAD_CHECK(sorted(roles) == sorted(Names({"end", "start", "side[-X]", "side[+X]", "side[-Z]", "side[+Z]", "corner[-X-Z]",
                                           "corner[+X-Z]", "corner[-X+Z]", "corner[+X+Z]"})));
  // The end faces +Y and is at offset + height.
  const cad::geom::Plane& end = r.body.planes[r.body.faces[0].surface.index];
  CAD_CHECK(std::fabs(end.normal.y - 1.0) < 1e-12 && std::fabs(end.origin.y - 12.0) < 1e-12);
  // A corner cylinder's axis is along Y and stands 5 in from two sides of the box.
  for (const cad::geom::Cylinder& c : r.body.cylinders) {
    CAD_CHECK(std::fabs(std::fabs(c.frame.normal.y) - 1.0) < 1e-12 && std::fabs(c.radius - 5.0) < 1e-12);
    CAD_CHECK(std::fabs(c.frame.origin.x - 5.0) < 1e-9 || std::fabs(c.frame.origin.x - 95.0) < 1e-9);
    CAD_CHECK(std::fabs(c.frame.origin.z - 5.0) < 1e-9 || std::fabs(c.frame.origin.z - 55.0) < 1e-9);
  }
}

CAD_TEST(errors) {
  using E = o::ExtrudeError;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  const auto fails = [](const o::ExtrudeRectResult& r, E e) {
    return r.error == e && r.body.faces.empty() && r.body.vertices.empty();
  };
  for (const double tol : {0.0, -1.0, nan, inf})
    CAD_CHECK(fails(o::extrude_rounded_rect(kCenter, kSize, 5.0, 2, 0.0, 20.0, tol), E::bad_tolerance));
  for (const std::uint8_t axis : {std::uint8_t{3}, std::uint8_t{255}})
    CAD_CHECK(fails(o::extrude_rounded_rect(kCenter, kSize, 5.0, axis, 0.0, 20.0, kTol), E::bad_axis));
  for (const double off : {nan, inf, -inf})
    CAD_CHECK(fails(o::extrude_rounded_rect(kCenter, kSize, 5.0, 2, off, 20.0, kTol), E::bad_offset));
  for (const double h : {0.0, -20.0, nan, inf})
    CAD_CHECK(fails(o::extrude_rounded_rect(kCenter, kSize, 5.0, 2, 0.0, h, kTol), E::bad_height));
  // The ring's own reasons.
  {
    const o::ExtrudeRectResult r = o::extrude_rounded_rect(kCenter, kSize, 30.0, 2, 0.0, 20.0, kTol);
    CAD_CHECK(fails(r, E::ring) && r.ring == cad::geom::RingError::too_round && r.prism == o::RingPrismError::none);
  }
  {
    const o::ExtrudeRectResult r = o::extrude_rounded_rect(kCenter, kSize, 0.0, 2, 0.0, 20.0, kTol);
    CAD_CHECK(fails(r, E::ring) && r.ring == cad::geom::RingError::bad_radius);
  }
  {
    const o::ExtrudeRectResult r = o::extrude_rounded_rect(kCenter, {100.0, -60.0}, 5.0, 2, 0.0, 20.0, kTol);
    CAD_CHECK(fails(r, E::ring) && r.ring == cad::geom::RingError::bad_size);
  }
  {
    const o::ExtrudeRectResult r = o::extrude_rounded_rect({nan, 30.0}, kSize, 5.0, 1, 0.0, 20.0, kTol);
    CAD_CHECK(fails(r, E::ring) && r.ring == cad::geom::RingError::bad_center);
  }
  // On XZ the size is still (u, v): a v of 8 is too small for radius 5, a u of 8 likewise.
  CAD_CHECK(o::extrude_rounded_rect(kCenter, {100.0, 8.0}, 5.0, 1, 0.0, 20.0, kTol).ring == cad::geom::RingError::too_round);
  CAD_CHECK(o::extrude_rounded_rect(kCenter, {100.0, 12.0}, 5.0, 1, 0.0, 20.0, kTol).error == E::none);
  // The prism's reason: a height that is positive but not more than tol.
  {
    const o::ExtrudeRectResult r = o::extrude_rounded_rect(kCenter, kSize, 5.0, 2, 0.0, 0.5e-6, kTol);
    CAD_CHECK(fails(r, E::prism) && r.prism == o::RingPrismError::bad_height && r.ring == cad::geom::RingError::none);
  }
  // The first rule that applies is the one reported.
  CAD_CHECK(fails(o::extrude_rounded_rect(kCenter, kSize, 0.0, 9, nan, 0.0, 0.0), E::bad_tolerance));
  CAD_CHECK(fails(o::extrude_rounded_rect(kCenter, kSize, 0.0, 9, nan, 0.0, kTol), E::bad_axis));
  CAD_CHECK(fails(o::extrude_rounded_rect(kCenter, kSize, 0.0, 2, nan, 0.0, kTol), E::bad_offset));
  CAD_CHECK(fails(o::extrude_rounded_rect(kCenter, kSize, 0.0, 2, 0.0, 0.0, kTol), E::bad_height));
}
