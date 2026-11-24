// extrude_slot_test.cpp — acceptance tests for T-260: extrude_slot (cad/ops/extrude_slot.hpp), a
// slot — a rectangle whose two short sides are half circles — extruded from one of the three
// coordinate planes, with the role of every face.
//
// - on XY, YZ and XZ, long in u and long in v: a valid solid of the slot's area times the height,
//   placed where the profile says, with the roles end, start, two flat sides named by the
//   direction they face and two round ends named by the direction they bulge to;
// - the profile's (u, v) mean what they mean for extrude_polygon on each plane: on XZ a slot long
//   in u is long in X;
// - errors, in order: tolerance, axis, offset, height, the ring's reason (a square is no slot), the
//   prism's reason; body and roles are empty on failure.
#include "cad/ops/extrude_slot.hpp"
#include "cad_test.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include "cad/geom/cylinder.hpp"
#include "cad/geom/ring2.hpp"
#include "cad/mesh/curved_mesh.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/ops/extrude.hpp"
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

// The slot used throughout: 40 long and 12 wide about (50, 30); its area.
const std::array<double, 2> kCenter = {50.0, 30.0};
const double kArea = 28.0 * 12.0 + kPi * 36.0;

double volume(const t::Body& b) {
  const cad::mesh::CurvedMesh cm = cad::mesh::mesh_body(b, 512);
  if (cm.error != cad::mesh::CurvedMeshError::none || !cad::mesh::is_closed_oriented(cm.mesh)) return -1.0;
  return cad::mesh::mesh_volume(cm.mesh);
}

// A valid slot solid of height h: 6 faces, 2 half cylinders of radius 6, the right volume.
bool sound(const o::ExtrudeSlotResult& r, double h) {
  if (r.error != o::ExtrudeError::none || r.ring != cad::geom::RingError::none || r.prism != o::RingPrismError::none)
    return false;
  const t::Body& b = r.body;
  if (b.faces.size() != 6u || r.roles.size() != 6u || b.vertices.size() != 8u || b.cylinders.size() != 2u) return false;
  for (const cad::geom::Cylinder& c : b.cylinders)
    if (std::fabs(c.radius - 6.0) > 1e-9) return false;
  if (!t::check_topology(b).empty() || !t::check_geometry(b).empty()) return false;
  const double v = volume(b);
  return v > 0.0 && std::fabs(v - kArea * h) < 1e-4 * kArea * h;
}

// The vertices span exactly lo .. hi (the vertices are where the flat sides meet the round ends).
bool spans(const t::Body& b, double x0, double y0, double z0, double x1, double y1, double z1) {
  double lo[3] = {1e300, 1e300, 1e300}, hi[3] = {-1e300, -1e300, -1e300};
  for (const t::Vertex& v : b.vertices) {
    const double p[3] = {v.point.x, v.point.y, v.point.z};
    for (int k = 0; k < 3; ++k) {
      lo[k] = std::min(lo[k], p[k]);
      hi[k] = std::max(hi[k], p[k]);
    }
  }
  const double wl[3] = {x0, y0, z0}, wh[3] = {x1, y1, z1};
  for (int k = 0; k < 3; ++k)
    if (std::fabs(lo[k] - wl[k]) > 1e-9 || std::fabs(hi[k] - wh[k]) > 1e-9) return false;
  return true;
}

// One of the two cylinder axes passes through (x, y, z) (the coordinate along the axis is free:
// pass the cylinder origin's own value there).
bool has_axis_at(const t::Body& b, int free_axis, double x, double y, double z) {
  for (const cad::geom::Cylinder& c : b.cylinders) {
    const double o[3] = {c.frame.origin.x, c.frame.origin.y, c.frame.origin.z};
    const double w[3] = {x, y, z};
    bool ok = true;
    for (int k = 0; k < 3; ++k)
      if (k != free_axis && std::fabs(o[k] - w[k]) > 1e-9) ok = false;
    if (ok) return true;
  }
  return false;
}

}  // namespace

CAD_TEST(on_xy) {
  {  // long in u = X
    const o::ExtrudeSlotResult r = o::extrude_slot(kCenter, {40.0, 12.0}, 2, 2.0, 5.0, kTol);
    CAD_REQUIRE(sound(r, 5.0));
    CAD_CHECK(r.roles == Names({"end", "start", "side[-Y]", "round[+X]", "side[+Y]", "round[-X]"}));
    CAD_CHECK(spans(r.body, 36.0, 24.0, 2.0, 64.0, 36.0, 7.0));
    CAD_CHECK(has_axis_at(r.body, 2, 36.0, 30.0, 0.0) && has_axis_at(r.body, 2, 64.0, 30.0, 0.0));
    // Face 0 is the end, at offset + height; face 1 the start.
    CAD_CHECK(std::fabs(r.body.planes[r.body.faces[0].surface.index].origin.z - 7.0) < 1e-12);
    CAD_CHECK(std::fabs(r.body.planes[r.body.faces[1].surface.index].origin.z - 2.0) < 1e-12);
    CAD_CHECK(std::fabs(r.body.tol - kTol) <= 0.0);
  }
  {  // long in v = Y: the same slot turned
    const o::ExtrudeSlotResult r = o::extrude_slot(kCenter, {12.0, 40.0}, 2, 2.0, 5.0, kTol);
    CAD_REQUIRE(sound(r, 5.0));
    CAD_CHECK(r.roles == Names({"end", "start", "side[+X]", "round[+Y]", "side[-X]", "round[-Y]"}));
    CAD_CHECK(spans(r.body, 44.0, 16.0, 2.0, 56.0, 44.0, 7.0));
    CAD_CHECK(has_axis_at(r.body, 2, 50.0, 16.0, 0.0) && has_axis_at(r.body, 2, 50.0, 44.0, 0.0));
  }
}

CAD_TEST(on_yz) {
  // u is Y and v is Z; the solid runs from x = -4 to x = 3.
  const o::ExtrudeSlotResult r = o::extrude_slot(kCenter, {40.0, 12.0}, 0, -4.0, 7.0, kTol);
  CAD_REQUIRE(sound(r, 7.0));
  CAD_CHECK(r.roles == Names({"end", "start", "side[-Z]", "round[+Y]", "side[+Z]", "round[-Y]"}));
  CAD_CHECK(spans(r.body, -4.0, 36.0, 24.0, 3.0, 64.0, 36.0));
  CAD_CHECK(has_axis_at(r.body, 0, 0.0, 36.0, 30.0) && has_axis_at(r.body, 0, 0.0, 64.0, 30.0));
  const o::ExtrudeSlotResult q = o::extrude_slot(kCenter, {12.0, 40.0}, 0, -4.0, 7.0, kTol);
  CAD_REQUIRE(sound(q, 7.0));
  CAD_CHECK(q.roles == Names({"end", "start", "side[+Y]", "round[+Z]", "side[-Y]", "round[-Z]"}));
}

CAD_TEST(on_xz) {
  // u is X and v is Z, as for extrude_polygon; the solid runs from y = 5 to y = 12. Long in u
  // means long in X.
  const o::ExtrudeSlotResult r = o::extrude_slot(kCenter, {40.0, 12.0}, 1, 5.0, 7.0, kTol);
  CAD_REQUIRE(sound(r, 7.0));
  CAD_CHECK(r.roles == Names({"end", "start", "side[+Z]", "round[+X]", "side[-Z]", "round[-X]"}));
  CAD_CHECK(spans(r.body, 36.0, 5.0, 24.0, 64.0, 12.0, 36.0));
  CAD_CHECK(has_axis_at(r.body, 1, 36.0, 0.0, 30.0) && has_axis_at(r.body, 1, 64.0, 0.0, 30.0));
  // The end faces +Y and is at offset + height.
  const cad::geom::Plane& end = r.body.planes[r.body.faces[0].surface.index];
  CAD_CHECK(std::fabs(end.normal.y - 1.0) < 1e-12 && std::fabs(end.origin.y - 12.0) < 1e-12);
  // Long in v = Z.
  const o::ExtrudeSlotResult q = o::extrude_slot(kCenter, {12.0, 40.0}, 1, 5.0, 7.0, kTol);
  CAD_REQUIRE(sound(q, 7.0));
  CAD_CHECK(q.roles == Names({"end", "start", "side[-X]", "round[+Z]", "side[+X]", "round[-Z]"}));
  CAD_CHECK(spans(q.body, 44.0, 5.0, 16.0, 56.0, 12.0, 44.0));
}

CAD_TEST(errors) {
  using E = o::ExtrudeError;
  using G = cad::geom::RingError;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  const std::array<double, 2> size = {40.0, 12.0};
  const auto fails = [](const o::ExtrudeSlotResult& r, E e) {
    return r.error == e && r.body.faces.empty() && r.body.vertices.empty() && r.roles.empty();
  };
  for (const double tol : {0.0, -1.0, nan, inf}) CAD_CHECK(fails(o::extrude_slot(kCenter, size, 2, 0.0, 5.0, tol), E::bad_tolerance));
  for (const std::uint8_t axis : {std::uint8_t{3}, std::uint8_t{255}})
    CAD_CHECK(fails(o::extrude_slot(kCenter, size, axis, 0.0, 5.0, kTol), E::bad_axis));
  for (const double off : {nan, inf, -inf}) CAD_CHECK(fails(o::extrude_slot(kCenter, size, 2, off, 5.0, kTol), E::bad_offset));
  for (const double h : {0.0, -5.0, nan, inf}) CAD_CHECK(fails(o::extrude_slot(kCenter, size, 2, 0.0, h, kTol), E::bad_height));
  // The ring's own reasons: a square has no straight part, so it is no slot.
  {
    const o::ExtrudeSlotResult r = o::extrude_slot(kCenter, {12.0, 12.0}, 2, 0.0, 5.0, kTol);
    CAD_CHECK(fails(r, E::ring) && r.ring == G::too_round && r.prism == o::RingPrismError::none);
  }
  {
    const o::ExtrudeSlotResult r = o::extrude_slot(kCenter, {40.0, -12.0}, 1, 0.0, 5.0, kTol);
    CAD_CHECK(fails(r, E::ring) && r.ring == G::bad_size);
  }
  {
    const o::ExtrudeSlotResult r = o::extrude_slot({nan, 30.0}, size, 0, 0.0, 5.0, kTol);
    CAD_CHECK(fails(r, E::ring) && r.ring == G::bad_center);
  }
  // The prism's reason: a height that is positive but not more than tol.
  {
    const o::ExtrudeSlotResult r = o::extrude_slot(kCenter, size, 2, 0.0, 0.5e-6, kTol);
    CAD_CHECK(fails(r, E::prism) && r.prism == o::RingPrismError::bad_height && r.ring == G::none);
  }
  // The first rule that applies is the one reported.
  CAD_CHECK(fails(o::extrude_slot(kCenter, {12.0, 12.0}, 9, nan, 0.0, 0.0), E::bad_tolerance));
  CAD_CHECK(fails(o::extrude_slot(kCenter, {12.0, 12.0}, 9, nan, 0.0, kTol), E::bad_axis));
  CAD_CHECK(fails(o::extrude_slot(kCenter, {12.0, 12.0}, 2, nan, 0.0, kTol), E::bad_offset));
  CAD_CHECK(fails(o::extrude_slot(kCenter, {12.0, 12.0}, 2, 0.0, 0.0, kTol), E::bad_height));
}
