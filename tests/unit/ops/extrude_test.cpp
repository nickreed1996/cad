// extrude_test.cpp — acceptance tests for T-237: extrude_polygon in cad/ops/extrude.hpp, the solid of
// `op extrude` (D-015) for a straight-sided profile: the prism over a polygon in one of the three
// coordinate planes, from the plane's offset toward the positive normal.
//
// - a rectangle on XY: the box, face 0 the end, face 1 the start, the sides;
// - all three planes, points listed either way round, a concave outline, an offset: a valid body in
//   the right place, the volume, start and end planes facing out, and side k over the file's edge
//   side_edge[k];
// - errors in order: tolerance, axis, offset, height, the ring's, the prism's; a failure has no body.
#include "cad/ops/extrude.hpp"
#include "cad_test.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <vector>

#include "cad/geom/plane.hpp"
#include "cad/geom/ring2.hpp"
#include "cad/math/box3.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/mesh/curved_mesh.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/ops/prism.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"

namespace t = cad::topo;
namespace g = cad::geom;
namespace ops = cad::ops;
using cad::math::Point3;
using cad::math::Vec3;
using E = ops::ExtrudeError;
using Pts = std::vector<std::array<double, 2>>;

namespace {

const double kTol = 1e-6;
const double kInf = std::numeric_limits<double>::infinity();
const double kNan = std::numeric_limits<double>::quiet_NaN();

bool near(double a, double b, double tol = 1e-9) { return std::fabs(a - b) <= tol; }
bool valid(const t::Body& b) { return t::check_topology(b).empty() && t::check_geometry(b).empty(); }

ops::ExtrudeResult ex(const Pts& p, std::uint8_t axis, double offset, double height, double tol = kTol) {
  return ops::extrude_polygon(std::span<const std::array<double, 2>>(p.data(), p.size()), axis, offset, height, tol);
}

double volume(const t::Body& b) {
  const cad::mesh::CurvedMesh cm = cad::mesh::mesh_body(b, 64);
  return cm.error == cad::mesh::CurvedMeshError::none ? cad::mesh::mesh_volume(cm.mesh) : -1.0;
}

// The part point of profile point q at `level` on `axis` (D-012: the other two axes in x, y, z order).
Point3 at3(std::uint8_t axis, double level, const std::array<double, 2>& q) {
  if (axis == 0u) return Point3{level, q[0], q[1]};
  if (axis == 1u) return Point3{q[0], level, q[1]};
  return Point3{q[0], q[1], level};
}

Vec3 unit(std::uint8_t axis) { return Vec3{axis == 0u ? 1.0 : 0.0, axis == 1u ? 1.0 : 0.0, axis == 2u ? 1.0 : 0.0}; }

// The outward normal of face f (a plane).
Vec3 outward(const t::Body& b, std::uint32_t f) {
  const t::Face& face = b.faces[f];
  const Vec3 n = b.planes[face.surface.index].normal;
  return face.reversed ? -n : n;
}

double dist(const t::Body& b, std::uint32_t f, Point3 p) {
  return g::signed_distance(b.planes[b.faces[f].surface.index], p);
}

// Everything a good extrude of p must be.
bool good(const ops::ExtrudeResult& r, const Pts& p, std::uint8_t axis, double offset, double height, double area) {
  const std::size_t n = p.size();
  if (r.error != E::none || r.ring != g::RingError::none || r.prism != ops::PrismError::none) return false;
  if (!valid(r.body) || r.body.faces.size() != n + 2 || r.side_edge.size() != n) return false;
  if (!near(volume(r.body), area * height, 1e-6)) return false;
  const Vec3 a = unit(axis);
  // Face 0 is the end, facing +axis at offset + height; face 1 the start, facing -axis at offset.
  for (std::uint32_t f = 0; f < r.body.faces.size(); ++f)
    if (r.body.faces[f].surface.kind != t::SurfaceKind::plane) return false;
  if (!near(cad::math::dot(outward(r.body, ops::kExtrudeEnd), a), 1.0)) return false;
  if (!near(cad::math::dot(outward(r.body, ops::kExtrudeStart), a), -1.0)) return false;
  if (!near(dist(r.body, ops::kExtrudeEnd, at3(axis, offset + height, p[0])), 0.0)) return false;
  if (!near(dist(r.body, ops::kExtrudeStart, at3(axis, offset, p[0])), 0.0)) return false;
  // Side k stands over the file's edge side_edge[k]: it holds both ends of it at both levels and no
  // other point of the file, and every edge has one side.
  std::vector<int> seen(n, 0);
  for (std::size_t k = 0; k < n; ++k) {
    const std::uint32_t f = ops::kExtrudeFirstSide + static_cast<std::uint32_t>(k);
    const std::uint32_t e = r.side_edge[k];
    if (e >= n) return false;
    seen[e] += 1;
    if (!near(cad::math::dot(outward(r.body, f), a), 0.0)) return false;
    for (const double level : {offset, offset + height}) {
      if (!near(dist(r.body, f, at3(axis, level, p[e])), 0.0)) return false;
      if (!near(dist(r.body, f, at3(axis, level, p[(e + 1) % n])), 0.0)) return false;
    }
    for (std::size_t i = 0; i < n; ++i) {
      if (i == e || i == (e + 1) % n) continue;
      if (near(dist(r.body, f, at3(axis, offset, p[i])), 0.0, 1e-3)) return false;
    }
  }
  for (const int s : seen)
    if (s != 1) return false;
  // The vertices are the file's points at the two levels.
  if (r.body.vertices.size() != 2 * n) return false;
  for (const auto& q : p) {
    for (const double level : {offset, offset + height}) {
      const Point3 want = at3(axis, level, q);
      bool found = false;
      for (const t::Vertex& v : r.body.vertices)
        if (near(v.point.x, want.x) && near(v.point.y, want.y) && near(v.point.z, want.z)) found = true;
      if (!found) return false;
    }
  }
  return true;
}

const Pts kRect = {{0.0, 0.0}, {100.0, 0.0}, {100.0, 60.0}, {0.0, 60.0}};
const Pts kTri = {{30.0, 20.0}, {52.0, 22.0}, {41.0, 34.0}};  // area 143
// Concave, no three corners on a line.
const Pts kEll = {{20.0, 10.0}, {40.0, 10.0}, {40.0, 20.0}, {30.0, 21.0}, {31.0, 30.0}, {20.0, 30.0}};

double area_of(const Pts& p) {
  double a = 0.0;
  for (std::size_t i = 0; i < p.size(); ++i) {
    const auto& u = p[i];
    const auto& v = p[(i + 1) % p.size()];
    a += u[0] * v[1] - v[0] * u[1];
  }
  return std::fabs(a) / 2.0;
}

}  // namespace

CAD_TEST(box_on_xy) {
  const ops::ExtrudeResult r = ex(kRect, 2, 0.0, 20.0);
  CAD_REQUIRE(good(r, kRect, 2, 0.0, 20.0, 6000.0));
  CAD_CHECK(ops::kExtrudeEnd == 0u && ops::kExtrudeStart == 1u && ops::kExtrudeFirstSide == 2u);
  // Anticlockwise on XY: side k is over the file's edge k, the first point first.
  CAD_CHECK(r.side_edge == std::vector<std::uint32_t>({0u, 1u, 2u, 3u}));
  CAD_CHECK(near(cad::math::dot(outward(r.body, 2), Vec3{0.0, -1.0, 0.0}), 1.0));
  CAD_CHECK(near(cad::math::dot(outward(r.body, 3), Vec3{1.0, 0.0, 0.0}), 1.0));
  CAD_CHECK(near(r.body.tol, kTol));
  // The first vertex is the file's first point, on the start plane.
  CAD_CHECK(near(r.body.vertices[0].point.x, 0.0) && near(r.body.vertices[0].point.y, 0.0) &&
            near(r.body.vertices[0].point.z, 0.0));
  // Listed clockwise: the same box; the base keeps the first point and runs the other way, so side 0
  // is over the file's last edge.
  const Pts cw = {{0.0, 0.0}, {0.0, 60.0}, {100.0, 60.0}, {100.0, 0.0}};
  const ops::ExtrudeResult c = ex(cw, 2, 0.0, 20.0);
  CAD_REQUIRE(good(c, cw, 2, 0.0, 20.0, 6000.0));
  CAD_CHECK(c.side_edge == std::vector<std::uint32_t>({3u, 2u, 1u, 0u}));
}

CAD_TEST(planes_windings_offsets) {
  for (std::uint8_t axis = 0; axis < 3; ++axis) {
    for (const Pts& base : {kRect, kTri, kEll}) {
      for (const bool flip : {false, true}) {
        const Pts p = flip ? Pts(base.rbegin(), base.rend()) : base;
        for (const double offset : {0.0, 5.0, -12.5}) {
          const ops::ExtrudeResult r = ex(p, axis, offset, 7.5);
          CAD_CHECK(good(r, p, axis, offset, 7.5, area_of(base)));
        }
      }
    }
  }
  // On XZ the profile's (u, v) = (x, z) turns the other way seen from +Y: an anticlockwise list has
  // its base reversed there, and a clockwise one does not.
  CAD_CHECK(ex(kRect, 1, 0.0, 5.0).side_edge == std::vector<std::uint32_t>({3u, 2u, 1u, 0u}));
  CAD_CHECK(ex(kRect, 0, 0.0, 5.0).side_edge == std::vector<std::uint32_t>({0u, 1u, 2u, 3u}));
  const Pts cw = {{0.0, 0.0}, {0.0, 60.0}, {100.0, 60.0}, {100.0, 0.0}};
  CAD_CHECK(ex(cw, 1, 0.0, 5.0).side_edge == std::vector<std::uint32_t>({0u, 1u, 2u, 3u}));
  // The box of a triangle on YZ at offset 5: x from 5 to 12.5, y and z the profile's.
  const ops::ExtrudeResult r = ex(kTri, 0, 5.0, 7.5);
  CAD_REQUIRE(r.error == E::none);
  cad::math::Box3 box{};
  for (const t::Vertex& v : r.body.vertices) box = cad::math::expanded(box, v.point);
  CAD_CHECK(near(box.lo.x, 5.0) && near(box.hi.x, 12.5) && near(box.lo.y, 30.0) && near(box.hi.y, 52.0) &&
            near(box.lo.z, 20.0) && near(box.hi.z, 34.0));
}

CAD_TEST(errors) {
  const auto fails = [](const ops::ExtrudeResult& r, E e) {
    return r.error == e && r.body.faces.empty() && r.side_edge.empty();
  };
  const Pts two = {{0.0, 0.0}, {1.0, 0.0}};
  // In order: tolerance, axis, offset, height, ring, prism.
  for (const double bad : {0.0, -1.0, kInf, kNan}) CAD_CHECK(fails(ex(two, 3, kNan, 0.0, bad), E::bad_tolerance));
  CAD_CHECK(fails(ex(two, 3, kNan, 0.0), E::bad_axis) && fails(ex(kRect, 255, 0.0, 1.0), E::bad_axis));
  CAD_CHECK(fails(ex(two, 2, kNan, 0.0), E::bad_offset) && fails(ex(kRect, 2, kInf, 1.0), E::bad_offset) &&
            fails(ex(kRect, 2, -kInf, 1.0), E::bad_offset));
  for (const double bad : {0.0, -5.0, kInf, kNan}) CAD_CHECK(fails(ex(two, 2, 0.0, bad), E::bad_height));
  {
    const ops::ExtrudeResult r = ex(two, 2, 0.0, 1.0);
    CAD_CHECK(fails(r, E::ring) && r.ring == g::RingError::too_few && r.prism == ops::PrismError::none);
    const ops::ExtrudeResult x = ex({{0.0, 0.0}, {10.0, 10.0}, {10.0, 0.0}, {0.0, 10.0}}, 1, 0.0, 1.0);
    CAD_CHECK(fails(x, E::ring) && x.ring == g::RingError::crossing);
    const ops::ExtrudeResult d = ex({{0.0, 0.0}, {5.0, 0.0}, {10.0, 0.0}, {10.0, 10.0}}, 0, 0.0, 1.0);
    CAD_CHECK(fails(d, E::ring) && d.ring == g::RingError::degenerate);
  }
  // The prism's own checks: a height not above the tolerance, an edge not longer than it.
  {
    const ops::ExtrudeResult r = ex(kRect, 2, 0.0, 1e-7);
    CAD_CHECK(fails(r, E::prism) && r.prism == ops::PrismError::flat && r.ring == g::RingError::none);
    const ops::ExtrudeResult s = ex({{0.0, 0.0}, {1e-7, 0.0}, {1.0, 1.0}}, 2, 0.0, 1.0);
    CAD_CHECK(fails(s, E::prism) && s.prism == ops::PrismError::degenerate_base);
  }
  const ops::ExtrudeResult none{};
  CAD_CHECK(none.error == E::none && none.ring == g::RingError::none && none.prism == ops::PrismError::none &&
            none.body.faces.empty() && none.side_edge.empty());
}
