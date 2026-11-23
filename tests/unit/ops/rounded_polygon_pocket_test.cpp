// rounded_polygon_pocket_test.cpp — acceptance tests for T-236: rounded_polygon_pocket in
// cad/ops/polygon_pocket.hpp, a polygon pocket whose convex corners are rounded with one radius
// (rounded_polygon_ring, T-235).
//
// - a triangle in the milled top: valid body, 3 cylinder walls and 3 planar ones in turn, the volume;
// - every access direction, points listed anticlockwise and clockwise, a concave outline: the volume,
//   one cylinder of the radius along the access direction per convex corner, wall 0 the corner at the
//   file's first point, the reflex corner sharp, and `reversed` as polygon_pocket reports it;
// - errors: tolerance, depth and access first, then the ring's (the polygon's before the radius',
//   then too_round), no vertices, no face, placement; the input body is not changed.
#include "cad/ops/polygon_pocket.hpp"
#include "cad_test.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <vector>

#include "cad/geom/cylinder.hpp"
#include "cad/geom/plane.hpp"
#include "cad/geom/ring2.hpp"
#include "cad/geom/rounded_polygon_ring.hpp"
#include "cad/math/point2.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/mesh/curved_mesh.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/ops/face_mill.hpp"
#include "cad/ops/recess_op.hpp"
#include "cad/ops/stock.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"

namespace t = cad::topo;
namespace g = cad::geom;
namespace ops = cad::ops;
using cad::math::Point3;
using cad::math::Vec3;
using E = ops::RecessOpError;
using Pts = std::vector<std::array<double, 2>>;

namespace {

const double kTol = 1e-6;
const double kInf = std::numeric_limits<double>::infinity();
const double kNan = std::numeric_limits<double>::quiet_NaN();

bool near(double a, double b, double tol = 1e-9) { return std::fabs(a - b) <= tol; }
bool valid(const t::Body& b) { return t::check_topology(b).empty() && t::check_geometry(b).empty(); }

// A block 100 x 60 x 40: every pair of part axes has room for the test polygons.
t::Body stock() { return ops::make_stock({100.0, 60.0, 40.0}, kTol).body; }

ops::RecessOpResult cut(const t::Body& b, Vec3 access, const Pts& p, double depth, double radius, double tol = kTol) {
  return ops::rounded_polygon_pocket(b, access, std::span<const std::array<double, 2>>(p.data(), p.size()), depth,
                                     radius, tol);
}

double volume(const t::Body& b) {
  const cad::mesh::CurvedMesh cm = cad::mesh::mesh_body(b, 256);
  return cm.error == cad::mesh::CurvedMeshError::none ? cad::mesh::mesh_volume(cm.mesh) : -1.0;
}

// The area of the rounded outline (the same in any frame).
double rounded_area(const Pts& p, double radius) {
  std::vector<cad::math::Point2> q;
  for (const auto& a : p) q.push_back(cad::math::Point2{a[0], a[1]});
  const g::RingResult r = g::rounded_polygon_ring(std::span<const cad::math::Point2>(q.data(), q.size()), radius);
  return r.error == g::RingError::none ? g::ring_area(r.ring) : -1.0;
}

Pts reversed_list(const Pts& p) { return Pts(p.rbegin(), p.rend()); }

Point3 at3(int axis, int ai, int bi, double level, const std::array<double, 2>& q) {
  std::array<double, 3> c{};
  c[static_cast<std::size_t>(axis)] = level;
  c[static_cast<std::size_t>(ai)] = q[0];
  c[static_cast<std::size_t>(bi)] = q[1];
  return Point3{c[0], c[1], c[2]};
}

bool is_cylinder(const ops::RecessOpResult& r, std::size_t k) {
  return t::at(r.body, r.topo.walls[k]).surface.kind == t::SurfaceKind::cylinder;
}

bool is_plane(const ops::RecessOpResult& r, std::size_t k) {
  return t::at(r.body, r.topo.walls[k]).surface.kind == t::SurfaceKind::plane;
}

// The distance from p to the axis of wall k (a cylinder).
double axis_dist(const ops::RecessOpResult& r, std::size_t k, Point3 p) {
  const g::Cylinder& c = r.body.cylinders[t::at(r.body, r.topo.walls[k]).surface.index];
  const Vec3 d = p - c.frame.origin;
  const Vec3 n = c.frame.normal;
  const double along = cad::math::dot(d, n);
  return cad::math::length(d - n * along);
}

// Wall k is a plane through p.
bool plane_through(const ops::RecessOpResult& r, std::size_t k, Point3 p) {
  if (!is_plane(r, k)) return false;
  return near(g::signed_distance(r.body.planes[t::at(r.body, r.topo.walls[k]).surface.index], p), 0.0);
}

const Pts kTri = {{30.0, 20.0}, {52.0, 22.0}, {41.0, 34.0}};  // anticlockwise in (u, v); area 143
// Concave, anticlockwise (u in 20..40, v in 10..30); the corner at (30, 21) is the reflex one.
const Pts kEll = {{20.0, 10.0}, {40.0, 10.0}, {40.0, 20.0}, {30.0, 21.0}, {31.0, 30.0}, {20.0, 30.0}};

}  // namespace

CAD_TEST(in_the_milled_top) {
  const ops::FaceMillResult fm = ops::face_mill(stock(), Vec3{0.0, 0.0, 1.0}, 1.0, kTol);
  CAD_REQUIRE(fm.error == ops::FaceMillError::none && fm.floor.size() == 1u);
  const ops::RecessOpResult p = cut(fm.body, Vec3{0.0, 0.0, 1.0}, kTri, 8.0, 1.5);
  CAD_REQUIRE(p.error == E::none);
  CAD_CHECK(p.face.index == fm.floor[0]);
  CAD_CHECK(valid(p.body));
  CAD_REQUIRE(p.topo.walls.size() == 6u);
  // Corner k's arc, then the side that leaves it.
  for (std::size_t k = 0; k < 6; ++k) CAD_CHECK(k % 2 == 0 ? is_cylinder(p, k) : is_plane(p, k));
  CAD_CHECK(!p.reversed);
  const double area = rounded_area(kTri, 1.5);
  CAD_REQUIRE(area > 130.0 && area < 143.0);
  CAD_CHECK(near(volume(p.body), 100.0 * 60.0 * 39.0 - 8.0 * area, 0.05));
  // A sharp polygon pocket removes more.
  const ops::RecessOpResult sharp =
      ops::polygon_pocket(fm.body, Vec3{0.0, 0.0, 1.0}, std::span<const std::array<double, 2>>(kTri.data(), 3), 8.0, kTol);
  CAD_REQUIRE(sharp.error == E::none && sharp.topo.walls.size() == 3u);
  CAD_CHECK(volume(sharp.body) < volume(p.body) - 1.0);
}

CAD_TEST(every_direction_and_winding) {
  struct Dir {
    Vec3 access;
    int axis, ai, bi;
    double top;   // the level of the accessed face
    double sign;  // +1 when the pocket goes toward smaller coordinates
  };
  const Dir dirs[] = {
      {{0.0, 0.0, 1.0}, 2, 0, 1, 40.0, 1.0}, {{0.0, 0.0, -1.0}, 2, 0, 1, 0.0, -1.0},
      {{0.0, 1.0, 0.0}, 1, 0, 2, 60.0, 1.0}, {{0.0, -1.0, 0.0}, 1, 0, 2, 0.0, -1.0},
      {{1.0, 0.0, 0.0}, 0, 1, 2, 100.0, 1.0}, {{-1.0, 0.0, 0.0}, 0, 1, 2, 0.0, -1.0},
  };
  const double radius = 1.25;
  int reversed_seen = 0;
  int forward_seen = 0;
  for (const Dir& d : dirs) {
    for (const Pts& base : {kTri, kEll}) {
      for (const bool flip : {false, true}) {
        const Pts p = flip ? reversed_list(base) : base;
        const std::size_t n = p.size();
        const std::size_t convex = base.size() == 3u ? 3u : 5u;
        const ops::RecessOpResult r = cut(stock(), d.access, p, 5.0, radius);
        CAD_REQUIRE(r.error == E::none);
        CAD_CHECK(valid(r.body));
        CAD_CHECK(near(volume(r.body), 240000.0 - 5.0 * rounded_area(base, radius), 0.05));
        CAD_REQUIRE(r.topo.walls.size() == n + convex);
        // `reversed` is what the sharp pocket reports for the same list.
        const ops::RecessOpResult sharp =
            ops::polygon_pocket(stock(), d.access, std::span<const std::array<double, 2>>(p.data(), n), 5.0, kTol);
        CAD_REQUIRE(sharp.error == E::none);
        CAD_CHECK(r.reversed == sharp.reversed);
        (r.reversed ? reversed_seen : forward_seen) += 1;
        // One cylinder per convex corner, of the radius, along the access direction.
        std::size_t cylinders = 0;
        for (std::size_t k = 0; k < r.topo.walls.size(); ++k) {
          if (!is_cylinder(r, k)) continue;
          ++cylinders;
          const g::Cylinder& c = r.body.cylinders[t::at(r.body, r.topo.walls[k]).surface.index];
          CAD_CHECK(near(c.radius, radius));
          CAD_CHECK(near(std::fabs(cad::math::dot(c.frame.normal, d.access)), 1.0));
        }
        CAD_CHECK(cylinders == convex);
        // Wall 0 is the corner at the file's first point: its axis is nearer that point than any other.
        CAD_REQUIRE(is_cylinder(r, 0));
        const double d0 = axis_dist(r, 0, at3(d.axis, d.ai, d.bi, d.top, p[0]));
        CAD_CHECK(d0 > radius && d0 < 6.0 * radius);
        for (std::size_t i = 1; i < n; ++i) CAD_CHECK(axis_dist(r, 0, at3(d.axis, d.ai, d.bi, d.top, p[i])) > d0 + 1.0);
        // Wall 1 is the side that leaves it: a plane through the first point and one of its neighbours
        // (the next point of the ring, which is the file's last point when the list is reversed).
        const std::size_t next = r.reversed ? n - 1 : 1;
        CAD_CHECK(plane_through(r, 1, at3(d.axis, d.ai, d.bi, d.top, p[0])));
        CAD_CHECK(plane_through(r, 1, at3(d.axis, d.ai, d.bi, d.top - d.sign * 5.0, p[next])));
        // The reflex corner stays sharp: exactly one place where two planar walls follow each other,
        // and both pass through the reflex point.
        if (base.size() == 6u) {
          std::size_t pairs = 0;
          const Point3 reflex = at3(d.axis, d.ai, d.bi, d.top, {30.0, 21.0});
          for (std::size_t k = 0; k < r.topo.walls.size(); ++k) {
            const std::size_t k1 = (k + 1) % r.topo.walls.size();
            if (!is_plane(r, k) || !is_plane(r, k1)) continue;
            ++pairs;
            CAD_CHECK(plane_through(r, k, reflex) && plane_through(r, k1, reflex));
          }
          CAD_CHECK(pairs == 1u);
        }
      }
    }
  }
  // Both windings were met in the faces' own frames.
  CAD_CHECK(reversed_seen == 12 && forward_seen == 12);
}

CAD_TEST(errors) {
  const t::Body b = stock();
  const Vec3 up{0.0, 0.0, 1.0};
  const Pts two = {{30.0, 20.0}, {52.0, 22.0}};
  // The tolerance, the depth and the access direction come first, in that order.
  CAD_CHECK(cut(b, Vec3{0.0, 0.0, 2.0}, two, -1.0, 0.0, 0.0).error == E::bad_tolerance);
  CAD_CHECK(cut(b, Vec3{0.0, 0.0, 2.0}, two, -1.0, 0.0).error == E::bad_depth);
  CAD_CHECK(cut(b, up, kTri, kNan, 1.0).error == E::bad_depth);
  CAD_CHECK(cut(b, Vec3{0.0, 0.0, 2.0}, two, 5.0, 0.0).error == E::bad_access);
  // Then the ring: the polygon's own error before the radius'.
  {
    const ops::RecessOpResult r = cut(b, up, two, 5.0, 0.0);
    CAD_CHECK(r.error == E::ring && r.ring == g::RingError::too_few && !r.face.valid());
  }
  for (const double bad : {0.0, -1.0, kInf, kNan}) {
    const ops::RecessOpResult r = cut(b, up, kTri, 5.0, bad);
    CAD_CHECK(r.error == E::ring && r.ring == g::RingError::bad_radius && !r.face.valid() && !r.reversed);
    CAD_CHECK(r.body.faces.empty());
  }
  // The triangle's inscribed circle has radius about 5.1: 3.5 fits, 6 does not.
  CAD_CHECK(cut(b, up, kTri, 5.0, 3.5).error == E::none);
  {
    const ops::RecessOpResult r = cut(b, up, kTri, 5.0, 6.0);
    CAD_CHECK(r.error == E::ring && r.ring == g::RingError::too_round && !r.face.valid());
  }
  // A ring error is reported before the body is looked at.
  CAD_CHECK(cut(t::Body{}, up, kTri, 5.0, 0.0).error == E::ring);
  CAD_CHECK(cut(t::Body{}, up, kTri, 5.0, 1.0).error == E::no_vertices);
  // No face under the first point.
  CAD_CHECK(cut(b, up, {{130.0, 20.0}, {152.0, 22.0}, {141.0, 34.0}}, 5.0, 1.0).error == E::no_face);
  // The outline leaves the face; too deep.
  {
    const ops::RecessOpResult r = cut(b, up, {{30.0, 20.0}, {120.0, 22.0}, {41.0, 34.0}}, 5.0, 1.0);
    CAD_CHECK(r.error == E::placement && r.face.valid() && r.body.faces.empty());
  }
  CAD_CHECK(cut(b, up, kTri, 40.0, 1.0).error == E::placement);
  // The input body is not changed by a cut or by a failure.
  CAD_CHECK(b.faces.size() == 6u && valid(b));
  const ops::RecessOpResult ok = cut(b, up, kTri, 5.0, 1.0);
  CAD_CHECK(ok.error == E::none && ok.body.faces.size() == 13u && b.faces.size() == 6u);
}
