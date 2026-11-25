// ring_prism_cw_test.cpp — acceptance tests for T-279: make_ring_prism (cad/ops/ring_prism.hpp) over
// a ring with CLOCKWISE arcs (t1 < t0; D-020) — the rounded inside corners of an outline.
//
// - an L with every corner rounded: counts, the side over the clockwise arc is a REVERSED cylinder
//   and no other face is reversed; valid topology and geometry; a closed mesh whose volume tends to
//   ring area x height;
// - the circle edges under and over a clockwise arc: a flipped frame, a range that increases, and
//   end points at the edge's own vertices; the edges of anticlockwise arcs are as before;
// - a base plane that is not XY; a ring with two clockwise arcs, one of them ending below angle 0;
// - rings without clockwise arcs build exactly as before; an arc with t1 == t0 is still refused.
#include "cad/ops/ring_prism.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "cad/geom/circle.hpp"
#include "cad/geom/cylinder.hpp"
#include "cad/geom/filleted_polygon_ring.hpp"
#include "cad/geom/plane.hpp"
#include "cad/geom/ring2.hpp"
#include "cad/geom/rounded_polygon_ring.hpp"
#include "cad/math/point2.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/mesh/curved_mesh.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/geometry.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"

namespace g = cad::geom;
namespace o = cad::ops;
namespace t = cad::topo;
using cad::math::Point2;
using cad::math::Point3;
using cad::math::Vec3;
using Pts = std::vector<Point2>;

namespace {

constexpr double kTol = 1e-6;
const g::Plane kXY{};

bool near(double a, double b, double eps = 1e-9) { return std::fabs(a - b) <= eps; }
bool near(Point3 a, Point3 b, double eps = 1e-9) {
  return std::fabs(a.x - b.x) <= eps && std::fabs(a.y - b.y) <= eps && std::fabs(a.z - b.z) <= eps;
}
bool same(Vec3 a, Vec3 b) { return near(a.x, b.x) && near(a.y, b.y) && near(a.z, b.z); }

g::Ring filleted(const Pts& p, double r) {
  return g::filleted_polygon_ring(std::span<const Point2>(p.data(), p.size()), r).ring;
}

// The mesh volume of b with per_turn segments in a full turn, or -1 when the mesh is not a closed,
// outward-oriented surface.
double volume(const t::Body& b, std::uint32_t per_turn) {
  const cad::mesh::CurvedMesh cm = cad::mesh::mesh_body(b, per_turn);
  if (cm.error != cad::mesh::CurvedMeshError::none || !cad::mesh::is_closed_oriented(cm.mesh)) return -1.0;
  return cad::mesh::mesh_volume(cm.mesh);
}

bool valid(const t::Body& b) { return t::check_topology(b).empty() && t::check_geometry(b).empty(); }

const Pts kEll = {{0, 0}, {30, 0}, {30, 10}, {10, 10}, {10, 30}, {0, 30}};

}  // namespace

CAD_TEST(an_l_with_every_corner_rounded) {
  const g::Ring ring = filleted(kEll, 2.0);
  CAD_REQUIRE(ring.edges.size() == 12u);
  const o::RingPrismBuild p = o::make_ring_prism(ring, kXY, 5.0, kTol);
  CAD_REQUIRE(p.error == o::RingPrismError::none);
  const t::Body& b = p.body;
  CAD_CHECK(b.vertices.size() == 24u && b.edges.size() == 36u && b.faces.size() == 14u);
  CAD_CHECK(b.cylinders.size() == 6u && b.circles.size() == 12u);
  // Ring edge 6 is the clockwise arc: face 2 + 6 is the one reversed face, and it is a cylinder.
  for (std::size_t f = 0; f < b.faces.size(); ++f) CAD_CHECK(b.faces[f].reversed == (f == 8u));
  CAD_REQUIRE(b.faces[8].surface.kind == t::SurfaceKind::cylinder);
  const g::Cylinder& cyl = b.cylinders[b.faces[8].surface.index];
  // The cylinder itself is as for any arc: about the arc's center, along the base normal.
  CAD_CHECK(near(cyl.radius, 2.0) && near(cyl.frame.origin, Point3{12, 12, 0}) && same(cyl.frame.normal, Vec3{0, 0, 1}));
  CAD_CHECK(valid(b));
  // The mesh closes and its volume tends to area x height as the facets get finer.
  const double exact = g::ring_area(ring) * 5.0;
  const double v64 = volume(b, 64), v256 = volume(b, 256);
  CAD_CHECK(v64 > 0.0 && v256 > 0.0);
  CAD_CHECK(std::fabs(v256 - exact) < std::fabs(v64 - exact) + 1e-9 && std::fabs(v256 - exact) < 0.01);
}

CAD_TEST(the_circle_edges_of_a_clockwise_arc) {
  const g::Ring ring = filleted(kEll, 2.0);
  const o::RingPrismBuild p = o::make_ring_prism(ring, kXY, 5.0, kTol);
  CAD_REQUIRE(p.error == o::RingPrismError::none);
  const t::Body& b = p.body;
  const std::size_t m = ring.edges.size();
  // Bottom edge 6 and top edge 2m + 6 lie under and over the clockwise arc, which runs from
  // (12, 10) to (10, 12) about (12, 12): ring angles 3 pi / 2 down to pi.
  const double pi = 3.14159265358979323846;
  for (const std::size_t ei : {std::size_t{6}, 2 * m + 6}) {
    const t::Edge& e = b.edges[ei];
    const double z = ei == 6u ? 0.0 : 5.0;
    CAD_REQUIRE(e.curve.kind == t::CurveKind::circle);
    const g::Circle& c = b.circles[e.curve.index];
    CAD_CHECK(near(c.radius, 2.0) && near(c.frame.origin, Point3{12, 12, z}));
    // The frame is flipped: same x, y and normal negated, so the angle runs the other way round.
    CAD_CHECK(same(c.frame.x_dir, Vec3{1, 0, 0}) && same(c.frame.y_dir, Vec3{0, -1, 0}) && same(c.frame.normal, Vec3{0, 0, -1}));
    // The range is the ring's angles negated, and it increases.
    CAD_CHECK(near(e.t0, -1.5 * pi) && near(e.t1, -pi) && e.t0 < e.t1);
    // The curve at t0 and t1 is at the edge's own vertices, in order.
    CAD_CHECK(near(t::curve_point(b, e.curve, e.t0), t::at(b, e.v0).point) && near(t::at(b, e.v0).point, Point3{12, 10, z}));
    CAD_CHECK(near(t::curve_point(b, e.curve, e.t1), t::at(b, e.v1).point) && near(t::at(b, e.v1).point, Point3{10, 12, z}));
    // Half way it is on the arc's inner side: the point of the circle nearest the corner (10, 10).
    const double s = std::sqrt(2.0);
    CAD_CHECK(near(t::curve_point(b, e.curve, 0.5 * (e.t0 + e.t1)), Point3{12 - s, 12 - s, z}));
  }
  // An anticlockwise arc's edges are as before: the base frame and the ring's own range. Ring edge 0
  // is the corner at (0, 0): from pi to 3 pi / 2 about (2, 2).
  for (const std::size_t ei : {std::size_t{0}, 2 * m}) {
    const t::Edge& e = b.edges[ei];
    CAD_REQUIRE(e.curve.kind == t::CurveKind::circle);
    const g::Circle& c = b.circles[e.curve.index];
    CAD_CHECK(same(c.frame.y_dir, Vec3{0, 1, 0}) && same(c.frame.normal, Vec3{0, 0, 1}));
    CAD_CHECK(near(e.t0, pi) && near(e.t1, 1.5 * pi));
  }
}

CAD_TEST(another_plane_and_two_clockwise_arcs) {
  // A notch: reflex corners at (30, 10) and (20, 10); the first one's arc ends at angle -pi / 2.
  const Pts notch = {{0, 0}, {40, 0}, {40, 30}, {30, 30}, {30, 10}, {20, 10}, {20, 30}, {0, 30}};
  const g::Ring ring = filleted(notch, 2.0);
  CAD_REQUIRE(ring.edges.size() == 16u);
  CAD_REQUIRE(ring.edges[8].arc && ring.edges[8].t1 < 0.0);
  // The YZ plane at x = 7: ring x runs along +Y, ring y along +Z, the solid grows along +X.
  const g::Plane yz{Point3{7, 0, 0}, Vec3{0, 1, 0}, Vec3{0, 0, 1}, Vec3{1, 0, 0}};
  const o::RingPrismBuild p = o::make_ring_prism(ring, yz, 4.0, kTol);
  CAD_REQUIRE(p.error == o::RingPrismError::none);
  const t::Body& b = p.body;
  CAD_CHECK(b.faces.size() == 18u && valid(b));
  for (std::size_t f = 0; f < b.faces.size(); ++f) CAD_CHECK(b.faces[f].reversed == (f == 10u || f == 12u));
  // Bottom edge 8: from ring (30, 12) to (28, 10), that is part points (7, 30, 12) and (7, 28, 10).
  const t::Edge& e = b.edges[8];
  CAD_REQUIRE(e.curve.kind == t::CurveKind::circle);
  const g::Circle& c = b.circles[e.curve.index];
  CAD_CHECK(same(c.frame.x_dir, Vec3{0, 1, 0}) && same(c.frame.y_dir, Vec3{0, 0, -1}) && same(c.frame.normal, Vec3{-1, 0, 0}));
  CAD_CHECK(e.t0 < e.t1 && near(e.t0, 0.0) && near(e.t1, 1.5707963267948966));
  CAD_CHECK(near(t::curve_point(b, e.curve, e.t0), Point3{7, 30, 12}) && near(t::curve_point(b, e.curve, e.t1), Point3{7, 28, 10}));
  const double exact = g::ring_area(ring) * 4.0;
  const double v = volume(b, 256);
  CAD_CHECK(v > 0.0 && std::fabs(v - exact) < 0.02);
}

CAD_TEST(rings_without_clockwise_arcs_are_unchanged) {
  const Pts tri = {{0, 0}, {40, 0}, {10, 30}};
  const g::Ring a = g::rounded_polygon_ring(std::span<const Point2>(tri.data(), tri.size()), 3.0).ring;
  const o::RingPrismBuild p = o::make_ring_prism(a, kXY, 5.0, kTol);
  CAD_REQUIRE(p.error == o::RingPrismError::none);
  for (const t::Face& f : p.body.faces) CAD_CHECK(!f.reversed);
  for (const g::Circle& c : p.body.circles) CAD_CHECK(same(c.frame.y_dir, Vec3{0, 1, 0}) && same(c.frame.normal, Vec3{0, 0, 1}));
  for (const t::Edge& e : p.body.edges) CAD_CHECK(e.t0 < e.t1);
  CAD_CHECK(valid(p.body));
  // An arc that sweeps nothing is still refused; one that sweeps backwards no longer is.
  g::Ring z = a;
  z.edges[0].t1 = z.edges[0].t0;
  const o::RingPrismBuild bad = o::make_ring_prism(z, kXY, 5.0, kTol);
  CAD_CHECK(bad.error == o::RingPrismError::bad_ring && bad.body.faces.empty());
}
