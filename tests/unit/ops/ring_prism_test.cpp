// ring_prism_test.cpp — acceptance tests for T-249: make_ring_prism (cad/ops/ring_prism.hpp), the
// solid over a ring with lines and arcs: plane ends, a plane side over each line and a cylinder side
// over each arc.
//
// - a rounded rectangle, a slot, a rounded polygon and a plain polygon on the XY plane: entity
//   counts, vertex positions, which faces are planes and which cylinders, nothing reversed, valid
//   topology and geometry, a closed mesh whose volume tends to ring area x height;
// - the surfaces and curves themselves: end planes, a side plane's outward normal, a cylinder's axis
//   and radius, a circle edge's frame and range, a line edge's range;
// - a base plane that is not XY (the YZ plane moved along X);
// - errors, in order: tolerance, height, ring; the body is empty on failure.
#include "cad/ops/ring_prism.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

#include "cad/geom/circle.hpp"
#include "cad/geom/cylinder.hpp"
#include "cad/geom/plane.hpp"
#include "cad/geom/polygon_ring.hpp"
#include "cad/geom/ring2.hpp"
#include "cad/geom/rounded_polygon_ring.hpp"
#include "cad/geom/slot_ring.hpp"
#include "cad/math/point2.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/mesh/curved_mesh.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"

namespace g = cad::geom;
namespace o = cad::ops;
namespace t = cad::topo;
using cad::math::Point2;
using cad::math::Point3;
using cad::math::Vec3;

namespace {

constexpr double kTol = 1e-6;

bool near(Point3 a, Point3 b, double eps = 1e-12) {
  return std::fabs(a.x - b.x) <= eps && std::fabs(a.y - b.y) <= eps && std::fabs(a.z - b.z) <= eps;
}
bool near(Vec3 a, Vec3 b, double eps = 1e-12) {
  return std::fabs(a.x - b.x) <= eps && std::fabs(a.y - b.y) <= eps && std::fabs(a.z - b.z) <= eps;
}

// The mesh volume with `per_turn` segments per full turn, or -1 when the body does not mesh into a
// closed, outward-oriented surface.
double volume(const t::Body& b, std::uint32_t per_turn) {
  const cad::mesh::CurvedMesh cm = cad::mesh::mesh_body(b, per_turn);
  if (cm.error != cad::mesh::CurvedMeshError::none || !cad::mesh::is_closed_oriented(cm.mesh)) return -1.0;
  return cad::mesh::mesh_volume(cm.mesh);
}

// Everything that holds for any ring prism: counts, vertex positions, surface kinds by ring edge,
// curve kinds by ring edge, no reversed face, validity, and the volume against the ring's area.
bool sound(const o::RingPrismBuild& p, const g::Ring& ring, const g::Plane& base, double height) {
  if (p.error != o::RingPrismError::none) return false;
  const t::Body& b = p.body;
  const std::size_t m = ring.edges.size();
  if (b.vertices.size() != 2 * m || b.edges.size() != 3 * m || b.faces.size() != m + 2) return false;
  if (std::fabs(b.tol - kTol) > 0.0) return false;
  const Vec3 up = base.normal * height;
  std::size_t arcs = 0;
  for (std::size_t k = 0; k < m; ++k) {
    const g::RingEdge& re = ring.edges[k];
    const Point3 q = g::point_at(base, re.start.x, re.start.y);
    if (!near(b.vertices[k].point, q) || !near(b.vertices[m + k].point, q + up)) return false;
    const t::SurfaceKind want = re.arc ? t::SurfaceKind::cylinder : t::SurfaceKind::plane;
    if (b.faces[2 + k].surface.kind != want) return false;
    const t::CurveKind curve = re.arc ? t::CurveKind::circle : t::CurveKind::line;
    if (b.edges[k].curve.kind != curve || b.edges[2 * m + k].curve.kind != curve) return false;
    if (b.edges[m + k].curve.kind != t::CurveKind::line) return false;
    if (re.arc) ++arcs;
  }
  if (b.faces[0].surface.kind != t::SurfaceKind::plane || b.faces[1].surface.kind != t::SurfaceKind::plane) return false;
  if (b.planes.size() != m + 2 - arcs || b.cylinders.size() != arcs) return false;
  if (b.circles.size() != 2 * arcs || b.lines.size() != 3 * m - 2 * arcs) return false;
  for (const t::Face& f : b.faces)
    if (f.reversed || !f.alive) return false;
  if (!t::check_topology(b).empty() || !t::check_geometry(b).empty()) return false;
  // The mesh is inscribed, so its volume comes up to the true one from below as the arcs are refined.
  const double exact = g::ring_area(ring) * height;
  const double coarse = volume(b, 16), fine = volume(b, 512);
  if (coarse < 0.0 || fine < 0.0) return false;
  if (arcs == 0) return std::fabs(fine - exact) < 1e-6 * exact;
  return coarse < fine && fine < exact + 1e-9 * exact && exact - fine < 1e-4 * exact && exact - coarse > exact - fine;
}

const g::Plane kXY{};  // origin 0, x_dir +X, y_dir +Y, normal +Z

g::Ring rounded_rect() { return g::rounded_rect_ring({50.0, 30.0}, {100.0, 60.0}, 5.0).ring; }

}  // namespace

CAD_TEST(the_shapes) {
  {
    const g::Ring ring = rounded_rect();
    CAD_REQUIRE(ring.edges.size() == 8u);
    const o::RingPrismBuild p = o::make_ring_prism(ring, kXY, 20.0, kTol);
    CAD_CHECK(sound(p, ring, kXY, 20.0));
    CAD_CHECK(std::fabs(volume(p.body, 512) - (6000.0 - (100.0 - 25.0 * 3.14159265358979323846)) * 20.0) < 2.0);
  }
  {
    const g::Ring ring = g::slot_ring({0.0, 0.0}, {40.0, 12.0}).ring;
    CAD_REQUIRE(ring.edges.size() == 4u);
    CAD_CHECK(sound(o::make_ring_prism(ring, kXY, 3.0, kTol), ring, kXY, 3.0));
  }
  {  // an L with every convex corner rounded: the reflex corner stays sharp
    const std::vector<Point2> pts = {{0.0, 0.0}, {60.0, 0.0}, {60.0, 20.0}, {20.0, 20.0}, {20.0, 50.0}, {0.0, 50.0}};
    const g::RingResult rr = g::rounded_polygon_ring(pts, 4.0);
    CAD_REQUIRE(rr.error == g::RingError::none && rr.ring.edges.size() == 11u);
    CAD_CHECK(sound(o::make_ring_prism(rr.ring, kXY, 7.5, kTol), rr.ring, kXY, 7.5));
  }
  {  // lines only: an ordinary prism
    const std::vector<Point2> pts = {{0.0, 0.0}, {30.0, 0.0}, {30.0, 10.0}, {12.0, 22.0}, {0.0, 10.0}};
    const g::RingResult rr = g::polygon_ring(pts);
    CAD_REQUIRE(rr.error == g::RingError::none && rr.ring.edges.size() == 5u);
    const o::RingPrismBuild p = o::make_ring_prism(rr.ring, kXY, 2.0, kTol);
    CAD_CHECK(sound(p, rr.ring, kXY, 2.0) && p.body.cylinders.empty() && p.body.circles.empty());
  }
}

CAD_TEST(surfaces_and_curves) {
  const g::Ring ring = rounded_rect();
  const o::RingPrismBuild p = o::make_ring_prism(ring, kXY, 20.0, kTol);
  CAD_REQUIRE(p.error == o::RingPrismError::none && p.body.faces.size() == 10u && p.body.edges.size() == 24u);
  const t::Body& b = p.body;
  // Face 0 is the end (top), face 1 the start (bottom); their normals point out of the solid.
  const g::Plane& top = b.planes[b.faces[0].surface.index];
  const g::Plane& bottom = b.planes[b.faces[1].surface.index];
  CAD_CHECK(near(top.origin, Point3{0.0, 0.0, 20.0}) && near(top.normal, Vec3{0.0, 0.0, 1.0}));
  CAD_CHECK(near(top.x_dir, Vec3{1.0, 0.0, 0.0}) && near(top.y_dir, Vec3{0.0, 1.0, 0.0}));
  CAD_CHECK(near(bottom.origin, Point3{0.0, 0.0, 0.0}) && near(bottom.normal, Vec3{0.0, 0.0, -1.0}));
  CAD_CHECK(near(bottom.x_dir, Vec3{1.0, 0.0, 0.0}) && near(bottom.y_dir, Vec3{0.0, -1.0, 0.0}));
  // Ring edge 0 is the bottom line (5,0) -> (95,0): its side faces -Y and its plane's x runs along it.
  CAD_REQUIRE(!ring.edges[0].arc && ring.edges[1].arc);
  const g::Plane& side = b.planes[b.faces[2].surface.index];
  CAD_CHECK(near(side.origin, Point3{5.0, 0.0, 0.0}) && near(side.normal, Vec3{0.0, -1.0, 0.0}));
  CAD_CHECK(near(side.x_dir, Vec3{1.0, 0.0, 0.0}));
  // Ring edge 2 is the right line: its side faces +X.
  CAD_CHECK(near(b.planes[b.faces[4].surface.index].normal, Vec3{1.0, 0.0, 0.0}));
  // Ring edge 1 is the corner about (95, 5): a cylinder of radius 5 on that axis, in the base's frame.
  const g::Cylinder& cyl = b.cylinders[b.faces[3].surface.index];
  CAD_CHECK(near(cyl.frame.origin, Point3{95.0, 5.0, 0.0}) && near(cyl.frame.normal, Vec3{0.0, 0.0, 1.0}));
  CAD_CHECK(near(cyl.frame.x_dir, Vec3{1.0, 0.0, 0.0}) && near(cyl.frame.y_dir, Vec3{0.0, 1.0, 0.0}));
  CAD_CHECK(std::fabs(cyl.radius - 5.0) < 1e-12);
  // Its two circle edges: edge 1 on the start plane and edge 16 + 1 on the end plane, both running
  // with the ring, in the base's frame, over the ring edge's own angles.
  const t::Edge& lo = b.edges[1];
  const t::Edge& hi = b.edges[17];
  CAD_REQUIRE(lo.curve.kind == t::CurveKind::circle && hi.curve.kind == t::CurveKind::circle);
  CAD_CHECK(lo.v0.index == 1u && lo.v1.index == 2u && hi.v0.index == 9u && hi.v1.index == 10u);
  const g::Circle& clo = b.circles[lo.curve.index];
  const g::Circle& chi = b.circles[hi.curve.index];
  CAD_CHECK(near(clo.frame.origin, Point3{95.0, 5.0, 0.0}) && near(chi.frame.origin, Point3{95.0, 5.0, 20.0}));
  CAD_CHECK(near(clo.frame.normal, Vec3{0.0, 0.0, 1.0}) && near(chi.frame.normal, Vec3{0.0, 0.0, 1.0}));
  CAD_CHECK(near(clo.frame.x_dir, Vec3{1.0, 0.0, 0.0}) && near(chi.frame.y_dir, Vec3{0.0, 1.0, 0.0}));
  CAD_CHECK(std::fabs(clo.radius - 5.0) < 1e-12 && std::fabs(chi.radius - 5.0) < 1e-12);
  CAD_CHECK(std::fabs(lo.t0 - ring.edges[1].t0) <= 0.0 && std::fabs(lo.t1 - ring.edges[1].t1) <= 0.0);
  CAD_CHECK(std::fabs(hi.t0 - ring.edges[1].t0) <= 0.0 && std::fabs(hi.t1 - ring.edges[1].t1) <= 0.0);
  // Line edges: 0 .. length. Edge 0 is 90 long, the vertical edge 8 is the height.
  CAD_CHECK(std::fabs(b.edges[0].t0) <= 0.0 && std::fabs(b.edges[0].t1 - 90.0) < 1e-12);
  CAD_CHECK(b.edges[8].v0.index == 0u && b.edges[8].v1.index == 8u);
  CAD_CHECK(std::fabs(b.edges[8].t0) <= 0.0 && std::fabs(b.edges[8].t1 - 20.0) < 1e-12);
  CAD_CHECK(std::fabs(b.edges[16].t1 - 90.0) < 1e-12);
}

CAD_TEST(another_base_plane) {
  // The YZ plane moved 5 along X: ring x is world Y, ring y is world Z, the solid grows along +X.
  const g::Plane yz{Point3{5.0, 0.0, 0.0}, Vec3{0.0, 1.0, 0.0}, Vec3{0.0, 0.0, 1.0}, Vec3{1.0, 0.0, 0.0}};
  const g::Ring ring = rounded_rect();
  const o::RingPrismBuild p = o::make_ring_prism(ring, yz, 7.0, kTol);
  CAD_REQUIRE(sound(p, ring, yz, 7.0));
  const t::Body& b = p.body;
  CAD_CHECK(near(b.vertices[0].point, Point3{5.0, 5.0, 0.0}) && near(b.vertices[8].point, Point3{12.0, 5.0, 0.0}));
  CAD_CHECK(near(b.planes[b.faces[0].surface.index].normal, Vec3{1.0, 0.0, 0.0}));
  CAD_CHECK(near(b.planes[b.faces[0].surface.index].origin, Point3{12.0, 0.0, 0.0}));
  CAD_CHECK(near(b.planes[b.faces[1].surface.index].normal, Vec3{-1.0, 0.0, 0.0}));
  const g::Cylinder& cyl = b.cylinders[b.faces[3].surface.index];
  CAD_CHECK(near(cyl.frame.origin, Point3{5.0, 95.0, 5.0}) && near(cyl.frame.normal, Vec3{1.0, 0.0, 0.0}));
  CAD_CHECK(near(b.circles[b.edges[17].curve.index].frame.origin, Point3{12.0, 95.0, 5.0}));
  for (const t::Vertex& v : b.vertices) CAD_CHECK(v.point.x > 5.0 - 1e-12 && v.point.x < 12.0 + 1e-12);
}

CAD_TEST(errors) {
  using E = o::RingPrismError;
  const g::Ring ring = rounded_rect();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  const auto fails = [](const o::RingPrismBuild& p, E e) {
    return p.error == e && p.body.faces.empty() && p.body.vertices.empty() && p.body.planes.empty();
  };
  for (const double tol : {0.0, -1e-6, nan, inf}) CAD_CHECK(fails(o::make_ring_prism(ring, kXY, 20.0, tol), E::bad_tolerance));
  // The height must be finite and more than tol.
  for (const double h : {0.0, -20.0, nan, inf, kTol, 0.5e-6}) CAD_CHECK(fails(o::make_ring_prism(ring, kXY, h, kTol), E::bad_height));
  CAD_CHECK(o::make_ring_prism(ring, kXY, 2e-6, kTol).error == E::none);
  // Too few ring edges: no ring, a full circle, two lines (two edges with an arc are a prism since
  // T-397; ring_prism_two_test.cpp covers them).
  CAD_CHECK(fails(o::make_ring_prism(g::Ring{}, kXY, 20.0, kTol), E::bad_ring));
  const g::Ring circle = g::circle_ring({0.0, 0.0}, 5.0).ring;
  CAD_REQUIRE(circle.edges.size() == 1u);
  CAD_CHECK(fails(o::make_ring_prism(circle, kXY, 20.0, kTol), E::bad_ring));
  {
    CAD_REQUIRE(!ring.edges[0].arc && !ring.edges[2].arc);
    const g::Ring two{{ring.edges[0], ring.edges[2]}};
    CAD_CHECK(fails(o::make_ring_prism(two, kXY, 20.0, kTol), E::bad_ring));
  }
  // A ring edge that is not a usable edge.
  {
    g::Ring r = ring;
    r.edges[2].start.y = nan;
    CAD_CHECK(fails(o::make_ring_prism(r, kXY, 20.0, kTol), E::bad_ring));
  }
  {
    g::Ring r = ring;
    r.edges[1].radius = 0.0;
    CAD_CHECK(fails(o::make_ring_prism(r, kXY, 20.0, kTol), E::bad_ring));
  }
  {
    g::Ring r = ring;
    r.edges[3].center.x = inf;
    CAD_CHECK(fails(o::make_ring_prism(r, kXY, 20.0, kTol), E::bad_ring));
  }
  {
    g::Ring r = ring;
    r.edges[1].t1 = r.edges[1].t0;   // an arc that sweeps nothing
    CAD_CHECK(fails(o::make_ring_prism(r, kXY, 20.0, kTol), E::bad_ring));
  }
  {  // a line's radius and angles are not read
    g::Ring r = ring;
    r.edges[0].radius = nan;
    r.edges[0].t1 = -1.0;
    CAD_CHECK(o::make_ring_prism(r, kXY, 20.0, kTol).error == E::none);
  }
  // The first rule that applies is the one reported.
  CAD_CHECK(fails(o::make_ring_prism(g::Ring{}, kXY, 0.0, 0.0), E::bad_tolerance));
  CAD_CHECK(fails(o::make_ring_prism(g::Ring{}, kXY, 0.0, kTol), E::bad_height));
}
