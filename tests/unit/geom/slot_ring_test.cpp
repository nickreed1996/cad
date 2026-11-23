// slot_ring_test.cpp — acceptance tests for T-210: slot_ring in cad/geom/slot_ring.hpp, the ring of
// the inline profile `slot` (SPEC §4.2.4): a rectangle whose two short sides are half circles.
//
// - a slot long in x (40 x 12 at (50, 30)): the four edges exactly, area, box;
// - a slot long in y (12 x 40): the four edges exactly;
// - every edge ends where the next starts, and each arc starts at its t0 and ends at its t1;
// - errors in order; a square is too_round; overflow;
// - the ring is one the recess code takes: cut into a block from +Z and from -Z (the face frame is
//   mirrored there) the body is valid and the removed volume is the ring's area times the depth.
#include "cad/geom/slot_ring.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>

#include "cad/geom/plane.hpp"
#include "cad/geom/ring2.hpp"
#include "cad/math/vec3.hpp"
#include "cad/mesh/curved_mesh.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/ops/recess.hpp"
#include "cad/ops/recess_check.hpp"
#include "cad/ops/stock.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"

namespace g = cad::geom;
using cad::math::Point2;
using cad::math::Vec2;

namespace {

constexpr double kPi = std::numbers::pi;
constexpr double kQ = kPi / 2.0;
constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kNan = std::numeric_limits<double>::quiet_NaN();

bool near(double a, double b, double tol = 1e-12) { return std::fabs(a - b) <= tol; }
// Exact comparison without -Wfloat-equal: neither is less than the other.
bool same(double a, double b) { return !(a < b) && !(b < a); }
bool at(Point2 p, double x, double y) { return same(p.x, x) && same(p.y, y); }

bool line_is(const g::RingEdge& e, double x, double y) { return !e.arc && at(e.start, x, y); }
bool arc_is(const g::RingEdge& e, double x, double y, double cx, double cy, double r, double t0, double t1) {
  return e.arc && at(e.start, x, y) && at(e.center, cx, cy) && same(e.radius, r) && same(e.t0, t0) &&
         same(e.t1, t1);
}

// Every arc starts at its t0 and ends, at its t1, where the next edge starts (within 1e-9).
bool closes(const g::Ring& ring) {
  const std::size_t n = ring.edges.size();
  for (std::size_t k = 0; k < n; ++k) {
    const g::RingEdge& e = ring.edges[k];
    if (!e.arc) continue;
    const Point2 next = ring.edges[(k + 1) % n].start;
    if (!near(e.center.x + e.radius * std::cos(e.t0), e.start.x, 1e-9)) return false;
    if (!near(e.center.y + e.radius * std::sin(e.t0), e.start.y, 1e-9)) return false;
    if (!near(e.center.x + e.radius * std::cos(e.t1), next.x, 1e-9)) return false;
    if (!near(e.center.y + e.radius * std::sin(e.t1), next.y, 1e-9)) return false;
    if (!(0.0 <= e.t0 && e.t0 < 4.0 * kQ && e.t0 < e.t1 && e.t1 <= e.t0 + 4.0 * kQ)) return false;
  }
  return true;
}

// The first live, unreversed planar face of b whose normal is exactly (0, 0, nz).
cad::topo::FaceId z_face(const cad::topo::Body& b, double nz) {
  for (std::uint32_t f = 0; f < b.faces.size(); ++f) {
    const cad::topo::Face& face = b.faces[f];
    if (!face.alive || face.reversed || face.surface.kind != cad::topo::SurfaceKind::plane) continue;
    const cad::math::Vec3 n = b.planes[face.surface.index].normal;
    if (same(n.x, 0.0) && same(n.y, 0.0) && same(n.z, nz)) return cad::topo::make_handle<cad::topo::FaceTag>(f);
  }
  return cad::topo::FaceId{};
}

}  // namespace

CAD_TEST(long_in_x) {
  const g::RingResult r = g::slot_ring(Point2{50.0, 30.0}, Vec2{40.0, 12.0});
  CAD_REQUIRE(r.error == g::RingError::none && r.ring.edges.size() == 4u);
  const auto& e = r.ring.edges;
  CAD_CHECK(line_is(e[0], 36.0, 24.0));                                   // side -Y
  CAD_CHECK(arc_is(e[1], 64.0, 24.0, 64.0, 30.0, 6.0, 3.0 * kQ, 5.0 * kQ));  // end +X
  CAD_CHECK(line_is(e[2], 64.0, 36.0));                                   // side +Y
  CAD_CHECK(arc_is(e[3], 36.0, 36.0, 36.0, 30.0, 6.0, 1.0 * kQ, 3.0 * kQ));  // end -X
  CAD_CHECK(closes(r.ring));
  CAD_CHECK(near(g::ring_area(r.ring), 28.0 * 12.0 + kPi * 36.0, 1e-9));
  const g::Box2 box = g::ring_box(r.ring);
  CAD_CHECK(at(box.lo, 30.0, 24.0) && at(box.hi, 70.0, 36.0));
}

CAD_TEST(long_in_y) {
  const g::RingResult r = g::slot_ring(Point2{-5.0, 100.0}, Vec2{12.0, 40.0});
  CAD_REQUIRE(r.error == g::RingError::none && r.ring.edges.size() == 4u);
  const auto& e = r.ring.edges;
  CAD_CHECK(line_is(e[0], 1.0, 86.0));                                      // side +X
  CAD_CHECK(arc_is(e[1], 1.0, 114.0, -5.0, 114.0, 6.0, 0.0, 2.0 * kQ));        // end +Y
  CAD_CHECK(line_is(e[2], -11.0, 114.0));                                   // side -X
  CAD_CHECK(arc_is(e[3], -11.0, 86.0, -5.0, 86.0, 6.0, 2.0 * kQ, 4.0 * kQ));   // end -Y
  CAD_CHECK(closes(r.ring));
  CAD_CHECK(near(g::ring_area(r.ring), 28.0 * 12.0 + kPi * 36.0, 1e-9));
  const g::Box2 box = g::ring_box(r.ring);
  CAD_CHECK(at(box.lo, -11.0, 80.0) && at(box.hi, 1.0, 120.0));
}

CAD_TEST(other_sizes) {
  // Barely longer than wide: still a slot, with straight parts of 0.5.
  const g::RingResult a = g::slot_ring(Point2{0.0, 0.0}, Vec2{4.5, 4.0});
  CAD_REQUIRE(a.error == g::RingError::none && a.ring.edges.size() == 4u);
  CAD_CHECK(line_is(a.ring.edges[0], -0.25, -2.0) && line_is(a.ring.edges[2], 0.25, 2.0));
  CAD_CHECK(same(a.ring.edges[1].radius, 2.0) && closes(a.ring));
  const g::RingResult b = g::slot_ring(Point2{0.0, 0.0}, Vec2{4.0, 4.5});
  CAD_REQUIRE(b.error == g::RingError::none && b.ring.edges.size() == 4u);
  CAD_CHECK(line_is(b.ring.edges[0], 2.0, -0.25) && line_is(b.ring.edges[2], -2.0, 0.25));
  CAD_CHECK(same(b.ring.edges[3].radius, 2.0) && at(b.ring.edges[3].center, 0.0, -0.25) && closes(b.ring));
}

CAD_TEST(errors) {
  using E = g::RingError;
  const Vec2 ok{40.0, 12.0};
  // bad_center before anything else.
  CAD_CHECK(g::slot_ring(Point2{kNan, 0.0}, Vec2{0.0, 0.0}).error == E::bad_center);
  CAD_CHECK(g::slot_ring(Point2{0.0, kInf}, ok).error == E::bad_center);
  CAD_CHECK(g::slot_ring(Point2{-kInf, 0.0}, Vec2{5.0, 5.0}).error == E::bad_center);
  // bad_size: a component not finite and > 0, before too_round.
  CAD_CHECK(g::slot_ring(Point2{0.0, 0.0}, Vec2{0.0, 12.0}).error == E::bad_size);
  CAD_CHECK(g::slot_ring(Point2{0.0, 0.0}, Vec2{40.0, 0.0}).error == E::bad_size);
  CAD_CHECK(g::slot_ring(Point2{0.0, 0.0}, Vec2{-40.0, 12.0}).error == E::bad_size);
  CAD_CHECK(g::slot_ring(Point2{0.0, 0.0}, Vec2{40.0, -12.0}).error == E::bad_size);
  CAD_CHECK(g::slot_ring(Point2{0.0, 0.0}, Vec2{kNan, 12.0}).error == E::bad_size);
  CAD_CHECK(g::slot_ring(Point2{0.0, 0.0}, Vec2{40.0, kInf}).error == E::bad_size);
  CAD_CHECK(g::slot_ring(Point2{0.0, 0.0}, Vec2{0.0, 0.0}).error == E::bad_size);
  CAD_CHECK(g::slot_ring(Point2{0.0, 0.0}, Vec2{-3.0, -3.0}).error == E::bad_size);
  // An outer coordinate that overflows.
  CAD_CHECK(g::slot_ring(Point2{1.7e308, 0.0}, Vec2{1e308, 1.0}).error == E::bad_size);
  CAD_CHECK(g::slot_ring(Point2{0.0, -1.7e308}, Vec2{1.0, 1e308}).error == E::bad_size);
  // A square has no straight part: it is a circle, not a slot.
  CAD_CHECK(g::slot_ring(Point2{0.0, 0.0}, Vec2{12.0, 12.0}).error == E::too_round);
  // So far from the origin that the straight part rounds away.
  CAD_CHECK(g::slot_ring(Point2{1e17, 0.0}, Vec2{5.0, 4.0}).error == E::too_round);
  CAD_CHECK(g::slot_ring(Point2{0.0, 1e17}, Vec2{4.0, 5.0}).error == E::too_round);
  // A failure leaves no edges.
  CAD_CHECK(g::slot_ring(Point2{0.0, 0.0}, Vec2{12.0, 12.0}).ring.edges.empty());
  CAD_CHECK(g::slot_ring(Point2{kNan, 0.0}, ok).ring.edges.empty());
  CAD_CHECK(g::slot_ring(Point2{1e17, 0.0}, Vec2{5.0, 4.0}).ring.edges.empty());
  CAD_CHECK(g::slot_ring(Point2{0.0, 1e17}, Vec2{4.0, 5.0}).ring.edges.empty());
  CAD_CHECK(g::slot_ring(Point2{1.7e308, 0.0}, Vec2{1e308, 1.0}).ring.edges.empty());
  CAD_CHECK(g::slot_ring(Point2{0.0, 0.0}, Vec2{0.0, 1.0}).ring.edges.empty());
}

CAD_TEST(cuts_as_a_recess) {
  const double tol = 1e-6;
  for (const double nz : {1.0, -1.0}) {
    for (const Vec2 size : {Vec2{40.0, 12.0}, Vec2{12.0, 40.0}}) {
      cad::topo::Body b = cad::ops::make_stock({100.0, 60.0, 20.0}, tol).body;
      const cad::topo::FaceId f = z_face(b, nz);
      CAD_REQUIRE(f.valid());
      const g::Plane plane = b.planes[b.faces[f.index].surface.index];
      const auto c = g::project(plane, cad::math::Point3{50.0, 30.0, nz > 0.0 ? 20.0 : 0.0});
      const g::RingResult r = g::slot_ring(Point2{c[0], c[1]}, size);
      CAD_REQUIRE(r.error == g::RingError::none);
      CAD_REQUIRE(cad::ops::check_recess(b, f, r.ring, 5.0, tol).error == cad::ops::PlacementError::none);
      const cad::ops::RecessBuild rb = cad::ops::add_recess(b, f, r.ring, 5.0);
      CAD_REQUIRE(rb.error == cad::ops::RecessError::none);
      CAD_CHECK(cad::topo::check_topology(b).empty());
      CAD_CHECK(cad::topo::check_geometry(b).empty());
      const cad::mesh::CurvedMesh cm = cad::mesh::mesh_body(b, 256);
      CAD_REQUIRE(cm.error == cad::mesh::CurvedMeshError::none);
      const double exact = 100.0 * 60.0 * 20.0 - 5.0 * (28.0 * 12.0 + kPi * 36.0);
      // 256 chords per turn remove a little less than the arcs do.
      const double v = cad::mesh::mesh_volume(cm.mesh);
      CAD_CHECK(v > exact && v < exact + 0.1);
    }
  }
}
