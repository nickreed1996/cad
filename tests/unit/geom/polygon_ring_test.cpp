// polygon_ring_test.cpp — acceptance tests for T-217: polygon_ring in cad/geom/polygon_ring.hpp, the
// ring of the inline profile `polygon` (SPEC §4.2.4): straight edges through the given points.
//
// - an anticlockwise polygon keeps its points in order; a clockwise one keeps its first point and
//   reverses the rest, so the ring is anticlockwise either way; area and box;
// - concave polygons are taken;
// - errors, in order: too_few, bad_point, degenerate (a repeated point, a straight corner, a fold
//   back, an overflow), crossing (edges that cross, a corner on another edge, two corners at one
//   point); a failed ring has no edges;
// - the ring is one the recess code takes: cut into a block from +Z and from -Z (the face frame is
//   mirrored there) the body is valid and the removed volume is the polygon's area times the depth.
#include "cad/geom/polygon_ring.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <vector>

#include "cad/geom/plane.hpp"
#include "cad/geom/ring2.hpp"
#include "cad/math/point2.hpp"
#include "cad/math/point3.hpp"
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
using Pts = std::vector<Point2>;

namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kNan = std::numeric_limits<double>::quiet_NaN();

bool same(double a, double b) { return !(a < b) && !(b < a); }

g::RingResult ring_of(const Pts& p) { return g::polygon_ring(std::span<const Point2>(p.data(), p.size())); }

// The ring's edges are lines starting at exactly `want`, in order, with the arc fields at their defaults.
bool is(const g::RingResult& r, const Pts& want) {
  if (r.error != g::RingError::none || r.ring.edges.size() != want.size()) return false;
  for (std::size_t i = 0; i < want.size(); ++i) {
    const g::RingEdge& e = r.ring.edges[i];
    if (e.arc || !same(e.start.x, want[i].x) || !same(e.start.y, want[i].y)) return false;
    if (!same(e.radius, 0.0) || !same(e.t0, 0.0) || !same(e.t1, 0.0) || !same(e.center.x, 0.0) || !same(e.center.y, 0.0))
      return false;
  }
  return true;
}

bool fails(const Pts& p, g::RingError e) {
  const g::RingResult r = ring_of(p);
  return r.error == e && r.ring.edges.empty();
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

CAD_TEST(order) {
  // Anticlockwise: as given.
  const Pts tri = {{-10.0, -5.0}, {12.0, -3.0}, {1.0, 9.0}};
  const g::RingResult a = ring_of(tri);
  CAD_CHECK(is(a, tri));
  CAD_CHECK(same(g::ring_area(a.ring), 143.0));
  const g::Box2 box = g::ring_box(a.ring);
  CAD_CHECK(same(box.lo.x, -10.0) && same(box.lo.y, -5.0) && same(box.hi.x, 12.0) && same(box.hi.y, 9.0));
  // Clockwise: the first point stays first, the others are reversed.
  CAD_CHECK(is(ring_of({{-10.0, -5.0}, {1.0, 9.0}, {12.0, -3.0}}), tri));
  // Starting elsewhere on the same triangle gives the same ring starting there.
  CAD_CHECK(is(ring_of({{12.0, -3.0}, {1.0, 9.0}, {-10.0, -5.0}}), {{12.0, -3.0}, {1.0, 9.0}, {-10.0, -5.0}}));
  CAD_CHECK(is(ring_of({{12.0, -3.0}, {-10.0, -5.0}, {1.0, 9.0}}), {{12.0, -3.0}, {1.0, 9.0}, {-10.0, -5.0}}));
  // Five points, clockwise.
  const Pts five = {{0.0, 0.0}, {0.0, 4.0}, {2.0, 6.0}, {4.0, 4.0}, {4.0, 0.0}};
  const g::RingResult f = ring_of(five);
  CAD_CHECK(is(f, {{0.0, 0.0}, {4.0, 0.0}, {4.0, 4.0}, {2.0, 6.0}, {0.0, 4.0}}));
  CAD_CHECK(same(g::ring_area(f.ring), 20.0));
  // A square given both ways.
  CAD_CHECK(is(ring_of({{1.0, 1.0}, {3.0, 1.0}, {3.0, 3.0}, {1.0, 3.0}}), {{1.0, 1.0}, {3.0, 1.0}, {3.0, 3.0}, {1.0, 3.0}}));
  CAD_CHECK(is(ring_of({{1.0, 1.0}, {1.0, 3.0}, {3.0, 3.0}, {3.0, 1.0}}), {{1.0, 1.0}, {3.0, 1.0}, {3.0, 3.0}, {1.0, 3.0}}));
}

CAD_TEST(concave) {
  // An L, anticlockwise and clockwise.
  const Pts ell = {{-10.0, -10.0}, {10.0, -10.0}, {10.0, 0.0}, {0.0, 0.0}, {0.0, 10.0}, {-10.0, 10.0}};
  CAD_CHECK(is(ring_of(ell), ell));
  CAD_CHECK(same(g::ring_area(ring_of(ell).ring), 300.0));
  CAD_CHECK(is(ring_of({{-10.0, -10.0}, {-10.0, 10.0}, {0.0, 10.0}, {0.0, 0.0}, {10.0, 0.0}, {10.0, -10.0}}), ell));
  // A notch whose first corner is the concave one: the turn at the first point is clockwise but the
  // polygon is anticlockwise.
  const Pts notch = {{2.0, 0.0}, {10.0, 10.0}, {-10.0, 10.0}, {-10.0, -10.0}, {10.0, -10.0}};
  CAD_CHECK(is(ring_of(notch), notch));
  CAD_CHECK(same(g::ring_area(ring_of(notch).ring), 320.0));
  // A thin spiral arm that passes close to itself without touching.
  const Pts arm = {{0.0, 0.0}, {10.0, 0.0}, {10.0, 10.0}, {0.0, 10.0}, {0.0, 2.0}, {8.0, 2.0},
                   {8.0, 3.0}, {1.0, 3.0}, {1.0, 9.0}, {9.0, 9.0}, {9.0, 1.0}, {0.0, 1.0}};
  CAD_CHECK(ring_of(arm).error == g::RingError::none && ring_of(arm).ring.edges.size() == 12u);
  // Far from the origin the direction is still found: the area is taken from the first point.
  const Pts far = {{1e9, 1e9}, {1e9 + 1.0, 1e9}, {1e9 + 1.0, 1e9 + 1.0}, {1e9, 1e9 + 1.0}};
  CAD_CHECK(is(ring_of(far), far));
  CAD_CHECK(is(ring_of({far[0], far[3], far[2], far[1]}), far));
}

CAD_TEST(errors) {
  CAD_CHECK(fails({}, g::RingError::too_few));
  CAD_CHECK(fails({{0.0, 0.0}}, g::RingError::too_few));
  CAD_CHECK(fails({{0.0, 0.0}, {1.0, 1.0}}, g::RingError::too_few));
  // too_few comes before bad_point.
  CAD_CHECK(fails({{kNan, 0.0}, {1.0, 1.0}}, g::RingError::too_few));
  for (const double bad : {kInf, -kInf, kNan}) {
    CAD_CHECK(fails({{bad, 0.0}, {1.0, 0.0}, {0.0, 1.0}}, g::RingError::bad_point));
    CAD_CHECK(fails({{0.0, 0.0}, {1.0, bad}, {0.0, 1.0}}, g::RingError::bad_point));
    CAD_CHECK(fails({{0.0, 0.0}, {1.0, 0.0}, {0.0, 1.0}, {bad, 0.5}}, g::RingError::bad_point));
    CAD_CHECK(fails({{0.0, 0.0}, {1.0, 0.0}, {0.0, bad}}, g::RingError::bad_point));
  }
  // bad_point comes before degenerate: the same point twice, one coordinate not finite later on.
  CAD_CHECK(fails({{0.0, 0.0}, {0.0, 0.0}, {1.0, 1.0}, {kNan, 0.0}}, g::RingError::bad_point));
  // A repeated point: first and second, last and first, in the middle.
  CAD_CHECK(fails({{0.0, 0.0}, {0.0, 0.0}, {4.0, 0.0}, {0.0, 4.0}}, g::RingError::degenerate));
  CAD_CHECK(fails({{0.0, 0.0}, {4.0, 0.0}, {0.0, 4.0}, {0.0, 0.0}}, g::RingError::degenerate));
  CAD_CHECK(fails({{0.0, 0.0}, {4.0, 0.0}, {4.0, 0.0}, {0.0, 4.0}}, g::RingError::degenerate));
  // A straight corner: at the first point, in the middle, at the last point.
  CAD_CHECK(fails({{2.0, 0.0}, {4.0, 0.0}, {4.0, 4.0}, {0.0, 4.0}, {0.0, 0.0}}, g::RingError::degenerate));
  CAD_CHECK(fails({{0.0, 0.0}, {2.0, 0.0}, {4.0, 0.0}, {4.0, 4.0}, {0.0, 4.0}}, g::RingError::degenerate));
  CAD_CHECK(fails({{4.0, 0.0}, {4.0, 4.0}, {0.0, 4.0}, {0.0, 0.0}, {2.0, 0.0}}, g::RingError::degenerate));
  // A fold back, and three points on one line.
  CAD_CHECK(fails({{0.0, 0.0}, {4.0, 0.0}, {2.0, 0.0}, {2.0, 4.0}}, g::RingError::degenerate));
  CAD_CHECK(fails({{0.0, 0.0}, {1.0, 1.0}, {2.0, 2.0}}, g::RingError::degenerate));
  // A corner whose cross product overflows is not a corner that can be used.
  CAD_CHECK(fails({{-1e200, -1e200}, {1e200, -1e200}, {0.0, 1e200}}, g::RingError::degenerate));
  // degenerate comes before crossing: a bow tie with a repeated point.
  CAD_CHECK(fails({{0.0, 0.0}, {0.0, 0.0}, {4.0, 4.0}, {4.0, 0.0}, {0.0, 4.0}}, g::RingError::degenerate));
}

CAD_TEST(crossing) {
  // A bow tie: edges 0 and 2 cross; and the same starting one point later (edges 1 and 3).
  CAD_CHECK(fails({{0.0, 0.0}, {4.0, 4.0}, {4.0, 0.0}, {0.0, 4.0}}, g::RingError::crossing));
  CAD_CHECK(fails({{0.0, 4.0}, {0.0, 0.0}, {4.0, 4.0}, {4.0, 0.0}}, g::RingError::crossing));
  // A corner on another edge (no proper crossing): (2, 0) lies on the edge from (0, 0) to (4, 0).
  CAD_CHECK(fails({{0.0, 0.0}, {4.0, 0.0}, {4.0, 4.0}, {2.0, 0.0}, {0.0, 4.0}}, g::RingError::crossing));
  // The same with the touched edge the closing one (last point to first).
  CAD_CHECK(fails({{4.0, 0.0}, {4.0, 4.0}, {2.0, 0.0}, {0.0, 4.0}, {0.0, 0.0}}, g::RingError::crossing));
  // Two corners at one point: two triangles joined at (2, 2).
  CAD_CHECK(fails({{0.0, 0.0}, {2.0, 2.0}, {4.0, 0.0}, {4.0, 4.0}, {2.0, 2.0}, {0.0, 4.0}}, g::RingError::crossing));
  // Two edges on one line that overlap, the corners between them real ones.
  CAD_CHECK(fails({{0.0, 0.0}, {6.0, 0.0}, {6.0, 2.0}, {4.0, -1.0}, {4.0, 0.0}, {2.0, 0.0}, {2.0, 3.0}, {0.0, 3.0}},
                  g::RingError::crossing));
  // The closing edge (last point to first) crossing the second edge; a later edge crossing the first.
  CAD_CHECK(fails({{0.0, 0.0}, {4.0, 0.0}, {4.0, 4.0}, {6.0, 2.0}}, g::RingError::crossing));
  CAD_CHECK(fails({{0.0, 0.0}, {4.0, 0.0}, {4.0, 4.0}, {0.0, 4.0}, {2.0, -1.0}}, g::RingError::crossing));
  // Edges on one line that do not overlap, and edges whose lines cross outside both, are fine.
  CAD_CHECK(ring_of({{0.0, 0.0}, {2.0, 0.0}, {2.0, 1.0}, {3.0, 1.0}, {3.0, 0.0}, {5.0, 0.0}, {5.0, 4.0}, {0.0, 4.0}}).error ==
            g::RingError::none);
  // Neighbouring edges share a corner and that is not a crossing: every polygon above that passed.
}

CAD_TEST(cuts_as_a_recess) {
  const double tol = 1e-6;
  const std::vector<Pts> polys = {
      {{-10.0, -5.0}, {12.0, -3.0}, {1.0, 9.0}},
      {{-10.0, -10.0}, {-10.0, 10.0}, {0.0, 10.0}, {0.0, 0.0}, {10.0, 0.0}, {10.0, -10.0}},
      {{2.0, 0.0}, {10.0, 10.0}, {-10.0, 10.0}, {-10.0, -10.0}, {10.0, -10.0}},
  };
  const double areas[] = {143.0, 300.0, 320.0};
  for (const double nz : {1.0, -1.0}) {
    for (std::size_t k = 0; k < polys.size(); ++k) {
      cad::topo::Body b = cad::ops::make_stock({100.0, 60.0, 20.0}, tol).body;
      const cad::topo::FaceId f = z_face(b, nz);
      CAD_REQUIRE(f.valid());
      const g::Plane plane = b.planes[b.faces[f.index].surface.index];
      // The points in the face's own frame: under -Z the frame is mirrored, so an anticlockwise
      // polygon arrives clockwise and polygon_ring turns it round.
      Pts in_face;
      for (const Point2 q : polys[k]) {
        const auto c = g::project(plane, cad::math::Point3{50.0 + q.x, 30.0 + q.y, nz > 0.0 ? 20.0 : 0.0});
        in_face.push_back(Point2{c[0], c[1]});
      }
      const g::RingResult r = ring_of(in_face);
      CAD_REQUIRE(r.error == g::RingError::none);
      CAD_CHECK(g::ring_area(r.ring) > 0.0);
      CAD_REQUIRE(cad::ops::check_recess(b, f, r.ring, 5.0, tol).error == cad::ops::PlacementError::none);
      const cad::ops::RecessBuild rb = cad::ops::add_recess(b, f, r.ring, 5.0);
      CAD_REQUIRE(rb.error == cad::ops::RecessError::none);
      CAD_CHECK(cad::topo::check_topology(b).empty());
      CAD_CHECK(cad::topo::check_geometry(b).empty());
      const cad::mesh::CurvedMesh cm = cad::mesh::mesh_body(b, 64);
      CAD_REQUIRE(cm.error == cad::mesh::CurvedMeshError::none);
      CAD_CHECK(std::fabs(cad::mesh::mesh_volume(cm.mesh) - (120000.0 - 5.0 * areas[k])) < 1e-6);
    }
  }
}
