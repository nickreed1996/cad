// ring_prism_two_test.cpp — acceptance tests for T-397: make_ring_prism (cad/ops/ring_prism.hpp) and
// prism_topology (cad/ops/prism.hpp) take a ring of TWO edges when one of them is an arc (D-056: a D
// shape, a lens, a crescent).
//
// - prism_topology over two points: V = 4, E = 6, F = 4, L = 4, valid topology, the documented
//   vertex positions; make_prism still refuses two points (too_few_points);
// - a D (a line and a half circle), a lens (two arcs) and a crescent (an anticlockwise arc and a
//   clockwise one) on XY and on a moved YZ plane: counts, vertex positions, which side is a plane or
//   a cylinder, only the clockwise arc's face reversed, valid topology and geometry, a closed mesh
//   whose volume is the exact area times the height;
// - still refused as bad_ring: no edge, one edge, two lines.
#include "cad/ops/ring_prism.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "cad/geom/plane.hpp"
#include "cad/geom/ring2.hpp"
#include "cad/math/point2.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/mesh/curved_mesh.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/ops/prism.hpp"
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
constexpr double kPi = 3.14159265358979323846;

const g::Plane kXY{{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};
const g::Plane kYZ{{-4.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}, {1.0, 0.0, 0.0}};

bool near(Point3 a, Point3 b, double eps = 1e-12) {
  return std::fabs(a.x - b.x) <= eps && std::fabs(a.y - b.y) <= eps && std::fabs(a.z - b.z) <= eps;
}

g::RingEdge line(double x, double y) { return g::RingEdge{false, Point2{x, y}, Point2{}, 0.0, 0.0, 0.0}; }
g::RingEdge arc(double x, double y, double cx, double cy, double t0, double t1) {
  return g::RingEdge{true, Point2{x, y}, Point2{cx, cy}, std::hypot(x - cx, y - cy), t0, t1};
}

// A D: the line from (-10, 0) to (10, 0), then the upper half circle of radius 10 back to (-10, 0).
const g::Ring kD{{line(-10.0, 0.0), arc(10.0, 0.0, 0.0, 0.0, 0.0, kPi)}};
const double kDArea = 50.0 * kPi;
// A lens: two arcs of radius 10 whose centers are 12 apart, meeting at (0, -8) and (0, 8).
// The right edge belongs to the circle about (-6, 0), the left one to the circle about (6, 0).
const double kLensHalf = std::atan2(8.0, 6.0);  // the half angle each arc subtends
const g::Ring kLens{{arc(0.0, -8.0, -6.0, 0.0, -kLensHalf, kLensHalf),
                     arc(0.0, 8.0, 6.0, 0.0, kPi - kLensHalf, kPi + kLensHalf)}};
const double kLensArea = 2.0 * (100.0 * kLensHalf - 6.0 * 8.0);
// A crescent: the lower half circle of radius 10 about the origin, anticlockwise from (-10, 0) to
// (10, 0), then back along a clockwise arc about (0, 5) of radius sqrt(125) that dips to y = 5 -
// sqrt(125). The material between them; the clockwise arc's face is the reversed one.
const double kR = std::sqrt(125.0);
const double kCa = std::atan2(-5.0, 10.0);         // (10, 0) about (0, 5), in (-pi/2, 0)
const double kCb = std::atan2(-5.0, -10.0);        // (-10, 0) about (0, 5), in (-pi, -pi/2)
const g::Ring kCrescent{{arc(-10.0, 0.0, 0.0, 0.0, kPi, 2.0 * kPi), arc(10.0, 0.0, 0.0, 5.0, kCa, kCb)}};
const double kCrescentArea = 50.0 * kPi - 0.5 * kR * kR * ((kCa - kCb) - std::sin(kCa - kCb));

double volume(const t::Body& b) {
  const cad::mesh::CurvedMesh cm = cad::mesh::mesh_body(b, 1024);
  if (cm.error != cad::mesh::CurvedMeshError::none || !cad::mesh::is_closed_oriented(cm.mesh)) return -1.0;
  return cad::mesh::mesh_volume(cm.mesh);
}

// Everything that must hold for the prism over a two-edge ring.
bool sound(const o::RingPrismBuild& p, const g::Ring& ring, const g::Plane& base, double height, double area) {
  if (p.error != o::RingPrismError::none) return false;
  const t::Body& b = p.body;
  if (b.vertices.size() != 4u || b.edges.size() != 6u || b.faces.size() != 4u || b.loops.size() != 4u) return false;
  if (!t::check_topology(b).empty() || !t::check_geometry(b).empty()) return false;
  const Vec3 up = base.normal * height;
  std::size_t cylinders = 0;
  for (std::size_t k = 0; k < 2; ++k) {
    const g::RingEdge& re = ring.edges[k];
    const Point3 q = g::point_at(base, re.start.x, re.start.y);
    if (!near(b.vertices[k].point, q) || !near(b.vertices[2 + k].point, q + up)) return false;
    const t::Face& side = b.faces[2 + k];
    if (side.surface.kind != (re.arc ? t::SurfaceKind::cylinder : t::SurfaceKind::plane)) return false;
    // Only a clockwise arc (t1 < t0) is a reversed face.
    if (side.reversed != (re.arc && re.t1 < re.t0)) return false;
    cylinders += re.arc ? 1u : 0u;
  }
  if (b.cylinders.size() != cylinders || b.faces[0].reversed || b.faces[1].reversed) return false;
  const double v = volume(b);
  const double exact = area * height;
  return v > 0.0 && std::fabs(v - exact) <= 1e-4 * exact;
}

bool fails(const o::RingPrismBuild& p) {
  return p.error == o::RingPrismError::bad_ring && p.body.faces.empty() && p.body.vertices.empty();
}

}  // namespace

CAD_TEST(prism_topology_over_two_points) {
  const std::vector<Point3> base = {{0.0, 0.0, 0.0}, {4.0, 1.0, 0.0}};
  const std::optional<t::Body> ob = o::prism_topology(base, Vec3{0.0, 0.0, 3.0}, kTol);
  CAD_REQUIRE(ob.has_value());
  const t::Body& b = *ob;
  CAD_CHECK(b.vertices.size() == 4u && b.edges.size() == 6u && b.faces.size() == 4u && b.loops.size() == 4u);
  CAD_CHECK(t::check_topology(b).empty());
  CAD_CHECK(near(b.vertices[0].point, base[0]) && near(b.vertices[1].point, base[1]));
  CAD_CHECK(near(b.vertices[2].point, Point3{0.0, 0.0, 3.0}) && near(b.vertices[3].point, Point3{4.0, 1.0, 3.0}));
  CAD_CHECK(std::fabs(b.tol - kTol) <= 0.0);
  // Fewer still is no prism; and make_prism, which needs a polygon, keeps refusing two points.
  CAD_CHECK(!o::prism_topology({{0.0, 0.0, 0.0}}, Vec3{0.0, 0.0, 1.0}, kTol).has_value());
  CAD_CHECK(!o::prism_topology({}, Vec3{0.0, 0.0, 1.0}, kTol).has_value());
  CAD_CHECK(o::make_prism(base, Vec3{0.0, 0.0, 3.0}, kTol).error == o::PrismError::too_few_points);
}

CAD_TEST(a_d_shape) {
  CAD_CHECK(sound(o::make_ring_prism(kD, kXY, 20.0, kTol), kD, kXY, 20.0, kDArea));
  CAD_CHECK(sound(o::make_ring_prism(kD, kYZ, 7.5, kTol), kD, kYZ, 7.5, kDArea));
  // The arc first: the same D with its edges in the other order round the ring.
  const g::Ring arc_first{{arc(10.0, 0.0, 0.0, 0.0, 0.0, kPi), line(-10.0, 0.0)}};
  CAD_CHECK(sound(o::make_ring_prism(arc_first, kXY, 20.0, kTol), arc_first, kXY, 20.0, kDArea));
}

CAD_TEST(a_lens) {
  CAD_CHECK(sound(o::make_ring_prism(kLens, kXY, 10.0, kTol), kLens, kXY, 10.0, kLensArea));
  CAD_CHECK(sound(o::make_ring_prism(kLens, kYZ, 3.0, kTol), kLens, kYZ, 3.0, kLensArea));
}

CAD_TEST(a_crescent) {
  CAD_REQUIRE(kCb < kCa);  // the second arc runs clockwise
  const o::RingPrismBuild p = o::make_ring_prism(kCrescent, kXY, 6.0, kTol);
  CAD_CHECK(sound(p, kCrescent, kXY, 6.0, kCrescentArea));
  CAD_CHECK(p.body.faces.size() == 4u && p.body.faces[3].reversed && !p.body.faces[2].reversed);
}

CAD_TEST(still_refused) {
  CAD_CHECK(fails(o::make_ring_prism(g::Ring{}, kXY, 20.0, kTol)));
  CAD_CHECK(fails(o::make_ring_prism(g::Ring{{arc(10.0, 0.0, 0.0, 0.0, 0.0, 2.0 * kPi)}}, kXY, 20.0, kTol)));
  CAD_CHECK(fails(o::make_ring_prism(g::Ring{{line(0.0, 0.0), line(10.0, 0.0)}}, kXY, 20.0, kTol)));
  // The ring is checked after the tolerance and the height, as before.
  CAD_CHECK(o::make_ring_prism(g::Ring{{line(0.0, 0.0), line(10.0, 0.0)}}, kXY, 0.0, kTol).error ==
            o::RingPrismError::bad_height);
  // The edge checks still apply to a two-edge ring: an arc that sweeps nothing.
  const g::Ring flat{{line(-10.0, 0.0), arc(10.0, 0.0, 0.0, 0.0, 0.0, 0.0)}};
  CAD_CHECK(fails(o::make_ring_prism(flat, kXY, 20.0, kTol)));
}
