// shaft_solid_test.cpp — acceptance tests for T-281: make_shaft_solid (cad/ops/shaft_solid.hpp), a
// stepped shaft — cylinders of different radii stacked along one axis, with a flat shoulder between
// each two (D-021: the first solid of `op revolve`).
//
// - one step is the plain cylinder; two steps, down and up; a shaft with a groove: entity counts,
//   which face is what, in order (wall 0, start, then shoulder and wall per further step, the end
//   last), nothing reversed, valid topology and geometry, a closed mesh with the exact volume;
// - a shoulder: a plane at its level facing the thinner side, with two loops — the larger circle
//   first — and no seam; each wall's cylinder: its radius, its axis through the center;
// - the circle edges: radius, level and a range of one full turn;
// - a base plane that is not XY, and a center off the origin;
// - errors, in order, with the step they name; the body is empty on failure.
#include "cad/ops/shaft_solid.hpp"
#include "cad_test.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

#include "cad/geom/circle.hpp"
#include "cad/geom/cylinder.hpp"
#include "cad/geom/plane.hpp"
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
using cad::math::Point3;
using cad::math::Vec3;
using Steps = std::vector<o::ShaftStep>;
using E = o::ShaftSolidError;

namespace {

constexpr double kTol = 1e-6;
constexpr double kPi = 3.14159265358979323846;
const g::Plane kXY{};

bool near(double a, double b, double eps = 1e-9) { return std::fabs(a - b) <= eps; }
bool near(Point3 a, Point3 b) { return near(a.x, b.x) && near(a.y, b.y) && near(a.z, b.z); }
bool same(Vec3 a, Vec3 b) { return near(a.x, b.x) && near(a.y, b.y) && near(a.z, b.z); }

double volume(const t::Body& b) {
  const cad::mesh::CurvedMesh cm = cad::mesh::mesh_body(b, 512);
  if (cm.error != cad::mesh::CurvedMeshError::none || !cad::mesh::is_closed_oriented(cm.mesh)) return -1.0;
  return cad::mesh::mesh_volume(cm.mesh);
}

double exact_volume(const Steps& s) {
  double v = 0.0;
  for (const o::ShaftStep& x : s) v += kPi * x.radius * x.radius * x.length;
  return v;
}

std::size_t live_edges(const t::Body& b) {
  std::size_t n = 0;
  for (const t::Edge& e : b.edges) n += e.alive ? 1u : 0u;
  return n;
}

std::size_t loops_of(const t::Body& b, std::size_t f) {
  std::size_t n = 0;
  for (t::LoopId l = b.faces[f].first_loop; l.valid(); l = t::at(b, l).next) ++n;
  return n;
}

// The radius of the circle the single coedge of loop l runs on; -1 when the loop is not one closed
// circle coedge.
double loop_radius(const t::Body& b, t::LoopId l) {
  const t::CoedgeId c = t::at(b, l).first;
  if (!c.valid() || !(t::at(b, c).next == c)) return -1.0;
  const t::Edge& e = t::at(b, t::at(b, c).edge);
  if (e.curve.kind != t::CurveKind::circle || !(e.v0 == e.v1)) return -1.0;
  return b.circles[e.curve.index].radius;
}

// Everything that holds for every shaft: counts, the face order, validity, the volume.
bool sound(const o::ShaftSolidBuild& s, const Steps& steps) {
  if (s.error != E::none || s.step != 0u) return false;
  const t::Body& b = s.body;
  const std::size_t n = steps.size();
  // n walls, n - 1 shoulders, 2 ends. Live edges: per step a seam and a top circle, plus the first
  // circle and one circle per shoulder. Vertices: the two ends of every seam.
  if (b.faces.size() != 2 * n + 1 || live_edges(b) != 3 * n || b.vertices.size() != 2 * n) return false;
  if (b.cylinders.size() != n || b.planes.size() != n + 1) return false;
  for (const t::Face& f : b.faces)
    if (f.reversed || !f.alive) return false;
  if (std::fabs(b.tol - kTol) > 0.0) return false;
  if (!t::check_topology(b).empty() || !t::check_geometry(b).empty()) return false;
  // Face 0 the first wall, face 1 the start, then shoulder and wall per further step, the end last.
  if (b.faces[0].surface.kind != t::SurfaceKind::cylinder || b.faces[1].surface.kind != t::SurfaceKind::plane) return false;
  for (std::size_t i = 1; i < n; ++i) {
    if (b.faces[2 * i].surface.kind != t::SurfaceKind::plane || b.faces[2 * i + 1].surface.kind != t::SurfaceKind::cylinder)
      return false;
  }
  if (b.faces[2 * n].surface.kind != t::SurfaceKind::plane) return false;
  const double exact = exact_volume(steps);
  const double v = volume(b);
  return v > 0.0 && std::fabs(v - exact) < 1e-4 * exact;
}

std::size_t wall_face(std::size_t i) { return i == 0 ? 0u : 2 * i + 1; }

}  // namespace

CAD_TEST(one_step_is_a_cylinder) {
  const Steps s = {{5, 20}};
  const o::ShaftSolidBuild r = o::make_shaft_solid(kXY, 50, 30, s, kTol);
  CAD_REQUIRE(sound(r, s));
  const t::Body& b = r.body;
  CAD_CHECK(b.faces.size() == 3u && b.edges.size() == 3u && b.vertices.size() == 2u);
  const g::Cylinder& c = b.cylinders[b.faces[0].surface.index];
  CAD_CHECK(near(c.radius, 5.0) && near(c.frame.origin, Point3{50, 30, 0}) && same(c.frame.normal, Vec3{0, 0, 1}));
  const g::Plane& start = b.planes[b.faces[1].surface.index];
  const g::Plane& end = b.planes[b.faces[2].surface.index];
  CAD_CHECK(same(start.normal, Vec3{0, 0, -1}) && near(start.origin.z, 0.0));
  CAD_CHECK(same(end.normal, Vec3{0, 0, 1}) && near(end.origin.z, 20.0));
}

CAD_TEST(a_step_down_and_a_step_up) {
  {  // radius 10 for 20, then radius 6 for 30: the shoulder at z = 20 faces up
    const Steps s = {{10, 20}, {6, 30}};
    const o::ShaftSolidBuild r = o::make_shaft_solid(kXY, 0, 0, s, kTol);
    CAD_REQUIRE(sound(r, s));
    const t::Body& b = r.body;
    const g::Plane& sh = b.planes[b.faces[2].surface.index];
    CAD_CHECK(same(sh.normal, Vec3{0, 0, 1}) && near(sh.origin.z, 20.0));
    // Two loops and no seam: the larger circle first.
    CAD_REQUIRE(loops_of(b, 2) == 2u);
    const t::LoopId outer = b.faces[2].first_loop;
    CAD_CHECK(near(loop_radius(b, outer), 10.0) && near(loop_radius(b, t::at(b, outer).next), 6.0));
    // The walls: radius and where their axis frame sits.
    const g::Cylinder& w0 = b.cylinders[b.faces[0].surface.index];
    const g::Cylinder& w1 = b.cylinders[b.faces[3].surface.index];
    CAD_CHECK(near(w0.radius, 10.0) && near(w1.radius, 6.0) && near(w1.frame.origin, Point3{0, 0, 20}));
    const g::Plane& end = b.planes[b.faces[4].surface.index];
    CAD_CHECK(same(end.normal, Vec3{0, 0, 1}) && near(end.origin.z, 50.0));
    // One edge was used to draw the shoulder and removed again: it stays as a dead record.
    CAD_CHECK(b.edges.size() == 7u && live_edges(b) == 6u);
  }
  {  // radius 6, then radius 10: the shoulder faces down, and its larger circle is the NEW one
    const Steps s = {{6, 20}, {10, 30}};
    const o::ShaftSolidBuild r = o::make_shaft_solid(kXY, 0, 0, s, kTol);
    CAD_REQUIRE(sound(r, s));
    const t::Body& b = r.body;
    const g::Plane& sh = b.planes[b.faces[2].surface.index];
    CAD_CHECK(same(sh.normal, Vec3{0, 0, -1}) && near(sh.origin.z, 20.0));
    CAD_REQUIRE(loops_of(b, 2) == 2u);
    const t::LoopId outer = b.faces[2].first_loop;
    CAD_CHECK(near(loop_radius(b, outer), 10.0) && near(loop_radius(b, t::at(b, outer).next), 6.0));
    CAD_CHECK(near(b.cylinders[b.faces[3].surface.index].radius, 10.0));
  }
}

CAD_TEST(a_shaft_with_a_groove) {
  const Steps s = {{10, 20}, {6, 5}, {12, 8}, {4, 30}};
  const o::ShaftSolidBuild r = o::make_shaft_solid(kXY, 5, 7, s, kTol);
  CAD_REQUIRE(sound(r, s));
  const t::Body& b = r.body;
  CAD_CHECK(b.faces.size() == 9u);
  // Shoulders at z = 20 (up), 25 (down), 33 (up).
  const double level[3] = {20, 25, 33};
  const double nz[3] = {1, -1, 1};
  for (std::size_t i = 1; i < 4; ++i) {
    const g::Plane& sh = b.planes[b.faces[2 * i].surface.index];
    CAD_CHECK(near(sh.origin.z, level[i - 1]) && same(sh.normal, Vec3{0, 0, nz[i - 1]}) && loops_of(b, 2 * i) == 2u);
    const g::Cylinder& w = b.cylinders[b.faces[wall_face(i)].surface.index];
    CAD_CHECK(near(w.radius, s[i].radius) && near(w.frame.origin.x, 5.0) && near(w.frame.origin.y, 7.0) &&
              near(w.frame.origin.z, level[i - 1]));
    // A wall has one loop: circle, seam, circle, seam.
    CAD_CHECK(loops_of(b, wall_face(i)) == 1u);
  }
  // Every live circle edge is one full turn about the axis, at a shoulder or end level.
  std::size_t circles = 0;
  for (const t::Edge& e : b.edges) {
    if (!e.alive || e.curve.kind != t::CurveKind::circle) continue;
    ++circles;
    const g::Circle& c = b.circles[e.curve.index];
    CAD_CHECK(near(e.t0, 0.0) && near(e.t1, 2.0 * kPi) && e.v0 == e.v1);
    CAD_CHECK(near(c.frame.origin.x, 5.0) && near(c.frame.origin.y, 7.0));
    const double z = c.frame.origin.z;
    CAD_CHECK(near(z, 0.0) || near(z, 20.0) || near(z, 25.0) || near(z, 33.0) || near(z, 63.0));
    // The vertex sits at the circle's angle 0, on the base's x ray.
    CAD_CHECK(near(t::at(b, e.v0).point, Point3{5.0 + c.radius, 7.0, z}));
  }
  CAD_CHECK(circles == 8u);   // the first, one per step's top, one per shoulder
  CAD_CHECK(live_edges(b) == 12u && b.edges.size() == 15u);
}

CAD_TEST(another_plane) {
  // The YZ plane at x = 7: the axis runs along +X through y = 3, z = 4.
  const g::Plane yz{Point3{7, 0, 0}, Vec3{0, 1, 0}, Vec3{0, 0, 1}, Vec3{1, 0, 0}};
  const Steps s = {{8, 10}, {3, 15}};
  const o::ShaftSolidBuild r = o::make_shaft_solid(yz, 3, 4, s, kTol);
  CAD_REQUIRE(sound(r, s));
  const t::Body& b = r.body;
  const g::Cylinder& w1 = b.cylinders[b.faces[3].surface.index];
  CAD_CHECK(near(w1.frame.origin, Point3{17, 3, 4}) && same(w1.frame.normal, Vec3{1, 0, 0}));
  const g::Plane& end = b.planes[b.faces[4].surface.index];
  CAD_CHECK(same(end.normal, Vec3{1, 0, 0}) && near(end.origin.x, 32.0));
  double lo = 1e300, hi = -1e300;
  for (const t::Vertex& v : b.vertices) {
    lo = std::min(lo, v.point.x);
    hi = std::max(hi, v.point.x);
  }
  CAD_CHECK(near(lo, 7.0) && near(hi, 32.0));
}

CAD_TEST(errors) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  const Steps ok = {{10, 20}, {6, 30}};
  const auto fails = [](const o::ShaftSolidBuild& r, E e, std::uint32_t step) {
    return r.error == e && r.step == step && r.body.faces.empty() && r.body.vertices.empty();
  };
  for (const double tol : {0.0, -1.0, nan, inf}) CAD_CHECK(fails(o::make_shaft_solid(kXY, 0, 0, ok, tol), E::bad_tolerance, 0));
  CAD_CHECK(fails(o::make_shaft_solid(kXY, nan, 0, ok, kTol), E::bad_center, 0));
  CAD_CHECK(fails(o::make_shaft_solid(kXY, 0, inf, ok, kTol), E::bad_center, 0));
  CAD_CHECK(fails(o::make_shaft_solid(kXY, 0, 0, Steps{}, kTol), E::no_steps, 0));
  // Each step: its radius, then its length, then its radius against the step before — the first
  // step that breaks a rule is the one named.
  CAD_CHECK(fails(o::make_shaft_solid(kXY, 0, 0, Steps{{0, 20}}, kTol), E::bad_radius, 0));
  CAD_CHECK(fails(o::make_shaft_solid(kXY, 0, 0, Steps{{10, 20}, {-6, 30}}, kTol), E::bad_radius, 1));
  CAD_CHECK(fails(o::make_shaft_solid(kXY, 0, 0, Steps{{10, 20}, {nan, 30}}, kTol), E::bad_radius, 1));
  CAD_CHECK(fails(o::make_shaft_solid(kXY, 0, 0, Steps{{kTol, 20}}, kTol), E::bad_radius, 0));
  CAD_CHECK(fails(o::make_shaft_solid(kXY, 0, 0, Steps{{10, 0}}, kTol), E::bad_length, 0));
  CAD_CHECK(fails(o::make_shaft_solid(kXY, 0, 0, Steps{{10, 20}, {6, inf}}, kTol), E::bad_length, 1));
  CAD_CHECK(fails(o::make_shaft_solid(kXY, 0, 0, Steps{{10, 20}, {6, kTol}}, kTol), E::bad_length, 1));
  CAD_CHECK(fails(o::make_shaft_solid(kXY, 0, 0, Steps{{10, 20}, {10, 30}}, kTol), E::same_radius, 1));
  CAD_CHECK(fails(o::make_shaft_solid(kXY, 0, 0, Steps{{10, 20}, {6, 30}, {6.0000005, 5}}, kTol), E::same_radius, 2));
  CAD_CHECK(o::make_shaft_solid(kXY, 0, 0, Steps{{10, 20}, {6, 30}, {6.00001, 5}}, kTol).error == E::none);
  // Order within a step and across steps.
  CAD_CHECK(fails(o::make_shaft_solid(kXY, 0, 0, Steps{{0, 0}}, kTol), E::bad_radius, 0));
  CAD_CHECK(fails(o::make_shaft_solid(kXY, 0, 0, Steps{{10, 0}, {0, 5}}, kTol), E::bad_length, 0));
  CAD_CHECK(fails(o::make_shaft_solid(kXY, 0, 0, Steps{{10, 20}, {10, 0}}, kTol), E::bad_length, 1));
  CAD_CHECK(fails(o::make_shaft_solid(kXY, nan, 0, Steps{}, kTol), E::bad_center, 0));
  CAD_CHECK(fails(o::make_shaft_solid(kXY, nan, 0, ok, 0.0), E::bad_tolerance, 0));
}
