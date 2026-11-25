// turned_solid_test.cpp — acceptance tests for T-289: make_turned_solid (cad/ops/turned_solid.hpp), a
// solid of revolution whose wall is a chain of cylinders and cones (frustums) along one axis, with a
// flat shoulder wherever two neighbouring sections do not meet at the same radius (D-022, D-023).
//
// - a stair of cylinders is exactly the body make_shaft_solid builds;
// - one cone section, widening and narrowing: the cone's frame at its narrow end, its radius and
//   half angle, the seam's length, valid topology and geometry, a closed mesh with the exact volume;
// - a shaft with a chamfer at each end: no shoulders, walls joined at a shared circle;
// - cylinders, cones and shoulders mixed; which face is what (TurnedSolidBuild::faces);
// - radii within tol of each other count as equal: no sliver shoulder, no sliver cone;
// - a shoulder after a cone is judged from the cone's end radius;
// - a base plane that is not XY, and a center off the origin;
// - errors, in order, with the section they name; the body and faces are empty on failure.
#include "cad/ops/turned_solid.hpp"
#include "cad_test.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

#include "cad/geom/circle.hpp"
#include "cad/geom/cone.hpp"
#include "cad/geom/cylinder.hpp"
#include "cad/geom/plane.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/mesh/curved_mesh.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/ops/shaft_solid.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"

namespace g = cad::geom;
namespace o = cad::ops;
namespace t = cad::topo;
using cad::math::Point3;
using cad::math::Vec3;
using Sections = std::vector<o::TurnSection>;
using E = o::TurnedSolidError;
using K = o::TurnFaceKind;

namespace {

constexpr double kTol = 1e-6;
constexpr double kPi = 3.14159265358979323846;
const g::Plane kXY{};

bool near(double a, double b, double eps = 1e-9) { return std::fabs(a - b) <= eps; }
bool near(Point3 a, Point3 b, double eps = 1e-9) { return near(a.x, b.x, eps) && near(a.y, b.y, eps) && near(a.z, b.z, eps); }
bool same(Vec3 a, Vec3 b) { return near(a.x, b.x) && near(a.y, b.y) && near(a.z, b.z); }

double volume(const t::Body& b) {
  const cad::mesh::CurvedMesh cm = cad::mesh::mesh_body(b, 512);
  if (cm.error != cad::mesh::CurvedMeshError::none || !cad::mesh::is_closed_oriented(cm.mesh)) return -1.0;
  return cad::mesh::mesh_volume(cm.mesh);
}

double exact_volume(const Sections& s) {
  double v = 0.0;
  for (const o::TurnSection& x : s) v += kPi * x.length * (x.r0 * x.r0 + x.r0 * x.r1 + x.r1 * x.r1) / 3.0;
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

double loop_radius(const t::Body& b, t::LoopId l) {
  const t::CoedgeId c = t::at(b, l).first;
  if (!c.valid() || !(t::at(b, c).next == c)) return -1.0;
  const t::Edge& e = t::at(b, t::at(b, c).edge);
  if (e.curve.kind != t::CurveKind::circle || !(e.v0 == e.v1)) return -1.0;
  return b.circles[e.curve.index].radius;
}

struct F {
  K kind;
  std::uint32_t section;
};

// Everything that holds for every turned solid: which face is what, counts, validity, the volume.
bool sound(const o::TurnedSolidBuild& r, const Sections& s, const std::vector<F>& want) {
  if (r.error != E::none || r.section != 0u) return false;
  const t::Body& b = r.body;
  if (r.faces.size() != want.size() || b.faces.size() != want.size()) return false;
  std::size_t shoulders = 0;
  for (std::size_t i = 0; i < want.size(); ++i) {
    if (r.faces[i].kind != want[i].kind || r.faces[i].section != want[i].section) return false;
    const t::SurfaceKind k = b.faces[i].surface.kind;
    if (want[i].kind == K::wall) {
      if (k != t::SurfaceKind::cylinder && k != t::SurfaceKind::cone) return false;
      if (loops_of(b, i) != 1u) return false;
    } else if (k != t::SurfaceKind::plane) {
      return false;
    }
    if (want[i].kind == K::shoulder) {
      ++shoulders;
      if (loops_of(b, i) != 2u) return false;
    }
  }
  const std::size_t n = s.size();
  // n walls, the two ends and the shoulders. Live edges: per section a seam and a top circle, the
  // first circle, and one circle per shoulder; each shoulder also leaves one dead edge.
  if (want.size() != n + 2 + shoulders) return false;
  if (live_edges(b) != 2 * n + 1 + shoulders || b.edges.size() != 2 * n + 1 + 2 * shoulders) return false;
  if (b.vertices.size() != n + 1 + shoulders) return false;
  if (b.cylinders.size() + b.cones.size() != n || b.planes.size() != 2 + shoulders) return false;
  for (const t::Face& f : b.faces)
    if (f.reversed || !f.alive) return false;
  if (std::fabs(b.tol - kTol) > 0.0) return false;
  if (!t::check_topology(b).empty() || !t::check_geometry(b).empty()) return false;
  const double exact = exact_volume(s);
  const double v = volume(b);
  return v > 0.0 && std::fabs(v - exact) < 1e-4 * exact;
}

}  // namespace

CAD_TEST(a_stair_is_the_shaft_solid) {
  const std::vector<o::ShaftStep> steps = {{10, 20}, {6, 5}, {12, 8}, {4, 30}};
  const Sections s = {{10, 10, 20}, {6, 6, 5}, {12, 12, 8}, {4, 4, 30}};
  const o::ShaftSolidBuild a = o::make_shaft_solid(kXY, 5, 7, steps, kTol);
  const o::TurnedSolidBuild r = o::make_turned_solid(kXY, 5, 7, s, kTol);
  CAD_REQUIRE(a.error == o::ShaftSolidError::none);
  CAD_REQUIRE(sound(r, s, {{K::wall, 0}, {K::start, 0}, {K::shoulder, 0}, {K::wall, 1}, {K::shoulder, 1}, {K::wall, 2},
                           {K::shoulder, 2}, {K::wall, 3}, {K::end, 3}}));
  const t::Body& x = a.body;
  const t::Body& y = r.body;
  CAD_REQUIRE(x.faces.size() == y.faces.size() && x.vertices.size() == y.vertices.size() &&
              x.edges.size() == y.edges.size() && x.planes.size() == y.planes.size() &&
              x.cylinders.size() == y.cylinders.size() && x.circles.size() == y.circles.size() &&
              x.lines.size() == y.lines.size());
  CAD_CHECK(y.cones.empty());
  for (std::size_t i = 0; i < x.vertices.size(); ++i) CAD_CHECK(near(x.vertices[i].point, y.vertices[i].point, 0.0));
  for (std::size_t i = 0; i < x.faces.size(); ++i) {
    CAD_CHECK(x.faces[i].surface.kind == y.faces[i].surface.kind && x.faces[i].surface.index == y.faces[i].surface.index);
    CAD_CHECK(loops_of(x, i) == loops_of(y, i));
  }
  for (std::size_t i = 0; i < x.planes.size(); ++i)
    CAD_CHECK(near(x.planes[i].origin, y.planes[i].origin, 0.0) && same(x.planes[i].normal, y.planes[i].normal));
  for (std::size_t i = 0; i < x.cylinders.size(); ++i)
    CAD_CHECK(near(x.cylinders[i].radius, y.cylinders[i].radius, 0.0) &&
              near(x.cylinders[i].frame.origin, y.cylinders[i].frame.origin, 0.0));
  for (std::size_t i = 0; i < x.circles.size(); ++i)
    CAD_CHECK(near(x.circles[i].radius, y.circles[i].radius, 0.0) &&
              near(x.circles[i].frame.origin, y.circles[i].frame.origin, 0.0) &&
              same(x.circles[i].frame.normal, y.circles[i].frame.normal));
  for (std::size_t i = 0; i < x.edges.size(); ++i) {
    CAD_CHECK(x.edges[i].alive == y.edges[i].alive);
    if (x.edges[i].alive)
      CAD_CHECK(x.edges[i].curve.kind == y.edges[i].curve.kind && near(x.edges[i].t0, y.edges[i].t0, 0.0) &&
                near(x.edges[i].t1, y.edges[i].t1, 0.0) && x.edges[i].v0 == y.edges[i].v0 && x.edges[i].v1 == y.edges[i].v1);
  }
  // The larger circle is a shoulder's first loop, stepping down and stepping up.
  CAD_CHECK(near(loop_radius(y, y.faces[2].first_loop), 10.0) && near(loop_radius(y, y.faces[4].first_loop), 12.0));
}

CAD_TEST(one_cone_section) {
  {  // widening: radius 4 at z = 0, radius 10 at z = 8
    const Sections s = {{4, 10, 8}};
    const o::TurnedSolidBuild r = o::make_turned_solid(kXY, 50, 30, s, kTol);
    CAD_REQUIRE(sound(r, s, {{K::wall, 0}, {K::start, 0}, {K::end, 0}}));
    const t::Body& b = r.body;
    CAD_REQUIRE(b.faces[0].surface.kind == t::SurfaceKind::cone && b.cones.size() == 1u && b.cylinders.empty());
    const g::Cone& c = b.cones[b.faces[0].surface.index];
    // The frame sits at the narrow end and the cone opens along its normal.
    CAD_CHECK(near(c.frame.origin, Point3{50, 30, 0}) && same(c.frame.normal, Vec3{0, 0, 1}) &&
              same(c.frame.x_dir, Vec3{1, 0, 0}) && same(c.frame.y_dir, Vec3{0, 1, 0}));
    CAD_CHECK(near(c.radius, 4.0) && near(c.half_angle, std::atan2(6.0, 8.0), 1e-12));
    // The seam: a line from the start rim to the end rim, as long as the slant.
    CAD_CHECK(near(b.vertices[0].point, Point3{54, 30, 0}) && near(b.vertices[1].point, Point3{60, 30, 8}));
    std::size_t lines = 0;
    for (const t::Edge& e : b.edges) {
      if (e.curve.kind != t::CurveKind::line) continue;
      ++lines;
      CAD_CHECK(near(e.t0, 0.0) && near(e.t1, 10.0));
      const g::Line& l = b.lines[e.curve.index];
      CAD_CHECK(near(l.origin, Point3{54, 30, 0}) && same(l.dir, Vec3{0.6, 0, 0.8}));
    }
    CAD_CHECK(lines == 1u);
    const g::Plane& start = b.planes[b.faces[1].surface.index];
    const g::Plane& end = b.planes[b.faces[2].surface.index];
    CAD_CHECK(same(start.normal, Vec3{0, 0, -1}) && near(start.origin.z, 0.0));
    CAD_CHECK(same(end.normal, Vec3{0, 0, 1}) && near(end.origin.z, 8.0));
    CAD_CHECK(near(loop_radius(b, b.faces[1].first_loop), 4.0) && near(loop_radius(b, b.faces[2].first_loop), 10.0));
  }
  {  // narrowing: radius 10 at z = 0, radius 4 at z = 8 — the frame is at the top, looking down
    const Sections s = {{10, 4, 8}};
    const o::TurnedSolidBuild r = o::make_turned_solid(kXY, 50, 30, s, kTol);
    CAD_REQUIRE(sound(r, s, {{K::wall, 0}, {K::start, 0}, {K::end, 0}}));
    const t::Body& b = r.body;
    CAD_REQUIRE(b.faces[0].surface.kind == t::SurfaceKind::cone);
    const g::Cone& c = b.cones[b.faces[0].surface.index];
    CAD_CHECK(near(c.frame.origin, Point3{50, 30, 8}) && same(c.frame.normal, Vec3{0, 0, -1}) &&
              same(c.frame.x_dir, Vec3{1, 0, 0}) && same(c.frame.y_dir, Vec3{0, -1, 0}));
    CAD_CHECK(near(c.radius, 4.0) && near(c.half_angle, std::atan2(6.0, 8.0), 1e-12));
    CAD_CHECK(near(loop_radius(b, b.faces[1].first_loop), 10.0) && near(loop_radius(b, b.faces[2].first_loop), 4.0));
  }
}

CAD_TEST(a_shaft_with_two_chamfers) {
  // 9 -> 10 over 1, radius 10 for 20, 10 -> 9 over 1: the walls meet at shared circles, no shoulder.
  const Sections s = {{9, 10, 1}, {10, 10, 20}, {10, 9, 1}};
  const o::TurnedSolidBuild r = o::make_turned_solid(kXY, 0, 0, s, kTol);
  CAD_REQUIRE(sound(r, s, {{K::wall, 0}, {K::start, 0}, {K::wall, 1}, {K::wall, 2}, {K::end, 2}}));
  const t::Body& b = r.body;
  CAD_CHECK(b.faces[0].surface.kind == t::SurfaceKind::cone && b.faces[2].surface.kind == t::SurfaceKind::cylinder &&
            b.faces[3].surface.kind == t::SurfaceKind::cone);
  CAD_CHECK(b.edges.size() == 7u && b.vertices.size() == 4u && b.planes.size() == 2u);
  const g::Cone& c0 = b.cones[b.faces[0].surface.index];
  const g::Cone& c2 = b.cones[b.faces[3].surface.index];
  const g::Cylinder& w = b.cylinders[b.faces[2].surface.index];
  CAD_CHECK(near(c0.radius, 9.0) && near(c0.frame.origin.z, 0.0) && same(c0.frame.normal, Vec3{0, 0, 1}));
  CAD_CHECK(near(c2.radius, 9.0) && near(c2.frame.origin.z, 22.0) && same(c2.frame.normal, Vec3{0, 0, -1}));
  CAD_CHECK(near(c0.half_angle, kPi / 4, 1e-12) && near(c2.half_angle, kPi / 4, 1e-12));
  CAD_CHECK(near(w.radius, 10.0) && near(w.frame.origin.z, 1.0) && same(w.frame.normal, Vec3{0, 0, 1}));
  // Every circle: a full turn, its vertex at angle 0.
  std::size_t circles = 0;
  for (const t::Edge& e : b.edges) {
    if (e.curve.kind != t::CurveKind::circle) continue;
    ++circles;
    const g::Circle& c = b.circles[e.curve.index];
    CAD_CHECK(near(e.t0, 0.0) && near(e.t1, 2.0 * kPi) && e.v0 == e.v1);
    CAD_CHECK(near(t::at(b, e.v0).point, Point3{c.radius, 0.0, c.frame.origin.z}));
  }
  CAD_CHECK(circles == 4u);
  CAD_CHECK(near(b.vertices[0].point, Point3{9, 0, 0}) && near(b.vertices[1].point, Point3{10, 0, 1}) &&
            near(b.vertices[2].point, Point3{10, 0, 21}) && near(b.vertices[3].point, Point3{9, 0, 22}));
}

CAD_TEST(cylinders_cones_and_shoulders) {
  // radius 10; a shoulder down to 6; a cone 6 -> 8; radius 8; a shoulder up to 12; a cone 12 -> 4.
  const Sections s = {{10, 10, 20}, {6, 8, 10}, {8, 8, 5}, {12, 4, 10}};
  const o::TurnedSolidBuild r = o::make_turned_solid(kXY, 5, 7, s, kTol);
  CAD_REQUIRE(sound(r, s, {{K::wall, 0}, {K::start, 0}, {K::shoulder, 0}, {K::wall, 1}, {K::wall, 2}, {K::shoulder, 2},
                           {K::wall, 3}, {K::end, 3}}));
  const t::Body& b = r.body;
  CAD_CHECK(b.faces[3].surface.kind == t::SurfaceKind::cone && b.faces[4].surface.kind == t::SurfaceKind::cylinder &&
            b.faces[6].surface.kind == t::SurfaceKind::cone);
  const g::Plane& s0 = b.planes[b.faces[2].surface.index];
  const g::Plane& s2 = b.planes[b.faces[5].surface.index];
  CAD_CHECK(near(s0.origin.z, 20.0) && same(s0.normal, Vec3{0, 0, 1}));    // faces the thinner side
  CAD_CHECK(near(s2.origin.z, 35.0) && same(s2.normal, Vec3{0, 0, -1}));
  CAD_CHECK(near(loop_radius(b, b.faces[2].first_loop), 10.0) &&
            near(loop_radius(b, t::at(b, b.faces[2].first_loop).next), 6.0));
  CAD_CHECK(near(loop_radius(b, b.faces[5].first_loop), 12.0) &&
            near(loop_radius(b, t::at(b, b.faces[5].first_loop).next), 8.0));
  const g::Cone& c1 = b.cones[b.faces[3].surface.index];
  const g::Cone& c3 = b.cones[b.faces[6].surface.index];
  CAD_CHECK(near(c1.radius, 6.0) && near(c1.frame.origin, Point3{5, 7, 20}) && near(c1.half_angle, std::atan2(2.0, 10.0), 1e-12));
  CAD_CHECK(near(c3.radius, 4.0) && near(c3.frame.origin, Point3{5, 7, 45}) && same(c3.frame.normal, Vec3{0, 0, -1}) &&
            near(c3.half_angle, std::atan2(8.0, 10.0), 1e-12));
  const g::Cylinder& w2 = b.cylinders[b.faces[4].surface.index];
  CAD_CHECK(near(w2.radius, 8.0) && near(w2.frame.origin, Point3{5, 7, 30}));
  const g::Plane& end = b.planes[b.faces[7].surface.index];
  CAD_CHECK(near(end.origin.z, 45.0) && same(end.normal, Vec3{0, 0, 1}));
}

CAD_TEST(radii_within_tol_are_equal) {
  {  // the next section starts 5e-7 off: no shoulder, and it starts where the last one ended
    const Sections s = {{10, 10, 20}, {10.0000005, 6, 8}};
    const o::TurnedSolidBuild r = o::make_turned_solid(kXY, 0, 0, s, kTol);
    CAD_REQUIRE(r.error == E::none && r.body.faces.size() == 4u && r.body.vertices.size() == 3u);
    CAD_CHECK(r.faces[2].kind == K::wall && r.faces[2].section == 1u && r.faces[3].kind == K::end);
    CAD_CHECK(near(r.body.vertices[1].point, Point3{10, 0, 20}, 0.0));
    CAD_CHECK(near(r.body.cones[0].half_angle, std::atan2(4.0, 8.0), 1e-12));
    CAD_CHECK(t::check_topology(r.body).empty() && t::check_geometry(r.body).empty());
  }
  {  // 1e-5 off is a shoulder
    const Sections s = {{10, 10, 20}, {10.00001, 6, 8}};
    const o::TurnedSolidBuild r = o::make_turned_solid(kXY, 0, 0, s, kTol);
    CAD_REQUIRE(r.error == E::none && r.body.faces.size() == 5u);
    CAD_CHECK(r.faces[2].kind == K::shoulder && r.faces[2].section == 0u);
  }
  {  // a section whose two radii are within tol is a cylinder of its starting radius
    const Sections s = {{7, 7.0000005, 20}};
    const o::TurnedSolidBuild r = o::make_turned_solid(kXY, 0, 0, s, kTol);
    CAD_REQUIRE(r.error == E::none && r.body.cones.empty() && r.body.cylinders.size() == 1u);
    CAD_CHECK(near(r.body.cylinders[0].radius, 7.0, 0.0) && near(r.body.vertices[1].point, Point3{7, 0, 20}, 0.0));
    for (const t::Edge& e : r.body.edges)
      if (e.curve.kind == t::CurveKind::line) CAD_CHECK(near(e.t1, 20.0, 0.0));
  }
  {  // 1e-5 apart is a cone
    const Sections s = {{7, 7.00001, 20}};
    const o::TurnedSolidBuild r = o::make_turned_solid(kXY, 0, 0, s, kTol);
    CAD_CHECK(r.error == E::none && r.body.cones.size() == 1u && r.body.cylinders.empty());
  }
  {  // a cone that ends within tol of the next cylinder: joined, and the cylinder takes the cone's end
    const Sections s = {{4, 9, 5}, {9.0000004, 9.0000008, 10}, {9.0000008, 5, 4}};
    const o::TurnedSolidBuild r = o::make_turned_solid(kXY, 0, 0, s, kTol);
    CAD_REQUIRE(r.error == E::none && r.body.faces.size() == 5u);
    CAD_CHECK(near(r.body.cylinders[0].radius, 9.0, 0.0) && near(r.body.vertices[2].point, Point3{9, 0, 15}, 0.0));
  }
  {  // the join is judged from where the last section ENDED, and so is cylinder or cone
    const Sections s = {{4, 9, 5}, {9.0000008, 9.0000016, 10}};
    const o::TurnedSolidBuild r = o::make_turned_solid(kXY, 0, 0, s, kTol);
    CAD_REQUIRE(r.error == E::none && r.body.faces.size() == 4u);
    CAD_CHECK(r.body.cones.size() == 2u && r.body.cylinders.empty());
  }
  {  // exactly tol apart is still equal (0.5 is exact in binary)
    const o::TurnedSolidBuild a = o::make_turned_solid(kXY, 0, 0, Sections{{10, 10, 20}, {10.5, 6, 8}}, 0.5);
    CAD_CHECK(a.error == E::none && a.body.faces.size() == 4u);
    const o::TurnedSolidBuild c = o::make_turned_solid(kXY, 0, 0, Sections{{7, 7.5, 20}}, 0.5);
    CAD_CHECK(c.error == E::none && c.body.cylinders.size() == 1u && c.body.cones.empty());
  }
}

CAD_TEST(a_shoulder_after_a_cone) {
  // The cone ends at radius 10; the next section, radius 8, is thinner than that end though wider
  // than the cone's start: the shoulder faces up and its first loop is the cone's end circle.
  const Sections s = {{6, 10, 5}, {8, 8, 5}};
  const o::TurnedSolidBuild r = o::make_turned_solid(kXY, 0, 0, s, kTol);
  CAD_REQUIRE(sound(r, s, {{K::wall, 0}, {K::start, 0}, {K::shoulder, 0}, {K::wall, 1}, {K::end, 1}}));
  const t::Body& b = r.body;
  const g::Plane& sh = b.planes[b.faces[2].surface.index];
  CAD_CHECK(near(sh.origin.z, 5.0) && same(sh.normal, Vec3{0, 0, 1}));
  CAD_CHECK(near(loop_radius(b, b.faces[2].first_loop), 10.0) &&
            near(loop_radius(b, t::at(b, b.faces[2].first_loop).next), 8.0));
}

CAD_TEST(another_plane) {
  // The YZ plane at x = 7: the axis runs along +X through y = 3, z = 4.
  const g::Plane yz{Point3{7, 0, 0}, Vec3{0, 1, 0}, Vec3{0, 0, 1}, Vec3{1, 0, 0}};
  const Sections s = {{8, 8, 10}, {8, 3, 15}};
  const o::TurnedSolidBuild r = o::make_turned_solid(yz, 3, 4, s, kTol);
  CAD_REQUIRE(sound(r, s, {{K::wall, 0}, {K::start, 0}, {K::wall, 1}, {K::end, 1}}));
  const t::Body& b = r.body;
  const g::Cone& c = b.cones[b.faces[2].surface.index];
  CAD_CHECK(near(c.frame.origin, Point3{32, 3, 4}) && same(c.frame.normal, Vec3{-1, 0, 0}) &&
            same(c.frame.x_dir, Vec3{0, 1, 0}) && same(c.frame.y_dir, Vec3{0, 0, -1}) && near(c.radius, 3.0));
  CAD_CHECK(near(b.vertices[0].point, Point3{7, 11, 4}) && near(b.vertices[2].point, Point3{32, 6, 4}));
  const g::Plane& end = b.planes[b.faces[3].surface.index];
  CAD_CHECK(same(end.normal, Vec3{1, 0, 0}) && near(end.origin.x, 32.0));
}

CAD_TEST(errors) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  const Sections ok = {{10, 10, 20}, {6, 4, 30}};
  const auto fails = [](const o::TurnedSolidBuild& r, E e, std::uint32_t section) {
    return r.error == e && r.section == section && r.body.faces.empty() && r.body.vertices.empty() && r.faces.empty();
  };
  const auto make = [](const Sections& s) { return o::make_turned_solid(kXY, 0, 0, s, kTol); };
  for (const double tol : {0.0, -1.0, nan, inf}) CAD_CHECK(fails(o::make_turned_solid(kXY, 0, 0, ok, tol), E::bad_tolerance, 0));
  CAD_CHECK(fails(o::make_turned_solid(kXY, nan, 0, ok, kTol), E::bad_center, 0));
  CAD_CHECK(fails(o::make_turned_solid(kXY, 0, inf, ok, kTol), E::bad_center, 0));
  CAD_CHECK(fails(make(Sections{}), E::no_sections, 0));
  // Either radius: a section may not start or end on the axis (a point), nor beyond it.
  CAD_CHECK(fails(make({{0, 5, 20}}), E::bad_radius, 0));
  CAD_CHECK(fails(make({{5, 0, 20}}), E::bad_radius, 0));
  CAD_CHECK(fails(make({{5, kTol, 20}}), E::bad_radius, 0));
  CAD_CHECK(fails(make({{kTol, 5, 20}}), E::bad_radius, 0));
  CAD_CHECK(fails(make({{10, 10, 20}, {6, -6, 30}}), E::bad_radius, 1));
  CAD_CHECK(fails(make({{10, 10, 20}, {nan, 6, 30}}), E::bad_radius, 1));
  CAD_CHECK(fails(make({{10, 10, 20}, {6, inf, 30}}), E::bad_radius, 1));
  CAD_CHECK(fails(make({{10, 10, 0}}), E::bad_length, 0));
  CAD_CHECK(fails(make({{10, 10, 20}, {6, 6, inf}}), E::bad_length, 1));
  CAD_CHECK(fails(make({{10, 10, 20}, {6, 6, kTol}}), E::bad_length, 1));
  CAD_CHECK(fails(make({{10, 10, -3}}), E::bad_length, 0));
  // Two cylinders of one radius with nothing between them would be one surface cut in two.
  CAD_CHECK(fails(make({{10, 10, 20}, {10, 10, 30}}), E::same_radius, 1));
  CAD_CHECK(fails(make({{10, 10, 20}, {6, 6, 30}, {6.0000005, 6, 5}}), E::same_radius, 2));
  CAD_CHECK(fails(make({{4, 9, 5}, {9, 9, 10}, {9.0000005, 9.000001, 4}}), E::same_radius, 2));
  CAD_CHECK(make({{10, 10, 20}, {6, 6, 30}, {6.00001, 6.00001, 5}}).error == E::none);
  // A cone on a cylinder, a cylinder on a cone and a cone on a cone are fine.
  CAD_CHECK(make({{10, 10, 20}, {10, 8, 30}}).error == E::none && make({{8, 10, 20}, {10, 10, 30}}).error == E::none &&
            make({{8, 10, 20}, {10, 3, 30}}).error == E::none);
  // Order within a section and across sections.
  CAD_CHECK(fails(make({{0, 0, 0}}), E::bad_radius, 0));
  CAD_CHECK(fails(make({{10, 10, 0}, {0, 5, 5}}), E::bad_length, 0));
  CAD_CHECK(fails(make({{10, 10, 20}, {10, 10, 0}}), E::bad_length, 1));
  CAD_CHECK(fails(make({{10, 10, 20}, {10, 10, 5}, {0, 1, 1}}), E::same_radius, 1));
  CAD_CHECK(fails(o::make_turned_solid(kXY, nan, 0, Sections{}, kTol), E::bad_center, 0));
  CAD_CHECK(fails(o::make_turned_solid(kXY, nan, 0, ok, 0.0), E::bad_tolerance, 0));
}
