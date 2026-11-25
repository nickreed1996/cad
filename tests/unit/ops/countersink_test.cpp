// countersink_test.cpp — acceptance tests for T-303: add_countersink in cad/ops/countersink.hpp
// (D-026) — the wall of a round hole is split by a circle and its upper part becomes a cone.
//
// - a 90 degree countersink on a hole in a block: a valid body with one more face, vertex and edge
//   than before; the old wall is the cone, the new face the rest of the bore; every point, radius
//   and frame where it should be; the right volume;
// - other angles, other access directions, the end of a round boss, two holes side by side, a
//   counterbore's seat;
// - the checks in order — the hole, the radius, the angle, the depth — each leaving the body as
//   it was.
#include "cad/ops/countersink.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <utility>

#include "cad/geom/circle.hpp"
#include "cad/geom/cone.hpp"
#include "cad/geom/cylinder.hpp"
#include "cad/geom/plane.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/mesh/curved_mesh.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/ops/cylinder_solid.hpp"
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
using E = ops::CountersinkError;

namespace {

const double kTol = 1e-6;
const double kPi = 3.14159265358979323846;
const double kInf = std::numeric_limits<double>::infinity();
const double kNan = std::numeric_limits<double>::quiet_NaN();

bool near(double a, double b, double tol = 1e-9) { return std::fabs(a - b) <= tol; }
bool at_point(Point3 p, double x, double y, double z) { return near(p.x, x) && near(p.y, y) && near(p.z, z); }
bool same(Vec3 a, Vec3 b) { return a.x == b.x && a.y == b.y && a.z == b.z; }

bool valid(const t::Body& b) { return t::check_topology(b).empty() && t::check_geometry(b).empty(); }

t::Body stock() { return ops::make_stock({100.0, 60.0, 20.0}, kTol).body; }

double volume(const t::Body& b) {
  const cad::mesh::CurvedMesh cm = cad::mesh::mesh_body(b, 512);
  if (cm.error != cad::mesh::CurvedMeshError::none || !cad::mesh::is_closed_oriented(cm.mesh)) return -1.0;
  return cad::mesh::mesh_volume(cm.mesh);
}

// What a countersink of top radius R and height h takes out beyond a hole of radius r.
double extra(double R, double r, double h) { return kPi * h * (R * R + R * r + r * r) / 3.0 - kPi * r * r * h; }

std::size_t live_vertices(const t::Body& b) {
  std::size_t n = 0;
  for (const t::Vertex& v : b.vertices) n += v.alive ? 1u : 0u;
  return n;
}
std::size_t live_edges(const t::Body& b) {
  std::size_t n = 0;
  for (const t::Edge& e : b.edges) n += e.alive ? 1u : 0u;
  return n;
}
int coedges_of(const t::Body& b, t::FaceId f) {
  int n = 0;
  const t::LoopId l = t::at(b, f).first_loop;
  if (t::at(b, l).next.valid()) return -1;  // more than one loop
  const t::CoedgeId c0 = t::at(b, l).first;
  t::CoedgeId c = c0;
  do {
    ++n;
    c = t::at(b, c).next;
  } while (!(c == c0) && n < 100);
  return n;
}

// The z of the vertex where the cone meets the bore.
double b_z(const ops::RecessOpResult& r, const ops::CountersinkBuild& c) { return t::at(r.body, c.vertex).point.z; }

// A hole of radius 2.75, 15 deep, at (50, 30) in the top of the block.
ops::RecessOpResult hole_in_block() { return ops::round_hole(stock(), Vec3{0.0, 0.0, 1.0}, {50.0, 30.0}, 2.75, 15.0, kTol); }

// add_countersink refused with `e` and changed nothing.
bool refused(const ops::RecessOpResult& r, const ops::RecessTopology& topo, double radius, double half_angle, E e,
             double tol = kTol) {
  t::Body b = r.body;
  const ops::CountersinkBuild c = ops::add_countersink(b, topo, radius, half_angle, tol);
  const t::Face& w = t::at(b, r.topo.walls[0]);
  return c.error == e && !c.cone.valid() && !c.bore.valid() && !c.edge.valid() && !c.vertex.valid() && c.height == 0.0 &&
         b.faces.size() == r.body.faces.size() && b.vertices.size() == r.body.vertices.size() &&
         b.edges.size() == r.body.edges.size() && b.coedges.size() == r.body.coedges.size() &&
         b.cones.size() == r.body.cones.size() && b.circles.size() == r.body.circles.size() &&
         b.lines.size() == r.body.lines.size() && w.surface.kind == t::SurfaceKind::cylinder &&
         at_point(t::at(b, r.topo.top[0]).point, 52.75, 30.0, 20.0) &&
         near(b.circles[t::at(b, r.topo.top_edges[0]).curve.index].radius, 2.75) && valid(b);
}

}  // namespace

CAD_TEST(a_countersink_on_a_hole_in_a_block) {
  ops::RecessOpResult r = hole_in_block();
  CAD_REQUIRE(r.error == ops::RecessOpError::none && r.body.faces.size() == 8u && valid(r.body));
  const std::size_t v0 = live_vertices(r.body), e0 = live_edges(r.body);
  const t::FaceId wall = r.topo.walls[0];
  t::Body b = r.body;
  // Top radius 5.2 at 45 degrees: the cone is 5.2 - 2.75 = 2.45 high.
  const ops::CountersinkBuild c = ops::add_countersink(b, r.topo, 5.2, kPi / 4.0, kTol);
  CAD_REQUIRE(c.error == E::none);
  CAD_CHECK(near(c.height, 2.45));
  CAD_REQUIRE(valid(b));
  // One more face, vertex and edge; the old wall is the cone, the new face (the last) the bore.
  CAD_CHECK(b.faces.size() == 9u && live_vertices(b) == v0 + 1u && live_edges(b) == e0 + 2u);
  CAD_CHECK(c.cone == wall && c.bore.index == 8u && c.vertex.index == b.vertices.size() - 1u &&
            c.edge.index == b.edges.size() - 1u);
  // The cone: reversed (a hole's wall), its frame at the narrow end with the face's axes, radius
  // the hole's, opening upward at 45 degrees.
  const t::Face& cf = t::at(b, c.cone);
  CAD_REQUIRE(cf.surface.kind == t::SurfaceKind::cone && cf.reversed && cf.alive);
  const g::Cone& k = b.cones[cf.surface.index];
  CAD_CHECK(at_point(k.frame.origin, 50.0, 30.0, 17.55) && near(k.radius, 2.75) && near(k.half_angle, kPi / 4.0));
  CAD_CHECK(same(k.frame.normal, Vec3{0.0, 0.0, 1.0}) && same(k.frame.x_dir, Vec3{1.0, 0.0, 0.0}) &&
            same(k.frame.y_dir, Vec3{0.0, 1.0, 0.0}));
  // The bore: still the hole's cylinder, reversed.
  const t::Face& bf = t::at(b, c.bore);
  CAD_REQUIRE(bf.surface.kind == t::SurfaceKind::cylinder && bf.reversed && bf.alive);
  CAD_CHECK(near(b.cylinders[bf.surface.index].radius, 2.75) &&
            at_point(b.cylinders[bf.surface.index].frame.origin, 50.0, 30.0, 20.0));
  // The vertices: the top one moved out to the countersink's radius, the new one where the cone
  // meets the bore, the bottom one untouched.
  CAD_CHECK(at_point(t::at(b, r.topo.top[0]).point, 55.2, 30.0, 20.0));
  CAD_CHECK(at_point(t::at(b, c.vertex).point, 52.75, 30.0, 17.55));
  CAD_CHECK(at_point(t::at(b, r.topo.bottom[0]).point, 52.75, 30.0, 5.0));
  // The circles: the opening is the countersink's, the new edge the hole's at the cone's foot.
  const t::Edge& top = t::at(b, r.topo.top_edges[0]);
  CAD_CHECK(near(b.circles[top.curve.index].radius, 5.2) && at_point(b.circles[top.curve.index].frame.origin, 50.0, 30.0, 20.0));
  const t::Edge& mid = t::at(b, c.edge);
  CAD_REQUIRE(mid.curve.kind == t::CurveKind::circle && mid.v0 == c.vertex && mid.v1 == c.vertex);
  CAD_CHECK(near(b.circles[mid.curve.index].radius, 2.75) && at_point(b.circles[mid.curve.index].frame.origin, 50.0, 30.0, 17.55));
  CAD_CHECK(near(mid.t1 - mid.t0, 2.0 * kPi));
  // The seam is two lines now: the slanted one down the cone, the straight one down the bore.
  const t::Edge& s0 = t::at(b, r.topo.verticals[0]);
  CAD_CHECK(s0.curve.kind == t::CurveKind::line && s0.v0 == r.topo.top[0] && s0.v1 == c.vertex &&
            near(s0.t1 - s0.t0, 2.45 * std::sqrt(2.0)));
  // Each wall face has one loop of four coedges: a circle, the seam, a circle, the seam again.
  CAD_CHECK(coedges_of(b, c.cone) == 4 && coedges_of(b, c.bore) == 4 && coedges_of(b, r.topo.floor) == 1);
  const double exact = 100.0 * 60.0 * 20.0 - kPi * 2.75 * 2.75 * 15.0 - extra(5.2, 2.75, 2.45);
  const double v = volume(b);
  CAD_CHECK(v > 0.0 && std::fabs(v - exact) < 1e-6 * exact);
}

CAD_TEST(other_angles_directions_and_bodies) {
  {  // 82 degrees included (41 a side), and 120: the height follows the tangent
    for (const double half : {41.0 * kPi / 180.0, kPi / 3.0, 0.2}) {
      ops::RecessOpResult r = hole_in_block();
      const ops::CountersinkBuild c = ops::add_countersink(r.body, r.topo, 5.0, half, kTol);
      CAD_REQUIRE(c.error == E::none && valid(r.body));
      const double h = 2.25 / std::tan(half);
      CAD_CHECK(near(c.height, h) && near(b_z(r, c), 20.0 - h));
      CAD_CHECK(near(r.body.cones[t::at(r.body, c.cone).surface.index].half_angle, half));
      const double exact = 120000.0 - kPi * 2.75 * 2.75 * 15.0 - extra(5.0, 2.75, h);
      const double v = volume(r.body);
      CAD_CHECK(v > 0.0 && std::fabs(v - exact) < 1e-6 * exact);
    }
  }
  {  // from below and from the side: the cone opens along the face's own normal
    const t::Body s = stock();
    ops::RecessOpResult r = ops::round_hole(s, Vec3{0.0, 0.0, -1.0}, {30.0, 20.0}, 2.0, 8.0, kTol);
    CAD_REQUIRE(r.error == ops::RecessOpError::none);
    ops::CountersinkBuild c = ops::add_countersink(r.body, r.topo, 3.5, kPi / 4.0, kTol);
    CAD_REQUIRE(c.error == E::none && valid(r.body));
    const g::Cone& k = r.body.cones[t::at(r.body, c.cone).surface.index];
    CAD_CHECK(at_point(k.frame.origin, 30.0, 20.0, 1.5) && same(k.frame.normal, Vec3{0.0, 0.0, -1.0}) && near(k.radius, 2.0));
    CAD_CHECK(near(t::at(r.body, c.vertex).point.z, 1.5) && near(t::at(r.body, r.topo.top[0]).point.z, 0.0));
    double v = volume(r.body);
    double exact = 120000.0 - kPi * 4.0 * 8.0 - extra(3.5, 2.0, 1.5);
    CAD_CHECK(v > 0.0 && std::fabs(v - exact) < 1e-6 * exact);

    ops::RecessOpResult x = ops::round_hole(s, Vec3{1.0, 0.0, 0.0}, {25.0, 10.0}, 2.0, 8.0, kTol);
    CAD_REQUIRE(x.error == ops::RecessOpError::none);
    c = ops::add_countersink(x.body, x.topo, 3.0, kPi / 4.0, kTol);
    CAD_REQUIRE(c.error == E::none && valid(x.body));
    const g::Cone& kx = x.body.cones[t::at(x.body, c.cone).surface.index];
    CAD_CHECK(at_point(kx.frame.origin, 99.0, 25.0, 10.0) && same(kx.frame.normal, Vec3{1.0, 0.0, 0.0}));
    v = volume(x.body);
    exact = 120000.0 - kPi * 4.0 * 8.0 - extra(3.0, 2.0, 1.0);
    CAD_CHECK(v > 0.0 && std::fabs(v - exact) < 1e-6 * exact);
  }
  {  // two holes side by side, both countersunk; then a third hole cut into the result
    ops::RecessOpResult r1 = ops::round_hole(stock(), Vec3{0.0, 0.0, 1.0}, {30.0, 30.0}, 2.75, 15.0, kTol);
    CAD_REQUIRE(r1.error == ops::RecessOpError::none);
    CAD_REQUIRE(ops::add_countersink(r1.body, r1.topo, 5.2, kPi / 4.0, kTol).error == E::none);
    ops::RecessOpResult r2 = ops::round_hole(r1.body, Vec3{0.0, 0.0, 1.0}, {70.0, 30.0}, 2.75, 15.0, kTol);
    CAD_REQUIRE(r2.error == ops::RecessOpError::none);
    const ops::CountersinkBuild c2 = ops::add_countersink(r2.body, r2.topo, 5.2, kPi / 4.0, kTol);
    CAD_REQUIRE(c2.error == E::none && valid(r2.body) && r2.body.faces.size() == 12u);
    CAD_CHECK(c2.bore.index == 11u);
    const double exact = 120000.0 - 2.0 * (kPi * 2.75 * 2.75 * 15.0 + extra(5.2, 2.75, 2.45));
    const double v = volume(r2.body);
    CAD_CHECK(v > 0.0 && std::fabs(v - exact) < 1e-6 * exact);
    const ops::RecessOpResult r3 = ops::round_hole(r2.body, Vec3{0.0, 0.0, 1.0}, {50.0, 30.0}, 2.0, 5.0, kTol);
    CAD_CHECK(r3.error == ops::RecessOpError::none && valid(r3.body));
    // A hole centred inside the countersink's opening finds no face.
    CAD_CHECK(ops::round_hole(r2.body, Vec3{0.0, 0.0, 1.0}, {34.5, 30.0}, 0.2, 1.0, kTol).error == ops::RecessOpError::no_face);
  }
  {  // in the end of a round boss about (50, 30), radius 20, z 0..20
    ops::CylinderSolidBuild cyl = ops::make_cylinder_solid(g::Plane{}, 50.0, 30.0, 20.0, 20.0, kTol);
    CAD_REQUIRE(cyl.error == ops::CylinderSolidError::none);
    ops::RecessOpResult r = ops::round_hole(cyl.body, Vec3{0.0, 0.0, 1.0}, {50.0, 30.0}, 4.0, 12.0, kTol);
    CAD_REQUIRE(r.error == ops::RecessOpError::none);
    CAD_REQUIRE(ops::add_countersink(r.body, r.topo, 7.0, kPi / 4.0, kTol).error == E::none);
    CAD_CHECK(valid(r.body) && r.body.faces.size() == 6u);
    const double exact = kPi * (400.0 * 20.0 - 16.0 * 12.0) - extra(7.0, 4.0, 3.0);
    const double v = volume(r.body);
    CAD_CHECK(v > 0.0 && std::fabs(v - exact) < 1e-4 * exact);
  }
}

CAD_TEST(the_checks_in_order) {
  const ops::RecessOpResult r = hole_in_block();
  CAD_REQUIRE(r.error == ops::RecessOpError::none);
  // The hole first, whatever else is wrong: not one wall, a wall that is no face, a wall that is
  // not a reversed cylinder.
  {
    ops::RecessTopology bad = r.topo;
    bad.walls.push_back(bad.walls[0]);
    CAD_CHECK(refused(r, bad, kNan, kNan, E::bad_hole));
    bad = r.topo;
    bad.walls.clear();
    CAD_CHECK(refused(r, bad, 5.2, kPi / 4.0, E::bad_hole));
    bad = r.topo;
    bad.verticals.clear();
    CAD_CHECK(refused(r, bad, 5.2, kPi / 4.0, E::bad_hole));
    bad = r.topo;
    bad.top.push_back(bad.top[0]);
    CAD_CHECK(refused(r, bad, 5.2, kPi / 4.0, E::bad_hole));
    bad = r.topo;
    bad.bottom.clear();
    CAD_CHECK(refused(r, bad, 5.2, kPi / 4.0, E::bad_hole));
    bad = r.topo;
    bad.top_edges.clear();
    CAD_CHECK(refused(r, bad, 5.2, kPi / 4.0, E::bad_hole));
    bad = r.topo;
    bad.bottom_edges.push_back(bad.bottom_edges[0]);
    CAD_CHECK(refused(r, bad, 5.2, kPi / 4.0, E::bad_hole));
    bad = r.topo;
    bad.walls[0] = t::make_handle<t::FaceTag>(500);
    CAD_CHECK(refused(r, bad, kNan, kNan, E::bad_hole));
    bad.walls[0] = t::make_handle<t::FaceTag>(4000000000u);
    CAD_CHECK(refused(r, bad, kNan, kNan, E::bad_hole));
    bad.walls[0] = t::make_handle<t::FaceTag>(static_cast<std::uint32_t>(r.body.faces.size()));
    CAD_CHECK(refused(r, bad, kNan, kNan, E::bad_hole));
    bad = r.topo;
    bad.walls[0] = r.topo.floor;  // a plane
    CAD_CHECK(refused(r, bad, kNan, kNan, E::bad_hole));
    // An unreversed cylinder is a boss's wall, not a hole's.
    ops::CylinderSolidBuild cyl = ops::make_cylinder_solid(g::Plane{}, 50.0, 30.0, 20.0, 20.0, kTol);
    CAD_REQUIRE(cyl.error == ops::CylinderSolidError::none);
    for (std::uint32_t f = 0; f < 3u; ++f) {
      bad = r.topo;
      bad.walls[0] = t::make_handle<t::FaceTag>(f);
      t::Body b = cyl.body;
      CAD_CHECK(ops::add_countersink(b, bad, 25.0, kPi / 4.0, kTol).error == E::bad_hole && b.faces.size() == 3u);
    }
    // The pocket of a rounded rectangle has eight walls.
    const ops::RecessOpResult p = ops::rounded_pocket(stock(), Vec3{0.0, 0.0, 1.0}, {50.0, 30.0}, {40.0, 12.0}, 3.0, 8.0, kTol);
    CAD_REQUIRE(p.error == ops::RecessOpError::none);
    t::Body b = p.body;
    CAD_CHECK(ops::add_countersink(b, p.topo, 5.2, kPi / 4.0, kTol).error == E::bad_hole && b.faces.size() == p.body.faces.size());
  }
  // The radius: finite and more than tol above the hole's — before the angle is looked at.
  for (const double radius : {2.75, 2.0, 0.0, -5.0, kInf, -kInf, kNan, 2.75 + 0.5 * kTol})
    CAD_CHECK(refused(r, r.topo, radius, kNan, E::bad_radius));
  CAD_CHECK(refused(r, r.topo, 2.76, kPi / 4.0, E::bad_radius, 0.01));
  // The angle: strictly between 0 and a quarter turn — before the depth is looked at.
  for (const double half : {0.0, -0.5, kPi / 2.0, 2.0, kPi, 4.0, 7.0, kInf, -kInf, kNan}) CAD_CHECK(refused(r, r.topo, 500.0, half, E::bad_angle));
  // ... and a cone no higher than tol is no face: 1e-4 wider at 89.99 degrees is 1.7e-8 high.
  CAD_CHECK(refused(r, r.topo, 2.7501, 89.99 * kPi / 180.0, E::bad_angle));
  CAD_CHECK(refused(r, r.topo, 4.0, kPi / 3.0, E::bad_angle, 1.0));  // 1.25 wider at 60 degrees: 0.72 high
  // The depth: the cone must end more than tol above the floor. The hole is 15 deep.
  CAD_CHECK(refused(r, r.topo, 17.75, kPi / 4.0, E::too_deep));
  CAD_CHECK(refused(r, r.topo, 30.0, kPi / 4.0, E::too_deep));
  CAD_CHECK(refused(r, r.topo, 5.2, 0.1, E::too_deep));
  CAD_CHECK(refused(r, r.topo, 16.75, kPi / 4.0, E::too_deep, 1.0));
  {
    t::Body b = r.body;
    const ops::CountersinkBuild c = ops::add_countersink(b, r.topo, 17.7, kPi / 4.0, kTol);  // 14.95 high
    CAD_CHECK(c.error == E::none && near(c.height, 14.95) && valid(b));
  }
  // A second countersink on the same hole: its wall is a cone now.
  {
    t::Body b = r.body;
    CAD_REQUIRE(ops::add_countersink(b, r.topo, 5.2, kPi / 4.0, kTol).error == E::none);
    const std::size_t faces = b.faces.size();
    CAD_CHECK(ops::add_countersink(b, r.topo, 6.0, kPi / 4.0, kTol).error == E::bad_hole && b.faces.size() == faces && valid(b));
  }
}
