// edge_fillet_test.cpp — acceptance tests for T-364: a fillet on a straight edge between two plane
// faces that are square to each other (cad/ops/edge_fillet.hpp: add_edge_fillet; SPEC §4.1, D-048).
//
// - one edge of a block: the new last face is a quarter cylinder of the radius, its axis `radius`
//   inside both faces; its two end edges are quarter circles about that axis; the two faces keep
//   their planes; the body stays valid, meshes, and has the volume of the block less the corner;
// - several edges one after the other, also two that share no corner;
// - what is refused, in the fixed order, with the body unchanged: bad_edge, bad_radius, not_planes,
//   not_square, concave, bad_corner (also an end that is not square to the edge), too_big.
#include "cad/ops/edge_fillet.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <vector>

#include "cad/geom/circle.hpp"
#include "cad/geom/cylinder.hpp"
#include "cad/geom/plane.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/mesh/part_mesh.hpp"
#include "cad/ops/cylinder_solid.hpp"
#include "cad/ops/prism.hpp"
#include "cad/ops/stock.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"

namespace t = cad::topo;
namespace ops = cad::ops;
using cad::math::Point3;
using cad::math::Vec3;
using E = ops::EdgeFilletError;

namespace {

const double kTol = 1e-6;
const double kPi = std::numbers::pi;
const double kInf = std::numeric_limits<double>::infinity();
const double kNan = std::numeric_limits<double>::quiet_NaN();

bool near(double a, double b, double tol = 1e-9) { return std::fabs(a - b) <= tol; }
bool at_point(Point3 p, Point3 q) { return near(p.x, q.x) && near(p.y, q.y) && near(p.z, q.z); }
bool valid(const t::Body& b) { return t::check_topology(b).empty() && t::check_geometry(b).empty(); }

// The volume of the body's mesh; -1 when it does not mesh. Arcs are chords in a mesh, so this is a
// little under the true volume of a filleted body.
double mesh_volume(const t::Body& b) {
  const cad::mesh::PartMesh pm = cad::mesh::part_mesh(b);
  return pm.ok ? cad::mesh::mesh_volume(pm.mesh) : -1.0;
}

std::size_t live_faces(const t::Body& b) {
  std::size_t n = 0;
  for (const t::Face& f : b.faces) n += f.alive ? 1u : 0u;
  return n;
}

// The live edge whose ends are at p and q (either way round); invalid when there is none.
t::EdgeId edge_at(const t::Body& b, Point3 p, Point3 q) {
  for (std::uint32_t i = 0; i < b.edges.size(); ++i) {
    const t::Edge& e = b.edges[i];
    if (!e.alive) continue;
    const Point3 a = t::at(b, e.v0).point;
    const Point3 z = t::at(b, e.v1).point;
    if ((at_point(a, p) && at_point(z, q)) || (at_point(a, q) && at_point(z, p))) return t::make_handle<t::EdgeTag>(i);
  }
  return t::EdgeId{};
}

// The edges of face f's first loop, in loop order.
std::vector<t::EdgeId> loop_edges(const t::Body& b, t::FaceId f) {
  std::vector<t::EdgeId> out;
  const t::CoedgeId c0 = t::at(b, t::at(b, f).first_loop).first;
  t::CoedgeId c = c0;
  do {
    out.push_back(t::at(b, c).edge);
    c = t::at(b, c).next;
  } while (!(c == c0));
  return out;
}

t::Body block() { return ops::make_stock({100.0, 60.0, 20.0}, kTol).body; }
t::Body prism(const std::vector<Point3>& base) { return ops::make_prism(base, Vec3{0.0, 0.0, 50.0}, kTol).body; }

// What a fillet of radius r along a length takes away: the square corner less the quarter disc.
double corner(double r, double length) { return (r * r - kPi * r * r / 4.0) * length; }

struct Shape {
  std::size_t faces, edges, vertices, planes, lines, cylinders, circles;
};
Shape shape(const t::Body& b) {
  return Shape{b.faces.size(), b.edges.size(), b.vertices.size(), b.planes.size(), b.lines.size(), b.cylinders.size(), b.circles.size()};
}
bool same(const Shape& a, const Shape& b) {
  return a.faces == b.faces && a.edges == b.edges && a.vertices == b.vertices && a.planes == b.planes &&
         a.lines == b.lines && a.cylinders == b.cylinders && a.circles == b.circles;
}

// The call is refused with `want`, and the body is exactly as it was.
bool refused(t::Body b, t::EdgeId e, double radius, E want) {
  const Shape before = shape(b);
  std::vector<Point3> points;
  for (const t::Vertex& v : b.vertices) points.push_back(v.point);
  const ops::EdgeFilletBuild r = ops::add_edge_fillet(b, e, radius, kTol);
  bool unmoved = points.size() == b.vertices.size();
  for (std::size_t i = 0; unmoved && i < points.size(); ++i) unmoved = at_point(points[i], b.vertices[i].point);
  return r.error == want && same(before, shape(b)) && unmoved && valid(b) && !r.fillet.valid() &&
         !r.face_a.valid() && !r.face_b.valid();
}

}  // namespace

CAD_TEST(one_edge_of_a_block) {
  t::Body b = block();
  CAD_REQUIRE(valid(b) && b.faces.size() == 6u);
  const t::EdgeId e = edge_at(b, {0, 0, 0}, {100, 0, 0});   // between the bottom (z = 0) and the front (y = 0)
  CAD_REQUIRE(e.valid());
  const ops::EdgeFilletBuild r = ops::add_edge_fillet(b, e, 5.0, kTol);
  CAD_REQUIRE(r.error == E::none);
  CAD_CHECK(valid(b) && live_faces(b) == 7u);
  // The fillet is the new, last face: a cylinder of radius 5 about the line y = 5, z = 5, along X,
  // seen from outside.
  CAD_REQUIRE(r.fillet.valid() && r.fillet.index == 6u && r.face_a.valid() && r.face_b.valid() && !(r.face_a == r.face_b));
  const t::Face& f = t::at(b, r.fillet);
  CAD_REQUIRE(f.alive && f.surface.kind == t::SurfaceKind::cylinder && t::in_range(b, f.surface));
  CAD_CHECK(!f.reversed);
  const cad::geom::Cylinder& cyl = b.cylinders[f.surface.index];
  CAD_CHECK(near(cyl.radius, 5.0));
  CAD_CHECK(near(cyl.frame.origin.y, 5.0) && near(cyl.frame.origin.z, 5.0));
  CAD_CHECK(near(std::fabs(cyl.frame.normal.x), 1.0) && near(cyl.frame.normal.y, 0.0) && near(cyl.frame.normal.z, 0.0));
  // The two faces of the edge are still planes.
  CAD_CHECK(t::at(b, r.face_a).surface.kind == t::SurfaceKind::plane && t::at(b, r.face_b).surface.kind == t::SurfaceKind::plane);
  // Its loop: two straight edges, y = 5 in the bottom and z = 5 in the front, and two quarter
  // circles at x = 0 and x = 100.
  const std::vector<t::EdgeId> es = loop_edges(b, r.fillet);
  CAD_REQUIRE(es.size() == 4u);
  std::size_t lines = 0;
  std::size_t arcs = 0;
  for (const t::EdgeId id : es) {
    const t::Edge& x = t::at(b, id);
    const Point3 p0 = t::at(b, x.v0).point;
    const Point3 p1 = t::at(b, x.v1).point;
    if (x.curve.kind == t::CurveKind::line) {
      ++lines;
      const bool in_bottom = near(p0.y, 5.0) && near(p0.z, 0.0) && near(p1.y, 5.0) && near(p1.z, 0.0);
      const bool in_front = near(p0.y, 0.0) && near(p0.z, 5.0) && near(p1.y, 0.0) && near(p1.z, 5.0);
      CAD_CHECK(in_bottom || in_front);
      CAD_CHECK(near(std::fabs(p1.x - p0.x), 100.0));
    } else {
      CAD_REQUIRE(x.curve.kind == t::CurveKind::circle && t::in_range(b, x.curve));
      ++arcs;
      const cad::geom::Circle& ci = b.circles[x.curve.index];
      CAD_CHECK(near(ci.radius, 5.0));
      CAD_CHECK((near(ci.frame.origin.x, 0.0) || near(ci.frame.origin.x, 100.0)) && near(ci.frame.origin.y, 5.0) &&
                near(ci.frame.origin.z, 5.0));
      CAD_CHECK(near(p0.x, ci.frame.origin.x) && near(p1.x, ci.frame.origin.x));
      // A quarter turn, from t0 at v0 to t1 at v1.
      CAD_CHECK(near(x.t0, 0.0) && near(x.t1, kPi / 2.0));
      CAD_CHECK(at_point(cad::geom::point_at(ci, x.t0), p0) && at_point(cad::geom::point_at(ci, x.t1), p1));
      // The arc bulges toward the old edge: its middle is nearer to the line y = 0, z = 0 than its ends.
      const Point3 mid = cad::geom::point_at(ci, 0.5 * (x.t0 + x.t1));
      CAD_CHECK(near(mid.y, 5.0 - 5.0 * std::sqrt(0.5)) && near(mid.z, 5.0 - 5.0 * std::sqrt(0.5)));
    }
  }
  CAD_CHECK(lines == 2u && arcs == 2u);
  // No vertex is left on the old edge.
  CAD_CHECK(!edge_at(b, {0, 0, 0}, {100, 0, 0}).valid());
  // The solid: the block less the corner. A mesh has chords for arcs, so it is a little under.
  const double want = 120000.0 - corner(5.0, 100.0);
  const double got = mesh_volume(b);
  CAD_CHECK(got > want - 10.0 && got < want + 1e-6);
  CAD_CHECK(got > 120000.0 - 0.5 * 25.0 * 100.0 + 100.0);   // well over what a chamfer of 5 would leave
}

CAD_TEST(edges_one_after_the_other) {
  t::Body b = block();
  // Two opposite long edges, then an upright edge that touches neither.
  CAD_REQUIRE(ops::add_edge_fillet(b, edge_at(b, {0, 0, 0}, {100, 0, 0}), 5.0, kTol).error == E::none);
  const ops::EdgeFilletBuild r2 = ops::add_edge_fillet(b, edge_at(b, {0, 60, 20}, {100, 60, 20}), 8.0, kTol);
  CAD_REQUIRE(r2.error == E::none && r2.fillet.index == 7u);
  CAD_CHECK(valid(b) && live_faces(b) == 8u);
  CAD_CHECK(near(b.cylinders[t::at(b, r2.fillet).surface.index].radius, 8.0));
  const double want = 120000.0 - corner(5.0, 100.0) - corner(8.0, 100.0);
  const double got = mesh_volume(b);
  CAD_CHECK(got > want - 25.0 && got < want + 1e-6);
  // An upright edge of a fresh block: the axis is upright, 3 inside both side faces.
  t::Body c = block();
  const ops::EdgeFilletBuild r3 = ops::add_edge_fillet(c, edge_at(c, {100, 60, 0}, {100, 60, 20}), 3.0, kTol);
  CAD_REQUIRE(r3.error == E::none);
  const cad::geom::Cylinder& cyl = c.cylinders[t::at(c, r3.fillet).surface.index];
  CAD_CHECK(valid(c) && near(cyl.frame.origin.x, 97.0) && near(cyl.frame.origin.y, 57.0) &&
            near(std::fabs(cyl.frame.normal.z), 1.0));
  const double got3 = mesh_volume(c);
  CAD_CHECK(got3 > 120000.0 - corner(3.0, 20.0) - 2.0 && got3 < 120000.0 - corner(3.0, 20.0) + 1e-6);
  // The largest radius that leaves something of each end edge, and one just over the tolerance.
  t::Body d = block();
  CAD_CHECK(ops::add_edge_fillet(d, edge_at(d, {0, 0, 0}, {100, 0, 0}), 20.0 - 4.0 * kTol, kTol).error == E::none && valid(d));
  t::Body s = block();
  CAD_CHECK(ops::add_edge_fillet(s, edge_at(s, {0, 0, 0}, {100, 0, 0}), 3.0 * kTol, kTol).error == E::none);
}

CAD_TEST(what_is_refused) {
  const t::Body b = block();
  const t::EdgeId e = edge_at(b, {0, 0, 0}, {100, 0, 0});
  // bad_edge: no such edge; not a straight edge.
  CAD_CHECK(refused(b, t::EdgeId{}, 2.0, E::bad_edge));
  CAD_CHECK(refused(b, t::make_handle<t::EdgeTag>(12), 2.0, E::bad_edge));
  const t::Body cyl = ops::make_cylinder_solid(cad::geom::Plane{}, 0.0, 0.0, 10.0, 30.0, kTol).body;
  t::EdgeId circle{};
  t::EdgeId seam{};
  for (std::uint32_t i = 0; i < cyl.edges.size(); ++i) {
    if (cyl.edges[i].curve.kind == t::CurveKind::circle) circle = t::make_handle<t::EdgeTag>(i);
    if (cyl.edges[i].curve.kind == t::CurveKind::line) seam = t::make_handle<t::EdgeTag>(i);
  }
  CAD_REQUIRE(circle.valid() && seam.valid());
  CAD_CHECK(refused(cyl, circle, 2.0, E::bad_edge));
  CAD_CHECK(refused(cyl, circle, 0.0, E::bad_edge));    // before the radius
  // bad_radius, before the faces are looked at; then not_planes: a cylinder's seam.
  CAD_CHECK(refused(cyl, seam, 0.0, E::bad_radius));
  CAD_CHECK(refused(cyl, seam, 2.0, E::not_planes));
  for (const double r : {0.0, -2.0, kTol, 0.5 * kTol, kNan, kInf, -kInf}) CAD_CHECK(refused(b, e, r, E::bad_radius));
  // too_big: the radius must leave more than the tolerance of each end edge. The block is 20 tall.
  CAD_CHECK(refused(b, e, 20.0, E::too_big));
  CAD_CHECK(refused(b, e, 25.0, E::too_big));
  CAD_CHECK(refused(b, e, 1e9, E::too_big));

  // not_square: a right triangle (legs 40 along X and 30 along Y) swept 50 along Z. Its upright edge
  // at (40, 0) is between faces at the angle whose sine is 0.6.
  const t::Body tri = prism({{0, 0, 0}, {40, 0, 0}, {0, 30, 0}});
  CAD_REQUIRE(valid(tri));
  CAD_CHECK(refused(tri, edge_at(tri, {40, 0, 0}, {40, 0, 50}), 2.0, E::not_square));
  CAD_CHECK(refused(tri, edge_at(tri, {0, 30, 0}, {0, 30, 50}), 2.0, E::not_square));
  CAD_CHECK(refused(tri, edge_at(tri, {40, 0, 0}, {40, 0, 50}), 1e9, E::not_square));   // before too_big
  // Its upright edge at the right angle takes a fillet.
  {
    t::Body c = tri;
    const ops::EdgeFilletBuild r = ops::add_edge_fillet(c, edge_at(c, {0, 0, 0}, {0, 0, 50}), 3.0, kTol);
    CAD_REQUIRE(r.error == E::none);
    const double got = mesh_volume(c);
    CAD_CHECK(valid(c) && got > 30000.0 - corner(3.0, 50.0) - 3.0 && got < 30000.0 - corner(3.0, 50.0) + 1e-6);
  }
  // bad_corner: the bottom edge along X is between square faces (bottom and front), but its end at
  // (40, 0) is the slanted side, which is not square to the edge — the end of the fillet there would
  // not be a circle.
  CAD_CHECK(refused(tri, edge_at(tri, {0, 0, 0}, {40, 0, 0}), 3.0, E::bad_corner));
  CAD_CHECK(refused(tri, edge_at(tri, {0, 0, 50}, {40, 0, 50}), 3.0, E::bad_corner));

  // An L: 40 x 40 with a 20 x 20 corner taken out, swept 50 along Z. The inside corner is at (20, 20).
  const t::Body ell = prism({{0, 0, 0}, {40, 0, 0}, {40, 20, 0}, {20, 20, 0}, {20, 40, 0}, {0, 40, 0}});
  CAD_REQUIRE(valid(ell));
  // concave: the upright edge of the inside corner.
  const t::EdgeId inner = edge_at(ell, {20, 20, 0}, {20, 20, 50});
  CAD_REQUIRE(inner.valid());
  CAD_CHECK(refused(ell, inner, 2.0, E::concave));
  CAD_CHECK(refused(ell, inner, 1e9, E::concave));   // before too_big
  // bad_corner: a top edge that ends at the inside corner.
  const t::EdgeId top = edge_at(ell, {40, 20, 50}, {20, 20, 50});
  CAD_REQUIRE(top.valid());
  CAD_CHECK(refused(ell, top, 2.0, E::bad_corner));
  CAD_CHECK(refused(ell, top, 1e9, E::bad_corner));   // before too_big
  // The outside upright edges of the L still take a fillet.
  {
    t::Body c = ell;
    CAD_CHECK(ops::add_edge_fillet(c, edge_at(c, {0, 0, 0}, {0, 0, 50}), 2.0, kTol).error == E::none && valid(c));
  }
  // The enum values are fixed.
  CAD_CHECK(static_cast<int>(E::none) == 0 && static_cast<int>(E::bad_edge) == 1 && static_cast<int>(E::bad_radius) == 2 &&
            static_cast<int>(E::not_planes) == 3 && static_cast<int>(E::not_square) == 4 && static_cast<int>(E::concave) == 5 &&
            static_cast<int>(E::bad_corner) == 6 && static_cast<int>(E::too_big) == 7);
}
