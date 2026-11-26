// edge_chamfer_test.cpp — acceptance tests for T-321: add_edge_chamfer in cad/ops/edge_chamfer.hpp
// (D-027) — an equal-setback chamfer on a straight edge between two plane faces.
//
// - one edge of a block: a new four-sided plane face, the two neighbours trimmed, a valid body with
//   the exact volume; what the result names;
// - the four parallel edges of a block one after the other; an edge that ends on an earlier chamfer;
// - a prism whose side faces are not square to each other: the setback is measured in each face,
//   square to the edge, and slides along a slanted end edge;
// - the checks in order, each leaving the body as it was.
#include "cad/ops/edge_chamfer.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <vector>

#include "cad/geom/line.hpp"
#include "cad/geom/plane.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/ops/cylinder_solid.hpp"
#include "cad/ops/extrude_slot.hpp"
#include "cad/ops/prism.hpp"
#include "cad/ops/stock.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/build.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"
#include "cad/topo/volume.hpp"

namespace t = cad::topo;
namespace ops = cad::ops;
using cad::math::Point3;
using cad::math::Vec3;
using E = ops::EdgeChamferError;

namespace {

const double kTol = 1e-6;
const double kInf = std::numeric_limits<double>::infinity();
const double kNan = std::numeric_limits<double>::quiet_NaN();

bool near(double a, double b, double tol = 1e-9) { return std::fabs(a - b) <= tol; }
bool at_point(Point3 p, Point3 q) { return near(p.x, q.x) && near(p.y, q.y) && near(p.z, q.z); }
bool valid(const t::Body& b) { return t::check_topology(b).empty() && t::check_geometry(b).empty(); }

double volume(const t::Body& b) {
  const std::optional<double> v = t::polyhedron_volume(b);
  return v ? *v : -1.0;
}

std::size_t live_faces(const t::Body& b) {
  std::size_t n = 0;
  for (const t::Face& f : b.faces) n += f.alive ? 1u : 0u;
  return n;
}
std::size_t live_edges(const t::Body& b) {
  std::size_t n = 0;
  for (const t::Edge& e : b.edges) n += e.alive ? 1u : 0u;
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

// The corner points of face f's first loop, in loop order.
std::vector<Point3> corners(const t::Body& b, t::FaceId f) {
  std::vector<Point3> out;
  const t::CoedgeId c0 = t::at(b, t::at(b, f).first_loop).first;
  t::CoedgeId c = c0;
  do {
    const t::Coedge& co = t::at(b, c);
    const t::Edge& e = t::at(b, co.edge);
    out.push_back(t::at(b, co.reversed ? e.v1 : e.v0).point);
    c = co.next;
  } while (!(c == c0));
  return out;
}

bool has_corner(const std::vector<Point3>& ps, Point3 p) {
  for (const Point3 q : ps)
    if (at_point(p, q)) return true;
  return false;
}

// The two faces of edge e.
bool borders(const t::Body& b, t::EdgeId e, t::FaceId f, t::FaceId g) {
  const t::CoedgeId c1 = t::at(b, e).coedge;
  const t::FaceId x = t::at(b, t::at(b, c1).loop).face;
  const t::FaceId y = t::at(b, t::at(b, t::at(b, c1).partner).loop).face;
  return (x == f && y == g) || (x == g && y == f);
}

// The outward normal of plane face f.
Vec3 outward(const t::Body& b, t::FaceId f) {
  const Vec3 n = b.planes[t::at(b, f).surface.index].normal;
  return t::at(b, f).reversed ? -n : n;
}

t::Body block() { return ops::make_stock({100.0, 60.0, 20.0}, kTol).body; }

// A prism 50 tall over the polygon `base` (points in the plane z = 0, anticlockwise seen from +Z).
t::Body prism(const std::vector<Point3>& base) { return ops::make_prism(base, Vec3{0.0, 0.0, 50.0}, kTol).body; }

// Nothing of the body moved: the same counts, the same volume, still valid.
struct Shape {
  std::size_t faces, edges, vertices, planes, lines;
  double volume;
};
Shape shape(const t::Body& b) { return Shape{b.faces.size(), b.edges.size(), b.vertices.size(), b.planes.size(), b.lines.size(), volume(b)}; }
bool same(const Shape& a, const Shape& b) {
  return a.faces == b.faces && a.edges == b.edges && a.vertices == b.vertices && a.planes == b.planes && a.lines == b.lines &&
         a.volume == b.volume;
}

// A square pyramid: base 10 x 10 in z = 0, apex at (5, 5, 10) where four edges meet. Planes through
// each face's first three corners (the rings run anticlockwise seen from outside), a line on each edge.
t::Body pyramid() {
  const std::vector<Point3> pts{{0, 0, 0}, {10, 0, 0}, {10, 10, 0}, {0, 10, 0}, {5, 5, 10}};
  const std::vector<t::FaceRings> faces{{{{0, 3, 2, 1}}}, {{{0, 1, 4}}}, {{{1, 2, 4}}}, {{{2, 3, 4}}}, {{{3, 0, 4}}}};
  t::Body b = t::build_body(pts, faces, kTol).body;
  for (std::uint32_t f = 0; f < b.faces.size(); ++f) {
    const std::vector<Point3> c = corners(b, t::make_handle<t::FaceTag>(f));
    const Vec3 x = c[1] - c[0];
    b.faces[f].surface = t::add_surface(b, *cad::geom::make_plane(c[0], cad::math::cross(x, c[2] - c[1]), x, 0.0));
  }
  for (t::Edge& e : b.edges) {
    const Point3 p0 = b.vertices[e.v0.index].point;
    const Point3 p1 = b.vertices[e.v1.index].point;
    e.curve = t::add_curve(b, *cad::geom::line_through(p0, p1, 0.0));
    e.t0 = 0.0;
    e.t1 = cad::math::length(p1 - p0);
  }
  return b;
}

bool refused(t::Body b, t::EdgeId e, double size, E want) {
  const Shape before = shape(b);
  const ops::EdgeChamferBuild r = ops::add_edge_chamfer(b, e, size, kTol);
  return r.error == want && same(before, shape(b)) && valid(b) && !r.chamfer.valid() && !r.edge.valid();
}

}  // namespace

CAD_TEST(one_edge_of_a_block) {
  t::Body b = block();
  CAD_REQUIRE(valid(b) && near(volume(b), 120000.0, 1e-6));
  const t::EdgeId e = edge_at(b, {0, 0, 0}, {100, 0, 0});
  CAD_REQUIRE(e.valid());
  const t::FaceId first = t::at(b, t::at(b, t::at(b, e).coedge).loop).face;
  const t::FaceId second = t::at(b, t::at(b, t::at(b, t::at(b, e).coedge).partner).loop).face;
  const ops::EdgeChamferBuild r = ops::add_edge_chamfer(b, e, 2.0, kTol);
  CAD_REQUIRE(r.error == E::none);
  CAD_CHECK(valid(b));
  CAD_CHECK(near(volume(b), 120000.0 - 0.5 * 2.0 * 2.0 * 100.0, 1e-6));
  CAD_CHECK(live_faces(b) == 7u && live_edges(b) == 15u && b.vertices.size() == 10u);
  // The new face is the last one; A is the face of the edge's own coedge, B the partner's.
  CAD_CHECK(r.chamfer.index == 6u && r.face_a == first && r.face_b == second);
  // Its plane: outward, between the two old normals, not reversed.
  CAD_CHECK(!t::at(b, r.chamfer).reversed && t::at(b, r.chamfer).surface.kind == t::SurfaceKind::plane);
  const Vec3 n = outward(b, r.chamfer);
  const double h = std::sqrt(0.5);
  CAD_CHECK(near(n.x, 0.0) && near(n.y, -h) && near(n.z, -h));
  // Its four corners.
  const std::vector<Point3> q = corners(b, r.chamfer);
  CAD_REQUIRE(q.size() == 4u);
  CAD_CHECK(has_corner(q, {0, 2, 0}) && has_corner(q, {100, 2, 0}) && has_corner(q, {0, 0, 2}) && has_corner(q, {100, 0, 2}));
  // The edge given is still there, between A and the chamfer; the new one is between the chamfer and B.
  CAD_CHECK(t::at(b, e).alive && borders(b, e, r.face_a, r.chamfer) && borders(b, r.edge, r.face_b, r.chamfer));
  CAD_CHECK(!(r.edge == e));
  // The old corner is gone from every face: the end faces have five corners now.
  CAD_CHECK(!edge_at(b, {0, 0, 0}, {100, 0, 0}).valid());
  std::size_t five = 0;
  for (std::uint32_t f = 0; f < 6; ++f) {
    const std::vector<Point3> c = corners(b, t::make_handle<t::FaceTag>(f));
    CAD_CHECK(!has_corner(c, {0, 0, 0}) && !has_corner(c, {100, 0, 0}));
    five += c.size() == 5u ? 1u : 0u;
  }
  CAD_CHECK(five == 2u);
  // The plane's frame: its origin is the corner of A at the start of the edge's coedge, x along the edge.
  const cad::geom::Plane& pl = b.planes[t::at(b, r.chamfer).surface.index];
  CAD_CHECK(has_corner(corners(b, r.face_a), pl.origin) && has_corner(q, pl.origin));
  CAD_CHECK(near(std::fabs(pl.x_dir.x), 1.0) && near(pl.x_dir.y, 0.0) && near(pl.x_dir.z, 0.0));
}

CAD_TEST(edges_of_a_block_one_after_the_other) {
  t::Body b = block();
  double v = 120000.0;
  const Point3 ends[4][2] = {{{0, 0, 0}, {100, 0, 0}}, {{0, 60, 0}, {100, 60, 0}}, {{0, 0, 20}, {100, 0, 20}}, {{0, 60, 20}, {100, 60, 20}}};
  for (std::size_t i = 0; i < 4; ++i) {
    const t::EdgeId e = edge_at(b, ends[i][0], ends[i][1]);
    CAD_REQUIRE(e.valid());
    const ops::EdgeChamferBuild r = ops::add_edge_chamfer(b, e, 2.0, kTol);
    CAD_REQUIRE(r.error == E::none);
    v -= 200.0;
    CAD_CHECK(valid(b) && near(volume(b), v, 1e-6) && live_faces(b) == 7u + i && r.chamfer.index == 6u + i);
  }
  // An edge whose ends are on two of those chamfers: the bottom's edge along Y at x = 100 now runs
  // from y = 2 to y = 58. Its end edges in the side face are the chamfers' slanted ends, 2 * sqrt(2)
  // long: a setback of 2 would use them up, 1 fits and slides sqrt(2) along them.
  const t::EdgeId y = edge_at(b, {100, 2, 0}, {100, 58, 0});
  CAD_REQUIRE(y.valid());
  CAD_CHECK(refused(b, y, 2.0, E::too_big));
  const ops::EdgeChamferBuild r = ops::add_edge_chamfer(b, y, 1.0, kTol);
  CAD_REQUIRE(r.error == E::none);
  CAD_CHECK(valid(b) && live_faces(b) == 11u);
  // The corner cut off: the triangle u + z < 1 swept along Y, less the two chamfers' ends:
  // 2 * integral over z in [0, 1] of (1 - z) * (28 + z) = 2 * (28 - 14 + 1/2 - 1/3).
  CAD_CHECK(near(volume(b), v - 2.0 * (14.0 + 0.5 - 1.0 / 3.0), 1e-6));
  const std::vector<Point3> q = corners(b, r.chamfer);
  CAD_REQUIRE(q.size() == 4u);
  CAD_CHECK(has_corner(q, {99, 2, 0}) && has_corner(q, {99, 58, 0}) && has_corner(q, {100, 1, 1}) && has_corner(q, {100, 59, 1}));
}

CAD_TEST(faces_not_square_to_each_other) {
  // A right triangle (legs 40 along X and 30 along Y) swept 50 along Z.
  const std::vector<Point3> tri{{0, 0, 0}, {40, 0, 0}, {0, 30, 0}};
  {  // the upright edge at the right angle
    t::Body b = prism(tri);
    CAD_REQUIRE(valid(b) && near(volume(b), 30000.0, 1e-6));
    const ops::EdgeChamferBuild r = ops::add_edge_chamfer(b, edge_at(b, {0, 0, 0}, {0, 0, 50}), 3.0, kTol);
    CAD_REQUIRE(r.error == E::none);
    CAD_CHECK(valid(b) && near(volume(b), 30000.0 - 0.5 * 9.0 * 50.0, 1e-6) && live_faces(b) == 6u);
  }
  {  // the upright edge at the sharp corner (40, 0): the faces meet at the angle whose sine is 0.6
    t::Body b = prism(tri);
    const ops::EdgeChamferBuild r = ops::add_edge_chamfer(b, edge_at(b, {40, 0, 0}, {40, 0, 50}), 2.0, kTol);
    CAD_REQUIRE(r.error == E::none);
    // The setback is 2 in each face: the triangle cut off has two sides of 2 at that angle.
    CAD_CHECK(valid(b) && near(volume(b), 30000.0 - 0.5 * 4.0 * 0.6 * 50.0, 1e-6));
    const std::vector<Point3> q = corners(b, r.chamfer);
    CAD_REQUIRE(q.size() == 4u);
    CAD_CHECK(has_corner(q, {38, 0, 0}) && has_corner(q, {38, 0, 50}) && has_corner(q, {38.4, 1.2, 0}) && has_corner(q, {38.4, 1.2, 50}));
    // The normal is the unit vector along the sum of the two faces' normals: (0, -1, 0) + (0.6, 0.8, 0).
    const Vec3 n = outward(b, r.chamfer);
    const double len = std::sqrt(0.36 + 0.04);
    CAD_CHECK(near(n.x, 0.6 / len) && near(n.y, -0.2 / len) && near(n.z, 0.0));
  }
  {  // the bottom edge along X: in the bottom face its end at (40, 0) is the slanted side
    t::Body b = prism(tri);
    const ops::EdgeChamferBuild r = ops::add_edge_chamfer(b, edge_at(b, {0, 0, 0}, {40, 0, 0}), 3.0, kTol);
    CAD_REQUIRE(r.error == E::none);
    CAD_CHECK(valid(b));
    // The strip y + z < 3 under a width that shrinks with y: 20 s^2 - 2 s^3 / 9 at s = 3.
    CAD_CHECK(near(volume(b), 30000.0 - (180.0 - 6.0), 1e-6));
    const std::vector<Point3> q = corners(b, r.chamfer);
    CAD_REQUIRE(q.size() == 4u);
    // 3 square to the edge is 5 along the slanted side (sine 0.6): the corner slides to (36, 3, 0).
    CAD_CHECK(has_corner(q, {0, 3, 0}) && has_corner(q, {36, 3, 0}) && has_corner(q, {0, 0, 3}) && has_corner(q, {40, 0, 3}));
  }
}

CAD_TEST(what_is_refused) {
  const t::Body b = block();
  const t::EdgeId e = edge_at(b, {0, 0, 0}, {100, 0, 0});
  // bad_edge: no such edge; not a straight edge.
  CAD_CHECK(refused(b, t::EdgeId{}, 2.0, E::bad_edge));
  CAD_CHECK(refused(b, t::make_handle<t::EdgeTag>(12), 2.0, E::bad_edge));
  const t::Body cyl = ops::make_cylinder_solid(cad::geom::Plane{}, 0.0, 0.0, 10.0, 30.0, kTol).body;
  CAD_REQUIRE(valid(cyl));
  t::EdgeId circle{};
  t::EdgeId seam{};
  for (std::uint32_t i = 0; i < cyl.edges.size(); ++i) {
    if (cyl.edges[i].curve.kind == t::CurveKind::circle) circle = t::make_handle<t::EdgeTag>(i);
    if (cyl.edges[i].curve.kind == t::CurveKind::line) seam = t::make_handle<t::EdgeTag>(i);
  }
  CAD_REQUIRE(circle.valid() && seam.valid());
  {
    t::Body c = cyl;
    CAD_CHECK(ops::add_edge_chamfer(c, circle, 2.0, kTol).error == E::bad_edge);
    CAD_CHECK(ops::add_edge_chamfer(c, circle, 0.0, kTol).error == E::bad_edge);   // before the size
    // bad_size, before the faces are looked at
    CAD_CHECK(ops::add_edge_chamfer(c, seam, 0.0, kTol).error == E::bad_size);
    // not_planes: the seam of a cylinder is a straight edge with the cylinder on both sides
    CAD_CHECK(ops::add_edge_chamfer(c, seam, 2.0, kTol).error == E::not_planes);
    CAD_CHECK(c.faces.size() == cyl.faces.size() && c.edges.size() == cyl.edges.size() && valid(c));
  }
  // bad_size: not finite, or not greater than the tolerance.
  for (const double s : {0.0, -2.0, kTol, 0.5 * kTol, kNan, kInf, -kInf}) CAD_CHECK(refused(b, e, s, E::bad_size));
  // too_big: the setback must leave more than the tolerance of each end edge. The block is 20 tall.
  CAD_CHECK(refused(b, e, 20.0, E::too_big));
  CAD_CHECK(refused(b, e, 25.0, E::too_big));
  CAD_CHECK(refused(b, e, 20.0 - 0.5 * kTol, E::too_big));
  CAD_CHECK(refused(b, e, 1e9, E::too_big));
  {
    t::Body c = b;
    CAD_CHECK(ops::add_edge_chamfer(c, e, 20.0 - 4.0 * kTol, kTol).error == E::none && valid(c));
  }
  {
    t::Body c = b;
    CAD_CHECK(ops::add_edge_chamfer(c, e, 19.5, kTol).error == E::none && valid(c) &&
              near(volume(c), 120000.0 - 0.5 * 19.5 * 19.5 * 100.0, 1e-6));
  }
  {  // the smallest size taken is just over the tolerance
    t::Body c = b;
    CAD_CHECK(ops::add_edge_chamfer(c, e, 3.0 * kTol, kTol).error == E::none);
  }

  // An L: 40 x 40 with a 20 x 20 corner taken out, swept 50 along Z. The inside corner is at (20, 20).
  const t::Body ell = prism({{0, 0, 0}, {40, 0, 0}, {40, 20, 0}, {20, 20, 0}, {20, 40, 0}, {0, 40, 0}});
  CAD_REQUIRE(valid(ell) && near(volume(ell), 60000.0, 1e-6));
  // concave: the upright edge of the inside corner.
  const t::EdgeId inner = edge_at(ell, {20, 20, 0}, {20, 20, 50});
  CAD_REQUIRE(inner.valid());
  CAD_CHECK(refused(ell, inner, 2.0, E::concave));
  CAD_CHECK(refused(ell, inner, 1e9, E::concave));   // before too_big
  // bad_corner: a top edge that ends at the inside corner — there the top face turns away from the
  // edge, so no point of the next edge is `size` inside it.
  const t::EdgeId top = edge_at(ell, {40, 20, 50}, {20, 20, 50});
  CAD_REQUIRE(top.valid());
  CAD_CHECK(refused(ell, top, 2.0, E::bad_corner));
  CAD_CHECK(refused(ell, top, 1e9, E::bad_corner));   // before too_big
  CAD_CHECK(refused(ell, edge_at(ell, {20, 20, 0}, {20, 40, 0}), 2.0, E::bad_corner));
  // The outside edges of the L still take a chamfer.
  {
    t::Body c = ell;
    const ops::EdgeChamferBuild r = ops::add_edge_chamfer(c, edge_at(c, {0, 0, 0}, {0, 0, 50}), 2.0, kTol);
    CAD_CHECK(r.error == E::none && valid(c) && near(volume(c), 60000.0 - 100.0, 1e-6));
    const ops::EdgeChamferBuild r2 = ops::add_edge_chamfer(c, edge_at(c, {0, 40, 50}, {20, 40, 50}), 2.0, kTol);
    CAD_CHECK(r2.error == E::none && valid(c) && near(volume(c), 60000.0 - 100.0 - 40.0, 1e-6));
  }
  // A slot-shaped solid (40 x 20, 10 tall, along X): flat sides at y = -10 and 10 from x = -10 to 10,
  // a half cylinder at each end.
  const t::Body slot = ops::extrude_slot({0.0, 0.0}, {40.0, 20.0}, 2, 0.0, 10.0, kTol).body;
  CAD_REQUIRE(valid(slot));
  {
    // bad_edge: an arc with two different ends is still not a straight edge.
    t::EdgeId arc{};
    for (std::uint32_t i = 0; i < slot.edges.size(); ++i) {
      const t::Edge& x = slot.edges[i];
      if (x.curve.kind == t::CurveKind::circle && !(x.v0 == x.v1)) arc = t::make_handle<t::EdgeTag>(i);
    }
    CAD_REQUIRE(arc.valid());
    t::Body c = slot;
    CAD_CHECK(ops::add_edge_chamfer(c, arc, 1.0, kTol).error == E::bad_edge);
    // not_planes: the upright edge where a flat side meets a round end.
    const t::EdgeId join = edge_at(slot, {10, 10, 0}, {10, 10, 10});
    CAD_REQUIRE(join.valid());
    CAD_CHECK(ops::add_edge_chamfer(c, join, 1.0, kTol).error == E::not_planes);
    // bad_corner: the top edge of a flat side is between two planes, but the top face's next edge
    // at each end is an arc.
    const t::EdgeId side = edge_at(slot, {-10, 10, 10}, {10, 10, 10});
    CAD_REQUIRE(side.valid());
    CAD_CHECK(ops::add_edge_chamfer(c, side, 1.0, kTol).error == E::bad_corner);
    CAD_CHECK(c.faces.size() == slot.faces.size() && c.edges.size() == slot.edges.size() &&
              c.vertices.size() == slot.vertices.size() && valid(c));
  }
  {  // bad_edge: an edge that is not alive
    t::Body c = b;
    c.edges[e.index].alive = false;
    CAD_CHECK(ops::add_edge_chamfer(c, e, 2.0, kTol).error == E::bad_edge && c.faces.size() == 6u);
  }
  {  // bad_corner: four edges meet at a pyramid's apex; an edge of its base has two plain corners
    const t::Body pyr = pyramid();
    CAD_REQUIRE(valid(pyr) && near(volume(pyr), 1000.0 / 3.0, 1e-6));
    CAD_CHECK(refused(pyr, edge_at(pyr, {0, 0, 0}, {5, 5, 10}), 1.0, E::bad_corner));
    CAD_CHECK(refused(pyr, edge_at(pyr, {10, 10, 0}, {5, 5, 10}), 1.0, E::bad_corner));
    t::Body c = pyr;
    const ops::EdgeChamferBuild r = ops::add_edge_chamfer(c, edge_at(c, {0, 0, 0}, {10, 0, 0}), 1.0, kTol);
    CAD_CHECK(r.error == E::none && valid(c) && live_faces(c) == 6u && volume(c) < 1000.0 / 3.0 - 1.0);
  }
  // The values are fixed.
  CAD_CHECK(static_cast<int>(E::none) == 0 && static_cast<int>(E::bad_edge) == 1 && static_cast<int>(E::bad_size) == 2 &&
            static_cast<int>(E::not_planes) == 3 && static_cast<int>(E::concave) == 4 && static_cast<int>(E::bad_corner) == 5 &&
            static_cast<int>(E::too_big) == 6);
}
