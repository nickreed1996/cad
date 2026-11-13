// boolean_points_test.cpp — acceptance tests for T-113: boolean_points in cad/ops/boolean_points.hpp.
//
// - two boxes, one through the other: the exact list of crossings (order, edge, face, point, t);
// - random convex prisms in generic position: every crossing lies on its edge and its face's plane,
//   and per edge the number of crossings has the parity point_in_mesh predicts for its two ends;
// - each degenerate case is refused with the edge and face that showed it: a vertex on a face, an edge
//   in a face's plane, an edge through an edge; a body that cannot be meshed;
// - swapping the bodies swaps `which` and nothing else about the set of crossings.
#include "cad/ops/boolean_points.hpp"
#include "cad_test.hpp"

#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "cad/mesh/body_mesh.hpp"
#include "cad/mesh/point_in_mesh.hpp"
#include "cad/ops/prism.hpp"

namespace ops = cad::ops;
namespace t = cad::topo;
using cad::math::Point3;
using cad::math::Vec3;
using E = ops::PointsError;

namespace {

const double kTol = 1e-9;

bool same(double a, double b) { return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b); }

t::Body box(double x0, double y0, double z0, double x1, double y1, double z1) {
  return ops::make_prism({{x0, y0, z0}, {x1, y0, z0}, {x1, y1, z0}, {x0, y1, z0}}, Vec3{0, 0, z1 - z0}, kTol).body;
}

std::uint64_t rng_state = 0xB0013ULL;
double urand() {
  rng_state = rng_state * 6364136223846793005ULL + 1442695040888963407ULL;
  return static_cast<double>(rng_state >> 11) * 0x1.0p-53;
}
double grid(double v) { return std::round(v * 1024.0) / 1024.0; }

// A convex prism with dyadic coordinates around (cx, cy, cz).
t::Body random_prism(double cx, double cy, double cz) {
  std::vector<Point3> base;
  const int n = 3 + static_cast<int>(urand() * 5.0);
  const double r = 1.0 + 2.0 * urand();
  for (int k = 0; k < n; ++k) {
    const double a = 6.283185307179586 * (static_cast<double>(k) + 0.6 * urand()) / static_cast<double>(n);
    base.push_back(Point3{grid(cx + r * std::cos(a)), grid(cy + r * std::sin(a)), grid(cz)});
  }
  const Vec3 h{grid(urand() - 0.5), grid(urand() - 0.5), grid(1.5 + 2.0 * urand())};
  return ops::make_prism(base, h, kTol).body;
}

}  // namespace

CAD_TEST(box_through_box) {
  const t::Body a = box(0, 0, 0, 4, 4, 4);
  const t::Body b = box(1, 1, -2, 3, 3, 6);
  const ops::PointsResult r = ops::boolean_points(a, b);
  CAD_REQUIRE(r.error == E::none);
  // A's edges miss B; each of B's four vertical edges (edges 4 .. 7, from base k up to top k) crosses
  // A's top (face 0, at z = 4, t = 0.75) and then A's bottom (face 1, at z = 0, t = 0.25), in face order.
  const double xs[4] = {1, 3, 3, 1};
  const double ys[4] = {1, 1, 3, 3};
  CAD_REQUIRE(r.crossings.size() == 8u);
  for (std::uint32_t k = 0; k < 4; ++k) {
    for (std::uint32_t f = 0; f < 2; ++f) {
      const ops::Crossing& c = r.crossings[2 * k + f];
      CAD_CHECK(c.which == 1u && c.edge.index == 4 + k && c.face.index == f);
      CAD_CHECK(same(c.point.x, xs[k]) && same(c.point.y, ys[k]) && same(c.point.z, f == 0 ? 4.0 : 0.0));
      CAD_CHECK(same(c.t, f == 0 ? 0.75 : 0.25));
    }
  }
  // Swapped: the same crossings with which = 0.
  const ops::PointsResult s = ops::boolean_points(b, a);
  CAD_REQUIRE(s.error == E::none && s.crossings.size() == 8u);
  for (std::size_t i = 0; i < 8; ++i) {
    CAD_CHECK(s.crossings[i].which == 0u && s.crossings[i].edge == r.crossings[i].edge &&
              s.crossings[i].face == r.crossings[i].face && same(s.crossings[i].t, r.crossings[i].t));
  }
  // Disjoint boxes: no crossings.
  const ops::PointsResult d = ops::boolean_points(a, box(10, 10, 10, 11, 11, 11));
  CAD_CHECK(d.error == E::none && d.crossings.empty());
}

CAD_TEST(random_prisms_parity) {
  int checked = 0;
  int with_crossings = 0;
  for (int trial = 0; trial < 150; ++trial) {
    const t::Body a = random_prism(0, 0, 0);
    const t::Body b = random_prism(grid(2.0 * urand() - 1.0), grid(2.0 * urand() - 1.0), grid(2.0 * urand() - 1.0));
    const ops::PointsResult r = ops::boolean_points(a, b);
    if (r.error != E::none) continue;  // a degenerate draw; rare with these coordinates
    ++checked;
    with_crossings += r.crossings.empty() ? 0 : 1;
    const cad::mesh::MeshBuild ma = cad::mesh::mesh_polyhedron(a), mb = cad::mesh::mesh_polyhedron(b);
    for (std::uint8_t which = 0; which < 2; ++which) {
      const t::Body& x = which == 0 ? a : b;
      const t::Body& y = which == 0 ? b : a;
      const cad::mesh::TriMesh& ym = which == 0 ? mb.mesh : ma.mesh;
      for (std::size_t ei = 0; ei < x.edges.size(); ++ei) {
        const Point3 p = t::at(x, x.edges[ei].v0).point, q = t::at(x, x.edges[ei].v1).point;
        int count = 0;
        for (const ops::Crossing& c : r.crossings) {
          if (c.which != which || c.edge.index != ei) continue;
          ++count;
          CAD_CHECK(c.t > 0.0 && c.t < 1.0);
          const Point3 on = p + (q - p) * c.t;
          CAD_CHECK(cad::math::distance(on, c.point) <= 1e-12);
          const cad::geom::Plane& pl = y.planes[t::at(y, c.face).surface.index];
          CAD_CHECK(std::fabs(cad::geom::signed_distance(pl, c.point)) <= 1e-9);
        }
        const cad::mesh::MeshSide sp = cad::mesh::point_in_mesh(ym, p), sq = cad::mesh::point_in_mesh(ym, q);
        CAD_REQUIRE(sp != cad::mesh::MeshSide::on && sq != cad::mesh::MeshSide::on);
        CAD_CHECK((count % 2 == 1) == (sp != sq));
      }
    }
  }
  CAD_CHECK(checked >= 140 && with_crossings >= 60);
}

CAD_TEST(degenerate_cases) {
  const t::Body a = box(0, 0, 0, 4, 4, 4);
  // A pyramid-like prism whose bottom vertex... a vertex of B exactly on A's top face: B is a box
  // standing on one corner? Use a prism over a triangle whose base vertex (2, 2, 4) touches A's top.
  {
    const t::Body b = ops::make_prism({{2, 2, 4}, {3, 2, 5}, {2, 3, 5}}, Vec3{0, 0, 2}, kTol).body;
    const ops::PointsResult r = ops::boolean_points(a, b);
    CAD_CHECK(r.error == E::vertex_on_face && r.which == 1u && r.face.index == 0u && r.crossings.empty());
    const t::Edge& e = b.edges[r.edge.index];
    CAD_CHECK(e.v0.index == 0u || e.v1.index == 0u);
  }
  // B standing on A's top face: B's bottom edges lie in A's top plane, inside A's top face.
  {
    const ops::PointsResult r = ops::boolean_points(a, box(1, 1, 4, 3, 3, 6));
    CAD_CHECK(r.error == E::edge_in_plane && r.crossings.empty());
  }
  // An edge of B through the middle of A's top front edge (y = 0, z = 4).
  {
    const t::Body b = ops::make_prism({{2, -2, 2}, {1.5, -3, 2}, {2.5, -3, 2}}, Vec3{0, 4, 4}, kTol).body;
    const ops::PointsResult r = ops::boolean_points(a, b);
    CAD_CHECK(r.error == E::edge_meets_edge && r.crossings.empty());
  }
  // An edge of A (the top front edge, y = 0, z = 4) through a vertex of B, (2, 0, 4); B's faces at that
  // vertex do not contain the edge, so the edge crosses them exactly at their corner.
  {
    const t::Body b = ops::make_prism({{2, 0, 4}, {1.5, -1, 3.5}, {2.5, -1, 3}}, Vec3{0, -1, 1}, kTol).body;
    const ops::PointsResult r = ops::boolean_points(a, b);
    CAD_CHECK(r.error == E::edge_meets_edge && r.which == 0u && r.crossings.empty());
    const t::Edge& e = a.edges[r.edge.index];
    CAD_CHECK(same(t::at(a, e.v0).point.y, 0.0) && same(t::at(a, e.v0).point.z, 4.0) &&
              same(t::at(a, e.v1).point.y, 0.0) && same(t::at(a, e.v1).point.z, 4.0));
  }
  // A body with a face that is not a plane cannot be meshed.
  {
    t::Body b = box(1, 1, -2, 3, 3, 6);
    b.faces[2].surface = t::SurfaceRef{};
    const ops::PointsResult r = ops::boolean_points(a, b);
    CAD_CHECK(r.error == E::mesh_failed && r.which == 1u && r.face.index == 2u);
    const ops::PointsResult s = ops::boolean_points(b, a);
    CAD_CHECK(s.error == E::mesh_failed && s.which == 0u && s.face.index == 2u);
  }
}
