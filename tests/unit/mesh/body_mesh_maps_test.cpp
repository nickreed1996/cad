// body_mesh_maps_test.cpp — acceptance tests for T-112: MeshBuild::tri_face and point_vertex from
// mesh_polyhedron in cad/mesh/body_mesh.hpp.
//
// - one tri_face per triangle and one point_vertex per point; the triangles of a face are contiguous,
//   faces in ascending index order, and each triangle's corners are vertices of its face;
// - point_vertex is the live vertices in index order: point i is that vertex's point, bit for bit;
// - a body with dead faces and vertices (a plate with a through hole: the cap face and the bridge
//   edge are dead) maps around the dead entities;
// - per face, the triangles' area sum equals the face's area (planar prism faces);
// - on error both maps are empty; the mesh itself is unchanged from before.
#include "cad/mesh/body_mesh.hpp"
#include "cad_test.hpp"

#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <set>
#include <vector>

#include "cad/math/vec3.hpp"
#include "cad/ops/prism.hpp"
#include "cad/ops/through_hole.hpp"
#include "cad/geom/line.hpp"
#include "cad/geom/plane.hpp"

namespace cm = cad::mesh;
namespace t = cad::topo;
using cad::math::Point3;
using cad::math::Vec3;

namespace {

const double kTol = 1e-9;

bool same(double a, double b) { return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b); }

// The vertex indices on face f's loops.
std::set<std::uint32_t> face_vertices(const t::Body& b, t::FaceId f) {
  std::set<std::uint32_t> out;
  for (t::LoopId l = t::at(b, f).first_loop; l.valid(); l = t::at(b, l).next) {
    const t::CoedgeId c0 = t::at(b, l).first;
    t::CoedgeId c = c0;
    do {
      out.insert(t::start(b, c).index);
      c = t::at(b, c).next;
    } while (c != c0);
  }
  return out;
}

// Checks the two maps against b and the mesh.
bool maps_ok(const t::Body& b, const cm::MeshBuild& mb) {
  if (mb.tri_face.size() != mb.mesh.tris.size() || mb.point_vertex.size() != mb.mesh.points.size()) return false;
  // Live vertices in index order.
  std::size_t p = 0;
  for (std::size_t k = 0; k < b.vertices.size(); ++k) {
    if (!b.vertices[k].alive) continue;
    if (p >= mb.point_vertex.size() || mb.point_vertex[p].index != k) return false;
    const Point3 q = mb.mesh.points[p];
    if (!same(q.x, b.vertices[k].point.x) || !same(q.y, b.vertices[k].point.y) || !same(q.z, b.vertices[k].point.z))
      return false;
    ++p;
  }
  if (p != mb.point_vertex.size()) return false;
  // Faces ascending, each live face present, contiguous, corners on the face.
  std::size_t i = 0;
  for (std::size_t f = 0; f < b.faces.size(); ++f) {
    if (!b.faces[f].alive) continue;
    const std::set<std::uint32_t> fv = face_vertices(b, t::FaceId{static_cast<std::uint32_t>(f)});
    const std::size_t start = i;
    while (i < mb.tri_face.size() && mb.tri_face[i].index == f) {
      for (const std::uint32_t c : mb.mesh.tris[i])
        if (fv.count(mb.point_vertex[c].index) == 0) return false;
      ++i;
    }
    if (i == start) return false;  // every live face has at least one triangle
  }
  return i == mb.tri_face.size();
}

t::Body plate() {
  const cad::ops::PrismBuild pb =
      cad::ops::make_prism({{0, 0, 0}, {10, 0, 0}, {10, 10, 0}, {0, 10, 0}}, Vec3{0, 0, 2}, kTol);
  t::Body b = pb.body;
  const std::optional<cad::ops::ThroughHole> th =
      cad::ops::add_through_hole(b, t::FaceId{0}, t::FaceId{1}, {{3, 3, 2}, {7, 3, 2}, {7, 7, 2}, {3, 7, 2}},
                                 Vec3{0, 0, -2});
  for (std::size_t f = th->first_side.index; f < th->first_side.index + 4u; ++f) {
    const t::CoedgeId c = t::at(b, b.faces[f].first_loop).first;
    const Point3 p0 = t::at(b, t::start(b, c)).point;
    const Point3 p1 = t::at(b, t::end(b, c)).point;
    const Point3 p2 = t::at(b, t::end(b, t::at(b, c).next)).point;
    b.faces[f].surface = t::add_surface(b, *cad::geom::make_plane(p0, cad::math::cross(p1 - p0, p2 - p1), p1 - p0, 0.0));
  }
  for (t::Edge& e : b.edges) {
    if (!e.alive || e.curve.kind != t::CurveKind::none) continue;
    const Point3 a = t::at(b, e.v0).point;
    const Point3 z = t::at(b, e.v1).point;
    e.curve = t::add_curve(b, *cad::geom::line_through(a, z, 0.0));
    e.t0 = 0.0;
    e.t1 = cad::math::length(z - a);
  }
  return b;
}

}  // namespace

CAD_TEST(prism_maps) {
  const cad::ops::PrismBuild pb =
      cad::ops::make_prism({{0, 0, 0}, {7, 0, 0}, {9, 4, 0}, {3, 6, 0}, {-1, 3, 0}}, Vec3{0.5, -0.25, 3}, kTol);
  CAD_REQUIRE(pb.error == cad::ops::PrismError::none);
  const cm::MeshBuild mb = cm::mesh_polyhedron(pb.body);
  CAD_REQUIRE(mb.error == cm::MeshError::none);
  CAD_CHECK(maps_ok(pb.body, mb));
  // Top and bottom (pentagons) have 3 triangles each, each side 2: 3 + 3 + 5 * 2.
  CAD_REQUIRE(mb.tri_face.size() == 16u);
  CAD_CHECK(mb.tri_face[0].index == 0u && mb.tri_face[2].index == 0u && mb.tri_face[3].index == 1u &&
            mb.tri_face[6].index == 2u && mb.tri_face[15].index == 6u);
  // Per face, the triangles' areas add up to the face's area: |fan normal| / 2 of its ring.
  for (std::uint32_t f = 0; f < 7; ++f) {
    double a = 0.0;
    for (std::size_t i = 0; i < mb.mesh.tris.size(); ++i) {
      if (mb.tri_face[i].index != f) continue;
      const Point3 p = mb.mesh.points[mb.mesh.tris[i][0]], q = mb.mesh.points[mb.mesh.tris[i][1]],
                   r = mb.mesh.points[mb.mesh.tris[i][2]];
      a += cad::math::length(cad::math::cross(q - p, r - p)) / 2.0;
    }
    std::vector<Point3> ring;
    const t::CoedgeId c0 = t::at(pb.body, t::at(pb.body, t::FaceId{f}).first_loop).first;
    t::CoedgeId c = c0;
    do {
      ring.push_back(t::at(pb.body, t::start(pb.body, c)).point);
      c = t::at(pb.body, c).next;
    } while (c != c0);
    Vec3 n{0, 0, 0};
    for (std::size_t k = 1; k + 1 < ring.size(); ++k) n = n + cad::math::cross(ring[k] - ring[0], ring[k + 1] - ring[0]);
    CAD_CHECK(std::fabs(a - cad::math::length(n) / 2.0) <= 1e-12 * (1.0 + a));
  }
}

CAD_TEST(plate_with_dead_entities) {
  const t::Body b = plate();
  const cm::MeshBuild mb = cm::mesh_polyhedron(b);
  CAD_REQUIRE(mb.error == cm::MeshError::none);
  CAD_CHECK(maps_ok(b, mb));
  // The cap face (face 6) is dead: no triangle names it.
  for (const t::FaceId f : mb.tri_face) CAD_CHECK(f.index != 6u);
}

CAD_TEST(dead_vertex_skipped) {
  // A prism with an extra dead vertex in the middle of the array: point_vertex skips it.
  cad::ops::PrismBuild pb = cad::ops::make_prism({{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}}, Vec3{0, 0, 1}, kTol);
  CAD_REQUIRE(pb.error == cad::ops::PrismError::none);
  t::Body b = pb.body;
  std::vector<t::Vertex> vs{t::Vertex{Point3{9, 9, 9}, kTol, false}};
  for (const t::Vertex& v : b.vertices) vs.push_back(v);
  b.vertices.swap(vs);
  // Shift every vertex handle by one to keep the body consistent.
  for (t::Edge& e : b.edges) {
    e.v0 = t::VertexId{e.v0.index + 1};
    e.v1 = t::VertexId{e.v1.index + 1};
  }
  const cm::MeshBuild mb = cm::mesh_polyhedron(b);
  CAD_REQUIRE(mb.error == cm::MeshError::none);
  CAD_CHECK(maps_ok(b, mb));
  CAD_CHECK(mb.point_vertex.size() == 8u && mb.point_vertex[0].index == 1u && mb.point_vertex[7].index == 8u);
}

CAD_TEST(error_leaves_maps_empty) {
  cad::ops::PrismBuild pb = cad::ops::make_prism({{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}}, Vec3{0, 0, 1}, kTol);
  CAD_REQUIRE(pb.error == cad::ops::PrismError::none);
  t::Body b = pb.body;
  b.faces[3].surface = t::SurfaceRef{};  // not a plane
  const cm::MeshBuild mb = cm::mesh_polyhedron(b);
  CAD_CHECK(mb.error == cm::MeshError::not_planar_face && mb.face.index == 3u);
  CAD_CHECK(mb.tri_face.empty() && mb.point_vertex.empty() && mb.mesh.points.empty() && mb.mesh.tris.empty());
}
