// body_mesh_test.cpp — acceptance tests for T-081: cad::mesh::mesh_polyhedron in
// cad/mesh/body_mesh.hpp, the triangle mesh of a body with planar one-loop faces.
//
// - the tetrahedron and cube fixtures: exactly the triangles the fixed rule gives (faces ascending,
//   each ring from its loop's first coedge, ear_clip's order);
// - make_prism bodies, convex and star-shaped, straight and slanted: closed and consistently
//   oriented (every directed edge once, its reverse once), the expected counts, and the mesh volume
//   equal to polyhedron_volume;
// - a face made reversed (plane normal and y direction negated, reversed = true) gives the same mesh;
// - dead vertices are left out of points and live unused ones kept, in index order; dead faces are
//   skipped;
// - the errors, with the failing face, in face order: not_planar_face, face_with_holes,
//   ear_clip_failed.
#include "cad/mesh/body_mesh.hpp"
#include "cad/mesh/ear_clip.hpp"
#include "cad/ops/prism.hpp"
#include "cad/topo/euler.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"
#include "cad/topo/volume.hpp"
#include "cad_test.hpp"
#include "../topo/polyhedron_fixture.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <map>
#include <numbers>
#include <optional>
#include <random>
#include <utility>
#include <vector>

namespace t = cad::topo;
namespace m = cad::mesh;
using cad::math::Point3;
using cad::math::Vec3;
using Tri = std::array<std::uint32_t, 3>;

namespace {

const double kTol = 1e-7;

// The triangles the rule gives when every vertex is live and its own slot (vertex k is point k):
// for each live face ascending, the ring from first, ear_clip of the projected points.
std::vector<Tri> expected(const t::Body& b) {
  std::vector<Tri> out;
  for (std::uint32_t i = 0; i < b.faces.size(); ++i) {
    const t::Face& f = b.faces[i];
    if (!f.alive) continue;
    const cad::geom::Plane& pl = b.planes[f.surface.index];
    std::vector<std::uint32_t> ring;
    std::vector<cad::math::Point2> uv;
    const t::CoedgeId c0 = t::at(b, f.first_loop).first;
    t::CoedgeId c = c0;
    do {
      const t::VertexId v = t::start(b, c);
      ring.push_back(v.index);
      const auto q = cad::geom::project(pl, t::at(b, v).point);
      uv.push_back(cad::math::Point2{q[0], f.reversed ? -q[1] : q[1]});
      c = t::at(b, c).next;
    } while (c != c0);
    const std::optional<std::vector<m::TriIndex>> tris = m::ear_clip(uv);  // named: *temporary would dangle
    if (!tris) return {};
    for (const m::TriIndex& x : *tris) out.push_back(Tri{ring[x.a], ring[x.b], ring[x.c]});
  }
  return out;
}

// Every directed edge of the triangles exactly once and its reverse exactly once.
bool closed_oriented(const m::TriMesh& mesh) {
  std::map<std::pair<std::uint32_t, std::uint32_t>, int> d;
  for (const Tri& x : mesh.tris) {
    for (int k = 0; k < 3; ++k) {
      if (x[static_cast<std::size_t>(k)] >= mesh.points.size()) return false;
      ++d[{x[static_cast<std::size_t>(k)], x[static_cast<std::size_t>((k + 1) % 3)]}];
    }
  }
  for (const auto& [e, n] : d)
    if (n != 1 || !d.count({e.second, e.first}) || d.at({e.second, e.first}) != 1) return false;
  return !mesh.tris.empty();
}

double mesh_volume(const m::TriMesh& mesh) {
  const Point3 r = mesh.points[0];
  double s = 0.0;
  for (const Tri& x : mesh.tris)
    s += cad::math::dot(mesh.points[x[0]] - r, cad::math::cross(mesh.points[x[1]] - r, mesh.points[x[2]] - r));
  return s / 6.0;
}

}  // namespace

CAD_TEST(fixtures_exact) {
  for (const t::Body& b : {topo_test::tetrahedron(kTol), topo_test::cube(kTol)}) {
    const m::MeshBuild r = m::mesh_polyhedron(b);
    CAD_REQUIRE(r.error == m::MeshError::none);
    CAD_CHECK(!r.face.valid());
    CAD_CHECK(r.mesh.points.size() == b.vertices.size());
    for (std::size_t k = 0; k < b.vertices.size(); ++k) {
      CAD_CHECK_EXACT(r.mesh.points[k].x, b.vertices[k].point.x);
      CAD_CHECK_EXACT(r.mesh.points[k].y, b.vertices[k].point.y);
      CAD_CHECK_EXACT(r.mesh.points[k].z, b.vertices[k].point.z);
    }
    CAD_CHECK(r.mesh.tris == expected(b));
    CAD_CHECK(closed_oriented(r.mesh));
    CAD_CHECK(std::fabs(mesh_volume(r.mesh) - *t::polyhedron_volume(b)) <= 1e-15);
  }
  CAD_CHECK(m::mesh_polyhedron(topo_test::cube(kTol)).mesh.tris.size() == 12);
}

CAD_TEST(prisms) {
  std::mt19937 g(8101);
  std::uniform_real_distribution<double> u(0.0, 1.0);
  for (int trial = 0; trial < 60; ++trial) {
    const std::size_t n = 3 + static_cast<std::size_t>(trial % 20);
    const bool star = trial % 2 == 1 && n % 2 == 0;
    const Vec3 nz = *cad::math::normalized(Vec3{u(g) - 0.5, u(g) - 0.5, u(g) + 0.2}, 0.0);
    const Vec3 x = *cad::math::normalized(cad::math::cross(nz, Vec3{1, 0, 0}), 0.0);
    const Vec3 y = cad::math::cross(nz, x);
    const Point3 c{100 * u(g), -100 * u(g), 50 * u(g)};
    std::vector<Point3> base;
    for (std::size_t k = 0; k < n; ++k) {
      const double a = 2.0 * std::numbers::pi * static_cast<double>(k) / static_cast<double>(n);
      const double rr = star ? (k % 2 == 0 ? 4.0 : 1.5) : 3.0;
      base.push_back(c + x * (rr * std::cos(a)) + y * (rr * std::sin(a)));
    }
    const Vec3 h = nz * (0.5 + 4 * u(g)) + x * (u(g) - 0.5) + y * (u(g) - 0.5);
    const cad::ops::PrismBuild p = cad::ops::make_prism(base, h, kTol);
    CAD_REQUIRE(p.error == cad::ops::PrismError::none);
    const m::MeshBuild r = m::mesh_polyhedron(p.body);
    CAD_REQUIRE(r.error == m::MeshError::none);
    CAD_CHECK(r.mesh.points.size() == 2 * n);
    CAD_CHECK(r.mesh.tris.size() == 4 * n - 4);
    CAD_CHECK(r.mesh.tris == expected(p.body));
    CAD_CHECK(closed_oriented(r.mesh));
    const double v = *t::polyhedron_volume(p.body);
    CAD_CHECK(std::fabs(mesh_volume(r.mesh) - v) <= 1e-11 * v);
  }
}

CAD_TEST(reversed_face) {
  // Each face of the cube in turn on a plane facing the other way (normal and y direction negated),
  // with the face reversed: the same outward normal, the same mesh.
  const t::Body cube = topo_test::cube(kTol);
  for (std::uint32_t fi = 0; fi < 6; ++fi) {
    t::Body b = cube;
    t::Face& f = t::at(b, t::FaceId{fi});
    cad::geom::Plane& pl = b.planes[f.surface.index];
    pl.normal = pl.normal * -1.0;
    pl.y_dir = pl.y_dir * -1.0;
    f.reversed = true;
    CAD_REQUIRE(t::check_topology(b).empty() && t::check_geometry(b).empty());
    const m::MeshBuild r = m::mesh_polyhedron(b);
    CAD_REQUIRE(r.error == m::MeshError::none);
    CAD_CHECK(r.mesh.tris == m::mesh_polyhedron(cube).mesh.tris);
    CAD_CHECK(closed_oriented(r.mesh));
  }
}

CAD_TEST(dead_and_unused) {
  // Vertex 0 is an extra point no face uses; the cube's corners are vertices 1 .. 8.
  std::vector<Point3> pts{{5, 5, 5}, {0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}, {0, 0, 1}, {1, 0, 1}, {1, 1, 1}, {0, 1, 1}};
  const std::vector<std::vector<int>> faces{{1, 4, 3, 2}, {5, 6, 7, 8}, {1, 2, 6, 5}, {2, 3, 7, 6}, {3, 4, 8, 7}, {4, 1, 5, 8}};
  const t::Body live = topo_test::build_polyhedron(pts, faces, kTol);
  t::Body dead = live;
  t::at(dead, t::VertexId{0}).alive = false;
  const m::MeshBuild a = m::mesh_polyhedron(live);
  const m::MeshBuild d = m::mesh_polyhedron(dead);
  CAD_REQUIRE(a.error == m::MeshError::none && d.error == m::MeshError::none);
  CAD_CHECK(a.mesh.points.size() == 9 && d.mesh.points.size() == 8);
  CAD_CHECK_EXACT(a.mesh.points[0].x, 5.0);
  CAD_CHECK_EXACT(d.mesh.points[0].x, 0.0);
  CAD_CHECK_EXACT(d.mesh.points[7].z, 1.0);
  CAD_CHECK(a.mesh.tris == expected(live));
  CAD_REQUIRE(a.mesh.tris.size() == d.mesh.tris.size());
  for (std::size_t k = 0; k < a.mesh.tris.size(); ++k)
    for (std::size_t j = 0; j < 3; ++j) CAD_CHECK(d.mesh.tris[k][j] + 1 == a.mesh.tris[k][j]);
  CAD_CHECK(closed_oriented(d.mesh));
  // A dead copy of a face on a cylinder is skipped.
  t::Body b = topo_test::cube(kTol);
  t::Face f = t::at(b, t::FaceId{2});
  f.alive = false;
  f.surface = t::SurfaceRef{t::SurfaceKind::cylinder, 0};
  t::add(b, f);
  const m::MeshBuild s = m::mesh_polyhedron(b);
  CAD_CHECK(s.error == m::MeshError::none);
  CAD_CHECK(s.mesh.tris == m::mesh_polyhedron(topo_test::cube(kTol)).mesh.tris);
}

CAD_TEST(errors) {
  {
    t::Body b = topo_test::cube(kTol);
    t::at(b, t::FaceId{4}).surface = t::SurfaceRef{t::SurfaceKind::cylinder, 0};
    const m::MeshBuild r = m::mesh_polyhedron(b);
    CAD_CHECK(r.error == m::MeshError::not_planar_face);
    CAD_CHECK(r.face == t::FaceId{4});
    CAD_CHECK(r.mesh.points.empty() && r.mesh.tris.empty());
  }
  {
    // kfmrh moves face 1's ring into face 0 as a second loop.
    t::Body b = topo_test::cube(kTol);
    CAD_REQUIRE(t::kfmrh(b, t::FaceId{0}, t::FaceId{1}).has_value());
    const m::MeshBuild r = m::mesh_polyhedron(b);
    CAD_CHECK(r.error == m::MeshError::face_with_holes);
    CAD_CHECK(r.face == t::FaceId{0});
    CAD_CHECK(r.mesh.points.empty() && r.mesh.tris.empty());
  }
  {
    // Face 2 marked reversed without turning its plane: its ring is clockwise in (u, -v), no ear.
    t::Body b = topo_test::cube(kTol);
    t::at(b, t::FaceId{2}).reversed = true;
    const m::MeshBuild r = m::mesh_polyhedron(b);
    CAD_CHECK(r.error == m::MeshError::ear_clip_failed);
    CAD_CHECK(r.face == t::FaceId{2});
    CAD_CHECK(r.mesh.points.empty() && r.mesh.tris.empty());
  }
  {
    // Face order decides: face 3 fails ear clipping and face 5 is not planar; the first failing face
    // in index order is reported, whatever its reason.
    t::Body b = topo_test::cube(kTol);
    t::at(b, t::FaceId{5}).surface = t::SurfaceRef{t::SurfaceKind::sphere, 0};
    t::at(b, t::FaceId{3}).reversed = true;
    const m::MeshBuild r = m::mesh_polyhedron(b);
    CAD_CHECK(r.error == m::MeshError::ear_clip_failed);
    CAD_CHECK(r.face == t::FaceId{3});
  }
  {
    // Within one face: not planar is reported before holes.
    t::Body b = topo_test::cube(kTol);
    CAD_REQUIRE(t::kfmrh(b, t::FaceId{0}, t::FaceId{1}).has_value());
    t::at(b, t::FaceId{0}).surface = t::SurfaceRef{t::SurfaceKind::cone, 0};
    const m::MeshBuild r = m::mesh_polyhedron(b);
    CAD_CHECK(r.error == m::MeshError::not_planar_face);
    CAD_CHECK(r.face == t::FaceId{0});
  }
}
