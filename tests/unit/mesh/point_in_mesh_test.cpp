// point_in_mesh_test.cpp — acceptance tests for T-109: point_in_mesh in cad/mesh/point_in_mesh.hpp.
//
// - a box: inside, outside, on faces, edges and vertices, one ulp inside and outside a face, points
//   level with edges and vertices;
// - a plate with a through hole: the hole is outside, the material inside, the hole's wall on;
// - random convex prisms against an exact half-space model (orient3d against every triangle), with
//   random points and points on vertices, edge midpoints and triangle centroids;
// - zero-area triangles in the mesh are ignored; the ray directions are the documented ones.
#include "cad/mesh/point_in_mesh.hpp"
#include "cad_test.hpp"

#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "cad/math/predicates3d.hpp"
#include "cad/mesh/body_mesh.hpp"
#include "cad/ops/prism.hpp"
#include "cad/ops/through_hole.hpp"
#include "cad/geom/line.hpp"
#include "cad/geom/plane.hpp"

namespace cm = cad::mesh;
using cad::math::Point3;
using cad::math::Vec3;
using cm::MeshSide;

namespace {

const double kTol = 1e-9;

bool same(double a, double b) { return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b); }

cm::TriMesh prism_mesh(const std::vector<Point3>& base, Vec3 h) {
  const cad::ops::PrismBuild pb = cad::ops::make_prism(base, h, kTol);
  if (pb.error != cad::ops::PrismError::none) return {};
  const cm::MeshBuild mb = cm::mesh_polyhedron(pb.body);
  return mb.error == cm::MeshError::none ? mb.mesh : cm::TriMesh{};
}

MeshSide at(const cm::TriMesh& m, double x, double y, double z) { return cm::point_in_mesh(m, Point3{x, y, z}); }

std::uint64_t rng_state = 0x9013E5ULL;
double urand() {
  rng_state = rng_state * 6364136223846793005ULL + 1442695040888963407ULL;
  return static_cast<double>(rng_state >> 11) * 0x1.0p-53;
}

// Exact model for a closed convex mesh whose triangles run anticlockwise seen from outside: the sign
// of orient3d against every triangle, taken relative to the sign at an interior point.
MeshSide convex_model(const cm::TriMesh& m, Point3 q, Point3 interior) {
  bool zero = false;
  for (const auto& t : m.tris) {
    const Point3 a = m.points[t[0]], b = m.points[t[1]], c = m.points[t[2]];
    const int s = cad::math::orient3d(a, b, c, interior);
    const int o = cad::math::orient3d(a, b, c, q);
    if (o == 0) {
      zero = true;
    } else if (o != s) {
      return MeshSide::outside;
    }
  }
  return zero ? MeshSide::on : MeshSide::inside;
}

}  // namespace

CAD_TEST(directions_are_fixed) {
  CAD_REQUIRE(cm::kRayDirections.size() == 8u);
  CAD_CHECK(same(cm::kRayDirections[0].x, 1.0) && same(cm::kRayDirections[0].y, 0.3713) && same(cm::kRayDirections[0].z, 0.1937));
  CAD_CHECK(same(cm::kRayDirections[7].x, -0.6967) && same(cm::kRayDirections[7].y, 1.0) && same(cm::kRayDirections[7].z, 0.9311));
}

CAD_TEST(box) {
  const cm::TriMesh m = prism_mesh({{0, 0, 0}, {2, 0, 0}, {2, 3, 0}, {0, 3, 0}}, Vec3{0, 0, 4});
  CAD_REQUIRE(!m.tris.empty());
  CAD_CHECK(at(m, 1, 1.5, 2) == MeshSide::inside);
  CAD_CHECK(at(m, 0.001, 0.001, 0.001) == MeshSide::inside);
  CAD_CHECK(at(m, 3, 1.5, 2) == MeshSide::outside);
  CAD_CHECK(at(m, -1, -1, -1) == MeshSide::outside);
  CAD_CHECK(at(m, 1, 1.5, 100) == MeshSide::outside);
  // On faces, edges and vertices.
  for (const Point3 q : {Point3{1, 1.5, 0}, Point3{1, 1.5, 4}, Point3{0, 1, 1}, Point3{2, 2, 3}, Point3{1, 0, 2},
                         Point3{1, 3, 1}, Point3{0, 0, 2}, Point3{2, 3, 1}, Point3{0, 0, 0}, Point3{2, 3, 4},
                         Point3{1, 0, 0}, Point3{1, 1.5, 4}}) {
    CAD_CHECK(cm::point_in_mesh(m, q) == MeshSide::on);
  }
  // One ulp inside and outside a face.
  CAD_CHECK(at(m, std::nextafter(2.0, 0.0), 1.5, 2) == MeshSide::inside);
  CAD_CHECK(at(m, std::nextafter(2.0, 3.0), 1.5, 2) == MeshSide::outside);
  CAD_CHECK(at(m, 1, 1.5, std::nextafter(0.0, -1.0)) == MeshSide::outside);
  CAD_CHECK(at(m, 1, 1.5, std::nextafter(0.0, 1.0)) == MeshSide::inside);
  // Level with edges and vertices, and on the lines of edges beyond their ends.
  CAD_CHECK(at(m, -1, 0, 0) == MeshSide::outside);
  CAD_CHECK(at(m, 5, 3, 4) == MeshSide::outside);
  CAD_CHECK(at(m, 0, 0, 5) == MeshSide::outside);
  CAD_CHECK(at(m, 1, 1.5, -2) == MeshSide::outside);
  CAD_CHECK(at(m, 1, 0.5, 0.5) == MeshSide::inside);
}

CAD_TEST(plate_with_hole) {
  const cad::ops::PrismBuild pb = cad::ops::make_prism({{0, 0, 0}, {10, 0, 0}, {10, 10, 0}, {0, 10, 0}}, Vec3{0, 0, 2}, kTol);
  CAD_REQUIRE(pb.error == cad::ops::PrismError::none);
  cad::topo::Body b = pb.body;
  const std::vector<Point3> hole{{3, 3, 2}, {7, 3, 2}, {7, 7, 2}, {3, 7, 2}};
  const std::optional<cad::ops::ThroughHole> th =
      cad::ops::add_through_hole(b, cad::topo::FaceId{0}, cad::topo::FaceId{1}, hole, Vec3{0, 0, -2});
  CAD_REQUIRE(th.has_value());
  // Planes for the hole's four side faces (their first three ring points span them; the operators left
  // them with the top face's plane), lines for the new edges.
  for (std::size_t f = th->first_side.index; f < th->first_side.index + 4u; ++f) {
    const cad::topo::CoedgeId c = cad::topo::at(b, b.faces[f].first_loop).first;
    const Point3 p0 = cad::topo::at(b, cad::topo::start(b, c)).point;
    const Point3 p1 = cad::topo::at(b, cad::topo::end(b, c)).point;
    const Point3 p2 = cad::topo::at(b, cad::topo::end(b, cad::topo::at(b, c).next)).point;
    b.faces[f].surface = cad::topo::add_surface(b, *cad::geom::make_plane(p0, cad::math::cross(p1 - p0, p2 - p1), p1 - p0, 0.0));
  }
  for (cad::topo::Edge& e : b.edges) {
    if (!e.alive || e.curve.kind != cad::topo::CurveKind::none) continue;
    const Point3 a = cad::topo::at(b, e.v0).point;
    const Point3 z = cad::topo::at(b, e.v1).point;
    e.curve = cad::topo::add_curve(b, *cad::geom::line_through(a, z, 0.0));
    e.t0 = 0.0;
    e.t1 = cad::math::length(z - a);
  }
  const cm::MeshBuild mb = cm::mesh_polyhedron(b);
  CAD_REQUIRE(mb.error == cm::MeshError::none);
  const cm::TriMesh& m = mb.mesh;
  CAD_CHECK(at(m, 5, 5, 1) == MeshSide::outside);  // in the hole
  CAD_CHECK(at(m, 1, 1, 1) == MeshSide::inside);
  CAD_CHECK(at(m, 8.5, 5, 1.5) == MeshSide::inside);
  CAD_CHECK(at(m, 3, 5, 1) == MeshSide::on);       // the hole's wall
  CAD_CHECK(at(m, 5, 5, 2) == MeshSide::outside);  // the top plane, over the hole
  CAD_CHECK(at(m, 2, 5, 2) == MeshSide::on);       // the top face
}

CAD_TEST(random_convex_prisms_match_model) {
  int counts[3] = {0, 0, 0};
  for (int trial = 0; trial < 40; ++trial) {
    // Coordinates are multiples of 1/256 of size below 2^12, so base + h is exact and every face is
    // exactly planar: the half-space model is then exact too. Points on a circle of radius 4 rounded to
    // that grid stay strictly convex.
    std::vector<Point3> base;
    const int n = 3 + static_cast<int>(urand() * 6.0);
    const double r = 4.0;
    const auto grid = [](double v) { return std::round(v * 256.0) / 256.0; };
    for (int k = 0; k < n; ++k) {
      const double a = 6.283185307179586 * (static_cast<double>(k) + 0.6 * urand()) / static_cast<double>(n);
      base.push_back(Point3{grid(r * std::cos(a)), grid(r * std::sin(a)), 0.0});
    }
    const Vec3 h{grid(urand() - 0.5), grid(urand() - 0.5), grid(1.0 + 2.0 * urand())};
    const cm::TriMesh m = prism_mesh(base, h);
    CAD_REQUIRE(!m.tris.empty());
    Point3 interior{0, 0, 0};
    for (const Point3& p : m.points) interior = interior + (p - Point3{0, 0, 0}) * (1.0 / static_cast<double>(m.points.size()));
    std::vector<Point3> queries;
    for (int i = 0; i < 200; ++i)
      queries.push_back(Point3{grid((urand() - 0.5) * 2.5 * r), grid((urand() - 0.5) * 2.5 * r), grid((urand() - 0.25) * 2.0 * h.z)});
    for (const Point3& p : m.points) queries.push_back(p);
    for (const auto& t : m.tris) {
      const Point3 a = m.points[t[0]], b = m.points[t[1]], c = m.points[t[2]];
      queries.push_back(a + (b - a) * 0.5);
      queries.push_back(a + ((b - a) + (c - a)) * (1.0 / 3.0));
    }
    for (const Point3& q : queries) {
      const MeshSide want = convex_model(m, q, interior);
      CAD_CHECK(cm::point_in_mesh(m, q) == want);
      ++counts[static_cast<int>(want)];
    }
  }
  CAD_CHECK(counts[0] > 1000 && counts[1] > 100 && counts[2] > 1000);
}

CAD_TEST(zero_area_triangles_ignored) {
  cm::TriMesh m = prism_mesh({{0, 0, 0}, {2, 0, 0}, {2, 3, 0}, {0, 3, 0}}, Vec3{0, 0, 4});
  CAD_REQUIRE(!m.tris.empty());
  // A sliver along the line x = 1, y = 1.5 inside the box, and one crossing the box: rays that cross
  // their lines would otherwise look degenerate or count a crossing.
  m.points.push_back(Point3{1, 1.5, -5});
  m.points.push_back(Point3{1, 1.5, 0.5});
  m.points.push_back(Point3{1, 1.5, 9});
  const std::uint32_t k = static_cast<std::uint32_t>(m.points.size());
  m.tris.push_back({k - 3, k - 2, k - 1});
  m.tris.push_back({k - 3, k - 3, k - 1});
  CAD_CHECK(at(m, 1, 1.5, 2) == MeshSide::inside);
  CAD_CHECK(at(m, 3, 1.5, 2) == MeshSide::outside);
  CAD_CHECK(at(m, 1, 1.5, 0) == MeshSide::on);
}
