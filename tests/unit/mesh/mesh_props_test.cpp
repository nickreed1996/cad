// mesh_props_test.cpp — acceptance tests for T-083: cad::mesh::mesh_volume and
// cad::mesh::is_closed_oriented in cad/mesh/mesh_props.hpp.
//
// - the tetrahedron and cube fixtures and random make_prism bodies, meshed by mesh_polyhedron: closed
//   and oriented, and the volume equal to polyhedron_volume;
// - a cube far from the origin with an unused point even farther: the volume is still exact (the
//   reference point is the first triangle's first point, not the origin and not points[0]);
// - every triangle flipped: still closed, volume negated; two disjoint cubes: closed, volume 2;
// - not closed: a missing triangle, a doubled triangle, one flipped triangle, the whole mesh twice,
//   a triangle {u, v, u}, an index out of range (also in a mesh that is otherwise closed);
// - the empty mesh: volume 0, closed; two cubes sharing only a vertex: closed (edges only).
#include "cad/mesh/mesh_props.hpp"
#include "cad/mesh/body_mesh.hpp"
#include "cad/ops/prism.hpp"
#include "cad/topo/volume.hpp"
#include "cad_test.hpp"
#include "../topo/polyhedron_fixture.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <optional>
#include <random>
#include <utility>
#include <vector>

namespace m = cad::mesh;
using cad::math::Point3;
using cad::math::Vec3;
using Tri = std::array<std::uint32_t, 3>;

namespace {

const double kTol = 1e-7;

bool near(double got, double want, double rel) { return std::fabs(got - want) <= rel * std::fabs(want); }

struct Rng {
  std::mt19937 g;
  explicit Rng(unsigned seed) : g(seed) {}
  double operator()(double lo, double hi) { return lo + (hi - lo) * (static_cast<double>(g()) / 4294967296.0); }
};

Vec3 unit(Rng& rng) {
  for (;;)
    if (const auto u = cad::math::normalized(Vec3{rng(-1, 1), rng(-1, 1), rng(-1, 1)}, 0.1)) return *u;
}

// The unit cube [0,1]^3 + o as 8 points starting at index `first` of `pts`, and its 12 triangles,
// anticlockwise seen from outside, appended to `tris`.
void add_cube(std::vector<Point3>& pts, std::vector<Tri>& tris, Vec3 o) {
  const auto f = static_cast<std::uint32_t>(pts.size());
  for (const Point3 q : {Point3{0, 0, 0}, Point3{1, 0, 0}, Point3{1, 1, 0}, Point3{0, 1, 0}, Point3{0, 0, 1},
                         Point3{1, 0, 1}, Point3{1, 1, 1}, Point3{0, 1, 1}})
    pts.push_back(q + o);
  const std::array<std::array<std::uint32_t, 4>, 6> quads{{
      {0, 3, 2, 1}, {4, 5, 6, 7}, {0, 1, 5, 4}, {1, 2, 6, 5}, {2, 3, 7, 6}, {3, 0, 4, 7}}};
  for (const auto& q : quads) {
    tris.push_back(Tri{f + q[0], f + q[1], f + q[2]});
    tris.push_back(Tri{f + q[0], f + q[2], f + q[3]});
  }
}

m::TriMesh cube_mesh(Vec3 o) {
  m::TriMesh r;
  add_cube(r.points, r.tris, o);
  return r;
}

m::TriMesh flipped(m::TriMesh x) {
  for (Tri& t : x.tris) std::swap(t[1], t[2]);
  return x;
}

}  // namespace

CAD_TEST(fixtures) {
  const m::MeshBuild tet = m::mesh_polyhedron(topo_test::tetrahedron(kTol));
  CAD_CHECK(tet.error == m::MeshError::none);
  CAD_CHECK(m::is_closed_oriented(tet.mesh));
  CAD_CHECK(near(m::mesh_volume(tet.mesh), 1.0 / 6.0, 1e-15));
  const m::MeshBuild cube = m::mesh_polyhedron(topo_test::cube(kTol));
  CAD_CHECK(cube.error == m::MeshError::none);
  CAD_CHECK(m::is_closed_oriented(cube.mesh));
  CAD_CHECK(near(m::mesh_volume(cube.mesh), 1.0, 1e-15));
  // The hand-built cube: the same.
  CAD_CHECK(m::is_closed_oriented(cube_mesh(Vec3{0, 0, 0})));
  CAD_CHECK(near(m::mesh_volume(cube_mesh(Vec3{0, 0, 0})), 1.0, 1e-15));
}

CAD_TEST(prisms_match_polyhedron_volume) {
  Rng rng(8301);
  for (int trial = 0; trial < 100; ++trial) {
    const std::size_t n = 3 + static_cast<std::size_t>(trial % 15);
    const Vec3 nz = unit(rng);
    Vec3 x{0, 0, 0};
    for (;;) {
      if (const auto u = cad::math::normalized(cad::math::cross(nz, unit(rng)), 0.1)) {
        x = *u;
        break;
      }
    }
    const Vec3 y = cad::math::cross(nz, x);
    const Point3 c{rng(-50, 50), rng(-50, 50), rng(-50, 50)};
    const bool star = trial % 2 == 1 && n % 2 == 0;
    std::vector<Point3> base;
    for (std::size_t k = 0; k < n; ++k) {
      const double a = 2.0 * std::numbers::pi * static_cast<double>(k) / static_cast<double>(n);
      const double r = star ? (k % 2 == 0 ? 3.0 : 1.0) : 2.0;
      base.push_back(c + x * (r * std::cos(a)) + y * (r * std::sin(a)));
    }
    const Vec3 h = nz * rng(0.5, 5) + x * rng(-2, 2) + y * rng(-2, 2);
    const cad::ops::PrismBuild p = cad::ops::make_prism(base, h, kTol);
    CAD_CHECK(p.error == cad::ops::PrismError::none);
    const m::MeshBuild mb = m::mesh_polyhedron(p.body);
    CAD_CHECK(mb.error == m::MeshError::none);
    CAD_CHECK(m::is_closed_oriented(mb.mesh));
    const std::optional<double> want = cad::topo::polyhedron_volume(p.body);
    CAD_CHECK(want.has_value());
    if (want) CAD_CHECK(near(m::mesh_volume(mb.mesh), *want, 1e-12));
  }
}

CAD_TEST(far_from_origin) {
  // Point 0 is unused and very far away; the cube's corners are near 1e8. Both a reference at the
  // origin and one at points[0] would lose the volume to cancellation.
  const Vec3 far{1e8, -3e8, 7e8};
  m::TriMesh x;
  x.points.push_back(Point3{1e15, -1e15, 1e15});
  add_cube(x.points, x.tris, far);
  CAD_CHECK(m::is_closed_oriented(x));
  CAD_CHECK(near(m::mesh_volume(x), 1.0, 1e-15));
  // Starting the triangle list at a different corner: the same.
  std::swap(x.tris[0], x.tris[7]);
  CAD_CHECK(near(m::mesh_volume(x), 1.0, 1e-15));
}

CAD_TEST(orientation_and_pieces) {
  const m::TriMesh inv = flipped(cube_mesh(Vec3{2, 3, 4}));
  CAD_CHECK(m::is_closed_oriented(inv));
  CAD_CHECK(near(m::mesh_volume(inv), -1.0, 1e-15));
  // Two disjoint cubes.
  m::TriMesh two;
  add_cube(two.points, two.tris, Vec3{0, 0, 0});
  add_cube(two.points, two.tris, Vec3{5, 0, 0});
  CAD_CHECK(m::is_closed_oriented(two));
  CAD_CHECK(near(m::mesh_volume(two), 2.0, 1e-15));
  // A unit cube and a cube twice its size, sharing only corner (1, 1, 1) = the big cube's (0, 0, 0):
  // no shared edge, so it passes (vertex manifoldness is not checked).
  m::TriMesh touch = cube_mesh(Vec3{0, 0, 0});
  const auto f = static_cast<std::uint32_t>(touch.points.size());
  m::TriMesh big = cube_mesh(Vec3{0, 0, 0});
  for (Point3& q : big.points) q = Point3{1 + 2 * q.x, 1 + 2 * q.y, 1 + 2 * q.z};
  for (std::size_t k = 1; k < big.points.size(); ++k) touch.points.push_back(big.points[k]);
  for (const Tri& t : big.tris) {
    Tri u{};
    for (std::size_t k = 0; k < 3; ++k) u[k] = t[k] == 0 ? 6u : f + t[k] - 1;  // big corner 0 is point 6
    touch.tris.push_back(u);
  }
  CAD_CHECK(m::is_closed_oriented(touch));
  CAD_CHECK(near(m::mesh_volume(touch), 9.0, 1e-15));
}

CAD_TEST(not_closed) {
  const m::TriMesh cube = cube_mesh(Vec3{0, 0, 0});
  for (std::size_t i = 0; i < cube.tris.size(); ++i) {
    m::TriMesh miss = cube;
    miss.tris.erase(miss.tris.begin() + static_cast<std::ptrdiff_t>(i));
    CAD_CHECK(!m::is_closed_oriented(miss));
    m::TriMesh dbl = cube;
    dbl.tris.push_back(cube.tris[i]);
    CAD_CHECK(!m::is_closed_oriented(dbl));
    m::TriMesh flip = cube;
    std::swap(flip.tris[i][0], flip.tris[i][1]);
    CAD_CHECK(!m::is_closed_oriented(flip));
  }
  // The whole cube twice: every directed edge twice, every reverse present.
  m::TriMesh twice = cube;
  for (const Tri& t : cube.tris) twice.tris.push_back(t);
  CAD_CHECK(!m::is_closed_oriented(twice));
  // A lone triangle {u, v, u}: (u, v) and (v, u) pair, and (u, u) is its own reverse.
  CAD_CHECK(!m::is_closed_oriented(m::TriMesh{{Point3{0, 0, 0}, Point3{1, 0, 0}}, {Tri{0, 1, 0}}}));
  CAD_CHECK(!m::is_closed_oriented(m::TriMesh{{Point3{0, 0, 0}, Point3{1, 0, 0}}, {Tri{1, 1, 0}}}));
  CAD_CHECK(!m::is_closed_oriented(m::TriMesh{{Point3{0, 0, 0}, Point3{1, 0, 0}}, {Tri{1, 0, 0}}}));
  // An index out of range: false (and no read past the end).
  m::TriMesh oob = cube;
  oob.tris[11][2] = 8;
  CAD_CHECK(!m::is_closed_oriented(oob));
  oob.tris[11][2] = 0xFFFFFFFFu;
  CAD_CHECK(!m::is_closed_oriented(oob));
  // Closed by its edges, but every use of point 7 renamed to 8 (one past the end), then to the
  // largest index: the range rule alone rejects it.
  for (const std::uint32_t big : {8u, 0xFFFFFFFFu}) {
    m::TriMesh renamed = cube;
    for (Tri& t : renamed.tris)
      for (std::uint32_t& i : t)
        if (i == 7) i = big;
    CAD_CHECK(!m::is_closed_oriented(renamed));
  }
}

CAD_TEST(empty) {
  const m::TriMesh e;
  CAD_CHECK_EXACT(m::mesh_volume(e), 0.0);
  CAD_CHECK(m::is_closed_oriented(e));
  // Points but no triangles: the same.
  const m::TriMesh p{{Point3{1, 2, 3}}, {}};
  CAD_CHECK_EXACT(m::mesh_volume(p), 0.0);
  CAD_CHECK(m::is_closed_oriented(p));
}
