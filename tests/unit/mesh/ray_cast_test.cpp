// ray_cast_test.cpp — acceptance tests for T-156: ray_triangle and ray_cast in
// cad/mesh/ray_cast.hpp.
//
// - ray_triangle: hits inside, on edges and at corners (inclusive), misses just outside, no back-face
//   culling (a hit behind the origin gives a negative t), a ray in the triangle's plane misses;
// - ray_cast on a 10 x 20 x 30 block's mesh: from inside to each side, from outside (the entry face),
//   t_min skipping the face the ray starts on, a direction not of unit length (t in its units), a miss,
//   the nearest of several hits, a tie on a shared diagonal (the lower triangle index), an empty mesh.
#include "cad/mesh/ray_cast.hpp"
#include "cad_test.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/mesh/body_mesh.hpp"
#include "cad/ops/stock.hpp"

namespace ms = cad::mesh;
using cad::math::Point3;
using cad::math::Vec3;

namespace {

bool near(double a, double b) { return std::fabs(a - b) < 1e-12; }

struct Block {
  ms::TriMesh mesh;
  std::vector<cad::topo::FaceId> tri_face;
};

// The stock block [0, 10] x [0, 20] x [0, 30]: faces top, bottom, side[-Y], side[+X], side[+Y], side[-X].
Block block() {
  const ms::MeshBuild b = ms::mesh_polyhedron(cad::ops::make_stock({10.0, 20.0, 30.0}, 1e-6).body);
  return Block{b.mesh, b.tri_face};
}

std::uint32_t face_of(const Block& b, const ms::RayHit& h) { return b.tri_face[h.tri].index; }

}  // namespace

CAD_TEST(triangle) {
  const Point3 a{0.0, 0.0, 0.0};
  const Point3 b{4.0, 0.0, 0.0};
  const Point3 c{0.0, 4.0, 0.0};
  const Vec3 down{0.0, 0.0, -1.0};
  double t = -7.0;
  CAD_CHECK(ms::ray_triangle(Point3{1.0, 1.0, 5.0}, down, a, b, c, t) && near(t, 5.0));
  CAD_CHECK(ms::ray_triangle(Point3{0.0, 0.0, 2.0}, down, a, b, c, t) && near(t, 2.0));   // corner a
  CAD_CHECK(ms::ray_triangle(Point3{4.0, 0.0, 2.0}, down, a, b, c, t) && near(t, 2.0));   // corner b
  CAD_CHECK(ms::ray_triangle(Point3{2.0, 2.0, 3.0}, down, a, b, c, t) && near(t, 3.0));   // edge bc (u + v = 1)
  CAD_CHECK(ms::ray_triangle(Point3{2.0, 0.0, 3.0}, down, a, b, c, t) && near(t, 3.0));   // edge ab (v = 0)
  t = -7.0;
  CAD_CHECK(!ms::ray_triangle(Point3{2.0, 2.0001, 3.0}, down, a, b, c, t));  // just past bc
  CAD_CHECK(!ms::ray_triangle(Point3{-0.0001, 1.0, 3.0}, down, a, b, c, t));  // just past ca
  CAD_CHECK(!ms::ray_triangle(Point3{1.0, -0.0001, 3.0}, down, a, b, c, t));  // just past ab
  CAD_CHECK(near(t, -7.0));  // t untouched on a miss
  // Behind the origin, and from below (the back side): still a hit, t negative / positive.
  CAD_CHECK(ms::ray_triangle(Point3{1.0, 1.0, 5.0}, Vec3{0.0, 0.0, 1.0}, a, b, c, t) && near(t, -5.0));
  CAD_CHECK(ms::ray_triangle(Point3{1.0, 1.0, -2.0}, Vec3{0.0, 0.0, 1.0}, a, b, c, t) && near(t, 2.0));
  // In the triangle's plane: parallel, no hit.
  CAD_CHECK(!ms::ray_triangle(Point3{-1.0, 1.0, 0.0}, Vec3{1.0, 0.0, 0.0}, a, b, c, t));
  // A slanted ray.
  CAD_CHECK(ms::ray_triangle(Point3{0.0, 0.0, 2.0}, Vec3{1.0, 1.0, -2.0}, a, b, c, t) && near(t, 1.0));
}

CAD_TEST(block_from_inside) {
  const Block b = block();
  CAD_REQUIRE(b.mesh.tris.size() == 12u);
  const Point3 o{3.0, 5.0, 7.0};
  struct Dir {
    Vec3 d;
    double t;
    std::uint32_t face;
  };
  const Dir dirs[6] = {{{0, 0, 1}, 23.0, 0}, {{0, 0, -1}, 7.0, 1}, {{0, -1, 0}, 5.0, 2},
                       {{1, 0, 0}, 7.0, 3},  {{0, 1, 0}, 15.0, 4}, {{-1, 0, 0}, 3.0, 5}};
  for (const Dir& d : dirs) {
    const ms::RayHit h = ms::ray_cast(b.mesh, o, d.d, 0.0);
    CAD_CHECK(h.hit && near(h.t, d.t) && face_of(b, h) == d.face);
  }
  // A direction of length 2: t is in its units.
  const ms::RayHit h = ms::ray_cast(b.mesh, o, Vec3{0.0, 0.0, -2.0}, 0.0);
  CAD_CHECK(h.hit && near(h.t, 3.5));
}

CAD_TEST(block_from_outside) {
  const Block b = block();
  // From below: the first face is the bottom (entry), not the top.
  ms::RayHit h = ms::ray_cast(b.mesh, Point3{3.0, 5.0, -4.0}, Vec3{0.0, 0.0, 1.0}, 0.0);
  CAD_CHECK(h.hit && near(h.t, 4.0) && face_of(b, h) == 1u);
  // Starting on the bottom face: t_min skips it and the top is found.
  h = ms::ray_cast(b.mesh, Point3{3.0, 5.0, 0.0}, Vec3{0.0, 0.0, 1.0}, 1e-9);
  CAD_CHECK(h.hit && near(h.t, 30.0) && face_of(b, h) == 0u);
  // With t_min 0 the start face itself is not counted either (t must be > t_min).
  h = ms::ray_cast(b.mesh, Point3{3.0, 5.0, 0.0}, Vec3{0.0, 0.0, 1.0}, 0.0);
  CAD_CHECK(h.hit && near(h.t, 30.0));
  // t_min past the near face: the far one.
  h = ms::ray_cast(b.mesh, Point3{3.0, 5.0, -4.0}, Vec3{0.0, 0.0, 1.0}, 4.5);
  CAD_CHECK(h.hit && near(h.t, 34.0) && face_of(b, h) == 0u);
  // Pointing away: nothing.
  h = ms::ray_cast(b.mesh, Point3{3.0, 5.0, -4.0}, Vec3{0.0, 0.0, -1.0}, 0.0);
  CAD_CHECK(!h.hit && near(h.t, 0.0) && h.tri == 0u);
  // Past the block's side.
  h = ms::ray_cast(b.mesh, Point3{11.0, 5.0, -4.0}, Vec3{0.0, 0.0, 1.0}, 0.0);
  CAD_CHECK(!h.hit);
  // Through the diagonal shared by the bottom's two triangles: the lower index of the two.
  const Point3 mid{5.0, 10.0, -1.0};
  h = ms::ray_cast(b.mesh, mid, Vec3{0.0, 0.0, 1.0}, 0.0);
  CAD_REQUIRE(h.hit && near(h.t, 1.0) && face_of(b, h) == 1u);
  std::uint32_t lowest = 12;
  for (std::uint32_t i = 0; i < 12u; ++i) {
    double t = 0.0;
    const std::array<std::uint32_t, 3>& tr = b.mesh.tris[i];
    if (ms::ray_triangle(mid, Vec3{0.0, 0.0, 1.0}, b.mesh.points[tr[0]], b.mesh.points[tr[1]], b.mesh.points[tr[2]], t) &&
        near(t, 1.0) && i < lowest)
      lowest = i;
  }
  CAD_CHECK(h.tri == lowest);
}

CAD_TEST(empty) {
  const ms::RayHit h = ms::ray_cast(ms::TriMesh{}, Point3{0.0, 0.0, 0.0}, Vec3{1.0, 0.0, 0.0}, 0.0);
  CAD_CHECK(!h.hit);
  CAD_CHECK(ms::kRayParallel > 0.0 && ms::kRayParallel < 1e-9);
}
