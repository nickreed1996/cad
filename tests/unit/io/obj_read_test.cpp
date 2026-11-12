// obj_read_test.cpp — acceptance tests for T-105: read_obj in cad/io/obj_read.hpp.
//
// - round trips through obj_text: the same mesh, bit for bit (points and triangles), for a hand-built
//   mesh, the cube, and random meshes with random finite doubles;
// - files from other programs: comments, blank lines, CRLF, tabs, ignored keywords (vn, vt, g, s, o,
//   usemtl, mtllib, l), extra numbers after v, corners written a/b, a/b/c and a//c, negative
//   (relative) indices, polygons split into a fan;
// - errors with their line: too few numbers or corners, bad numbers, non-finite coordinates, bad
//   indices (0, beyond the points declared so far, not a number); the mesh is empty on any error.
#include "cad/io/obj_read.hpp"
#include "cad_test.hpp"

#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "cad/io/obj.hpp"
#include "cad/mesh/body_mesh.hpp"
#include "../topo/polyhedron_fixture.hpp"

namespace io = cad::io;
using cad::math::Point3;
using cad::mesh::TriMesh;
using E = io::ObjReadError;
using Tris = std::vector<std::array<std::uint32_t, 3>>;

namespace {

bool same(double a, double b) { return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b); }
bool same(const TriMesh& a, const TriMesh& b) {
  if (a.points.size() != b.points.size() || a.tris != b.tris) return false;
  for (std::size_t i = 0; i < a.points.size(); ++i)
    if (!same(a.points[i].x, b.points[i].x) || !same(a.points[i].y, b.points[i].y) ||
        !same(a.points[i].z, b.points[i].z))
      return false;
  return true;
}

bool fails(std::string_view text, E e, std::uint32_t line) {
  const io::ObjRead r = io::read_obj(text);
  return r.error == e && r.line == line && r.mesh.points.empty() && r.mesh.tris.empty();
}

std::uint64_t rng_state = 0x0B7EADULL;
std::uint64_t rnd64() {
  rng_state = rng_state * 6364136223846793005ULL + 1442695040888963407ULL;
  const std::uint64_t hi = rng_state >> 32;
  rng_state = rng_state * 6364136223846793005ULL + 1442695040888963407ULL;
  return (hi << 32) | (rng_state >> 32);
}

const char kSquare[] = "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\n";

}  // namespace

CAD_TEST(round_trip_hand_built) {
  TriMesh m;
  m.points = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0.1, -0.0, 1e300}, {5e-324, 2.5, -7}};
  m.tris = {{0u, 1u, 2u}, {1u, 3u, 2u}, {4u, 4u, 4u}};
  for (std::string_view name : {"", "part"}) {
    const io::ObjRead r = io::read_obj(io::obj_text(m, name));
    CAD_REQUIRE(r.error == E::none);
    CAD_CHECK(r.line == 0u && same(r.mesh, m));
  }
  // An empty text, and one with only comments and blanks.
  for (std::string_view t : {"", "\n\n", "# nothing\n   \n\t\n#\n"}) {
    const io::ObjRead r = io::read_obj(t);
    CAD_CHECK(r.error == E::none && r.mesh.points.empty() && r.mesh.tris.empty());
  }
}

CAD_TEST(round_trip_cube_and_random) {
  const cad::mesh::MeshBuild mb = cad::mesh::mesh_polyhedron(topo_test::cube(1e-7));
  CAD_REQUIRE(mb.error == cad::mesh::MeshError::none);
  const io::ObjRead c = io::read_obj(io::obj_text(mb.mesh, "cube"));
  CAD_CHECK(c.error == E::none && same(c.mesh, mb.mesh));
  for (int trial = 0; trial < 30; ++trial) {
    TriMesh m;
    const std::uint64_t np = 1 + rnd64() % 200;
    for (std::uint64_t i = 0; i < np; ++i) {
      double v[3];
      for (double& x : v) {
        do {
          x = std::bit_cast<double>(rnd64());
        } while (!std::isfinite(x));
      }
      m.points.push_back(Point3{v[0], v[1], v[2]});
    }
    const std::uint64_t nt = rnd64() % 300;
    for (std::uint64_t t = 0; t < nt; ++t)
      m.tris.push_back({static_cast<std::uint32_t>(rnd64() % np), static_cast<std::uint32_t>(rnd64() % np),
                        static_cast<std::uint32_t>(rnd64() % np)});
    const io::ObjRead r = io::read_obj(io::obj_text(m, "r"));
    CAD_REQUIRE(r.error == E::none);
    CAD_CHECK(same(r.mesh, m));
  }
}

CAD_TEST(other_programs) {
  const std::string text =
      "# Exported by something\r\n"
      "mtllib part.mtl\r\n"
      "o Part 1\r\n"
      "g group\r\n"
      "v 0 0 0 1\r\n"                 // a w component, ignored
      "v\t1 0 0   0.5 0.5 0.5\r\n"     // vertex colours, ignored
      "v 1 1 0\r\n"
      "vn 0 0 1\r\n"
      "vt 0.5 0.5\r\n"
      "v 0 1 0\r\n"
      "usemtl steel\r\n"
      "s off\r\n"
      "f 1/1/1 2/2/1 3/3/1\r\n"       // a/b/c
      "f 1//1 3//1 4//1\r\n"          // a//c
      "l 1 2\r\n"                     // a line element: ignored
      "f -4/1 -2/1 -1/1\r\n"          // relative indices: 1, 3, 4
      "\r\n"
      "   # indented comment\r\n";
  const io::ObjRead r = io::read_obj(text);
  CAD_REQUIRE(r.error == E::none);
  CAD_REQUIRE(r.mesh.points.size() == 4u);
  CAD_CHECK(same(r.mesh.points[1].x, 1.0) && same(r.mesh.points[1].z, 0.0));
  CAD_CHECK(r.mesh.tris == (Tris{{0u, 1u, 2u}, {0u, 2u, 3u}, {0u, 2u, 3u}}));
  // A polygon is split into a fan from its first corner; no final newline is needed.
  const io::ObjRead p = io::read_obj(std::string(kSquare) + "v 0.5 2 0\nf 1 2 3 5 4");
  CAD_REQUIRE(p.error == E::none);
  CAD_CHECK(p.mesh.tris == (Tris{{0u, 1u, 2u}, {0u, 2u, 4u}, {0u, 4u, 3u}}));
  // Relative indices count the points declared before the f line, not all of them.
  const io::ObjRead q = io::read_obj("v 0 0 0\nv 1 0 0\nv 0 1 0\nf -3 -2 -1\nv 5 5 5\nf -1 -2 -3\n");
  CAD_REQUIRE(q.error == E::none);
  CAD_CHECK(q.mesh.tris == (Tris{{0u, 1u, 2u}, {3u, 2u, 1u}}));
  // Keywords are whole tokens: "v1" and "fx" are unknown keywords, ignored.
  const io::ObjRead k = io::read_obj("v1 9 9 9\nv 0 0 0\nfx 1 1 1\n");
  CAD_CHECK(k.error == E::none && k.mesh.points.size() == 1u && k.mesh.tris.empty());
}

CAD_TEST(errors) {
  // Too few numbers or corners.
  CAD_CHECK(fails("v 1 2\n", E::too_few, 1));
  CAD_CHECK(fails("# c\nv\n", E::too_few, 2));
  CAD_CHECK(fails(std::string(kSquare) + "f 1 2\n", E::too_few, 5));
  CAD_CHECK(fails(std::string(kSquare) + "\r\nf\r\n", E::too_few, 6));
  // Bad numbers: the first three tokens after v must each be read whole as a double.
  for (std::string_view l : {"v 1 2 x", "v 1.0.0 2 3", "v 1 2 3e", "v 1 2 1e400", "v 1 0x1 2", "v +1 2 3", "v 1,5 2 3"}) {
    CAD_CHECK(fails("v 0 0 0\n" + std::string(l) + "\n", E::bad_number, 2));
  }
  for (std::string_view l : {"v inf 0 0", "v 0 -inf 0", "v 0 0 nan", "v 0 NAN 0", "v infinity 0 0"}) {
    CAD_CHECK(fails("\n" + std::string(l), E::not_finite, 2));
  }
  // Extra tokens after the third coordinate are not read, even if they are not numbers.
  CAD_CHECK(io::read_obj("v 1 2 3 junk\n").error == E::none);
  // Bad indices: 0, past the points so far (also a later point), below the first relative point, not a
  // number, an empty index before a slash, a value beyond int64.
  for (std::string_view l : {"f 1 2 0", "f 1 2 5", "f 1 2 -5", "f 1 2 x", "f 1 2 /3", "f 1 2 3.0",
                             "f 1 2 99999999999999999999", "f 1 2 +3"}) {
    CAD_CHECK(fails(std::string(kSquare) + std::string(l) + "\nv 9 9 9\n", E::bad_index, 5));
  }
  CAD_CHECK(fails("f 1 1 1\nv 0 0 0\n", E::bad_index, 1));
  // The first error in the text wins, and the mesh read so far is dropped.
  CAD_CHECK(fails(std::string(kSquare) + "f 1 2 3\nv 1 1 x\nf 1 2 9\n", E::bad_number, 6));
}
