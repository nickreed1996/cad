// stl_test.cpp — acceptance tests for T-084: cad::io::stl_binary in cad/io/stl.hpp, the bytes of a
// binary STL file for a TriMesh.
//
// - the cube fixture meshed by mesh_polyhedron: the size, header, count, every normal (the exact
//   axis directions), every corner (the float32 of each coordinate) and the zero attribute counts;
// - the bytes of known values, so the byte order and the rounding are pinned: 1.0f, 0.1 (rounds to
//   0x3DCCCCCD), 16777217 (a tie, rounds to even: 16777216), -2.5, and a count of 258 (bytes 02 01
//   00 00);
// - the header: shorter padded with zeros, longer cut at 80, zero bytes inside kept;
// - normals: a tilted triangle (the fixed formula, bit for bit), a collinear triangle and a triangle
//   with a repeated index (zero normal);
// - unused points are not written; the empty mesh is 84 bytes with count 0.
#include "cad/io/stl.hpp"
#include "cad/mesh/body_mesh.hpp"
#include "cad_test.hpp"
#include "../topo/polyhedron_fixture.hpp"

#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <random>
#include <string>
#include <string_view>
#include <vector>

namespace m = cad::mesh;
using cad::math::Point3;
using cad::math::Vec3;
using Bytes = std::vector<std::uint8_t>;
using Tri = std::array<std::uint32_t, 3>;

namespace {

const double kTol = 1e-7;

std::uint32_t u32_at(const Bytes& b, std::size_t at) {
  return static_cast<std::uint32_t>(b[at]) | (static_cast<std::uint32_t>(b[at + 1]) << 8) |
         (static_cast<std::uint32_t>(b[at + 2]) << 16) | (static_cast<std::uint32_t>(b[at + 3]) << 24);
}

std::uint32_t bits(double v) { return std::bit_cast<std::uint32_t>(static_cast<float>(v)); }

// The 12 float32 bit patterns and attribute bytes of triangle k, checked against the normal n and
// corners p0, p1, p2 (each converted with static_cast<float>).
bool triangle_is(const Bytes& b, std::size_t k, Vec3 n, Point3 p0, Point3 p1, Point3 p2) {
  const std::size_t at = 84 + 50 * k;
  const std::array<double, 12> want{n.x, n.y, n.z, p0.x, p0.y, p0.z, p1.x, p1.y, p1.z, p2.x, p2.y, p2.z};
  for (std::size_t i = 0; i < 12; ++i)
    if (u32_at(b, at + 4 * i) != bits(want[i])) return false;
  return b[at + 48] == 0 && b[at + 49] == 0;
}

// The normal by the fixed formula.
Vec3 normal_of(Point3 a, Point3 b, Point3 c) {
  const Vec3 u = cad::math::cross(b - a, c - a);
  const double len = cad::math::length(u);
  return len > 0.0 ? u / len : Vec3{0, 0, 0};
}

}  // namespace

CAD_TEST(cube) {
  const m::MeshBuild mb = m::mesh_polyhedron(topo_test::cube(kTol));
  CAD_CHECK(mb.error == m::MeshError::none);
  const m::TriMesh& x = mb.mesh;
  const Bytes b = cad::io::stl_binary(x, "cube from cad");
  CAD_CHECK(b.size() == 84 + 50 * x.tris.size());
  if (b.size() != 84 + 50 * x.tris.size()) return;
  const std::string_view h = "cube from cad";
  for (std::size_t i = 0; i < 80; ++i) CAD_CHECK(b[i] == (i < h.size() ? static_cast<std::uint8_t>(h[i]) : 0));
  CAD_CHECK(u32_at(b, 80) == x.tris.size());
  for (std::size_t k = 0; k < x.tris.size(); ++k) {
    const Tri& t = x.tris[k];
    const Point3 p0 = x.points[t[0]], p1 = x.points[t[1]], p2 = x.points[t[2]];
    const Vec3 n = normal_of(p0, p1, p2);
    // Each cube triangle's normal is an exact axis direction.
    CAD_CHECK_EXACT(std::fabs(n.x) + std::fabs(n.y) + std::fabs(n.z), 1.0);
    CAD_CHECK(triangle_is(b, k, n, p0, p1, p2));
  }
}

CAD_TEST(known_bytes) {
  // One triangle with corners chosen for their float32 bytes; its normal is (0, 0, -1).
  const m::TriMesh x{{Point3{1.0, 0.1, 16777217.0}, Point3{-2.5, 0.1, 16777217.0}, Point3{1.0, 2.0, 16777217.0},
                      Point3{-1, -1, -1}},
                     {Tri{0, 1, 2}}};
  const Bytes b = cad::io::stl_binary(x, "");
  CAD_CHECK(b.size() == 134u);
  if (b.size() != 134u) return;
  for (std::size_t i = 0; i < 80; ++i) CAD_CHECK(b[i] == 0);
  const Bytes count{b.begin() + 80, b.begin() + 84};
  CAD_CHECK((count == Bytes{1, 0, 0, 0}));
  // The normal: cross((-3.5, 0, 0), (0, 1.9, 0)) = (0, 0, -6.65): (0, 0, -1).
  const Bytes normal{b.begin() + 84, b.begin() + 96};
  CAD_CHECK((normal == Bytes{0, 0, 0, 0, 0, 0, 0, 0, 0x00, 0x00, 0x80, 0xBF}));
  // Corner 0: 1.0f = 0x3F800000, 0.1 -> 0x3DCCCCCD, 16777217 -> 16777216.0f = 0x4B800000.
  const Bytes c0{b.begin() + 96, b.begin() + 108};
  CAD_CHECK((c0 == Bytes{0x00, 0x00, 0x80, 0x3F, 0xCD, 0xCC, 0xCC, 0x3D, 0x00, 0x00, 0x80, 0x4B}));
  // Corner 1 starts with -2.5f = 0xC0200000.
  const Bytes c1x{b.begin() + 108, b.begin() + 112};
  CAD_CHECK((c1x == Bytes{0x00, 0x00, 0x20, 0xC0}));
  // Corner 2's y: 2.0f = 0x40000000.
  const Bytes c2y{b.begin() + 124, b.begin() + 128};
  CAD_CHECK((c2y == Bytes{0x00, 0x00, 0x00, 0x40}));
  CAD_CHECK(b[132] == 0 && b[133] == 0);
}

CAD_TEST(count_byte_order) {
  // A count whose two low bytes differ: 258 = 0x00000102 triangles, bytes 02 01 00 00.
  m::TriMesh x{{Point3{0, 0, 0}, Point3{1, 0, 0}, Point3{0, 1, 0}}, {}};
  for (int k = 0; k < 258; ++k) x.tris.push_back(Tri{0, 1, 2});
  const Bytes b = cad::io::stl_binary(x, "count");
  CAD_CHECK(b.size() == 84u + 50u * 258u);
  if (b.size() != 84u + 50u * 258u) return;
  CAD_CHECK(b[80] == 0x02 && b[81] == 0x01 && b[82] == 0 && b[83] == 0);
  for (std::size_t k = 0; k < 258; ++k)
    CAD_CHECK(triangle_is(b, k, Vec3{0, 0, 1}, x.points[0], x.points[1], x.points[2]));
}

CAD_TEST(header) {
  const m::TriMesh x;
  // Longer than 80: cut.
  std::string longer;
  for (int i = 0; i < 100; ++i) longer.push_back(static_cast<char>('A' + i % 26));
  Bytes b = cad::io::stl_binary(x, longer);
  CAD_CHECK(b.size() == 84u);
  for (std::size_t i = 0; i < 80 && i < b.size(); ++i) CAD_CHECK(b[i] == static_cast<std::uint8_t>(longer[i]));
  // Exactly 80.
  b = cad::io::stl_binary(x, std::string_view(longer).substr(0, 80));
  CAD_CHECK(b.size() == 84u);
  for (std::size_t i = 0; i < 80 && i < b.size(); ++i) CAD_CHECK(b[i] == static_cast<std::uint8_t>(longer[i]));
  // Zero bytes and high bytes inside the header are copied as they are; the rest is zero.
  const std::string odd{'a', '\0', 'b', static_cast<char>(0xFF), '\0'};
  b = cad::io::stl_binary(x, odd);
  CAD_CHECK(b.size() == 84u);
  if (b.size() != 84u) return;
  CAD_CHECK(b[0] == 'a' && b[1] == 0 && b[2] == 'b' && b[3] == 0xFF);
  for (std::size_t i = 4; i < 80; ++i) CAD_CHECK(b[i] == 0);
  CAD_CHECK(u32_at(b, 80) == 0u);
}

CAD_TEST(normals) {
  // Random tilted triangles far from the origin: the normal bit for bit by the fixed formula.
  std::mt19937 g(8401);
  const auto r = [&](double lo, double hi) { return lo + (hi - lo) * (static_cast<double>(g()) / 4294967296.0); };
  m::TriMesh x;
  for (int k = 0; k < 200; ++k) {
    const Point3 c{r(-1e3, 1e3), r(-1e3, 1e3), r(-1e3, 1e3)};
    x.points.push_back(c);
    x.points.push_back(c + Vec3{r(-5, 5), r(-5, 5), r(-5, 5)});
    x.points.push_back(c + Vec3{r(-5, 5), r(-5, 5), r(-5, 5)});
    const auto i = static_cast<std::uint32_t>(3 * k);
    x.tris.push_back(Tri{i, i + 1, i + 2});
  }
  // A collinear triangle and one with a repeated index: zero normals.
  const auto n0 = static_cast<std::uint32_t>(x.points.size());
  x.points.push_back(Point3{0, 0, 0});
  x.points.push_back(Point3{1, 1, 1});
  x.points.push_back(Point3{3, 3, 3});
  x.tris.push_back(Tri{n0, n0 + 1, n0 + 2});
  x.tris.push_back(Tri{n0 + 1, n0 + 1, 5});
  const Bytes b = cad::io::stl_binary(x, "normals");
  CAD_CHECK(b.size() == 84 + 50 * x.tris.size());
  if (b.size() != 84 + 50 * x.tris.size()) return;
  for (std::size_t k = 0; k < 200; ++k) {
    const Tri& t = x.tris[k];
    CAD_CHECK(triangle_is(b, k, normal_of(x.points[t[0]], x.points[t[1]], x.points[t[2]]), x.points[t[0]],
                          x.points[t[1]], x.points[t[2]]));
  }
  CAD_CHECK(triangle_is(b, 200, Vec3{0, 0, 0}, x.points[n0], x.points[n0 + 1], x.points[n0 + 2]));
  CAD_CHECK(triangle_is(b, 201, Vec3{0, 0, 0}, x.points[n0 + 1], x.points[n0 + 1], x.points[5]));
  // The zero normal is +0.0f, all bytes zero.
  for (std::size_t i = 0; i < 12; ++i) CAD_CHECK(b[84 + 50 * 200 + i] == 0);
}

CAD_TEST(unused_points_and_empty) {
  // Points 0 and 2 are unused; only the triangle's corners are written, in triangle order.
  const m::TriMesh x{{Point3{9, 9, 9}, Point3{0, 0, 0}, Point3{8, 8, 8}, Point3{0, 2, 0}, Point3{2, 0, 0}},
                     {Tri{1, 4, 3}}};
  const Bytes b = cad::io::stl_binary(x, "u");
  CAD_CHECK(b.size() == 134u);
  if (b.size() == 134u) CAD_CHECK(triangle_is(b, 0, Vec3{0, 0, 1}, x.points[1], x.points[4], x.points[3]));
  const Bytes e = cad::io::stl_binary(m::TriMesh{}, "");
  CAD_CHECK((e == Bytes(84, 0)));
}
