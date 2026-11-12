// stl_read_test.cpp — acceptance tests for T-099: read_stl_binary in cad/io/stl_read.hpp.
//
// - a hand-built file of three triangles: points in order of first appearance, merged by bit pattern
//   (0.0 and -0.0 apart), a degenerate triangle kept, normals and attributes ignored (a NaN normal too);
// - round trips through stl_binary: the cube from mesh_polyhedron, and random meshes whose points are
//   exact in float32: every corner reads back as written, and points are shared;
// - errors: too short, size mismatch both ways and with a huge count, the first non-finite corner.
#include "cad/io/stl_read.hpp"
#include "cad_test.hpp"

#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <string_view>
#include <vector>

#include "cad/io/stl.hpp"
#include "cad/mesh/body_mesh.hpp"
#include "../topo/polyhedron_fixture.hpp"

namespace io = cad::io;
using cad::math::Point3;
using cad::mesh::TriMesh;

namespace {

void put_u32(std::vector<std::uint8_t>& b, std::uint32_t v) {
  for (int i = 0; i < 4; ++i) b.push_back(static_cast<std::uint8_t>((v >> (8 * i)) & 0xFFu));
}
void put_f32(std::vector<std::uint8_t>& b, float f) { put_u32(b, std::bit_cast<std::uint32_t>(f)); }

struct Tri {
  std::array<float, 3> n;
  std::array<std::array<float, 3>, 3> c;
  std::uint16_t attr;
};

std::vector<std::uint8_t> file(const std::vector<Tri>& tris, std::uint32_t count) {
  std::vector<std::uint8_t> b(80, 0x20);
  b[0] = 's';  // "solid..." header: still binary
  b[1] = 'o';
  b[2] = 'l';
  b[3] = 'i';
  b[4] = 'd';
  put_u32(b, count);
  for (const Tri& t : tris) {
    for (float f : t.n) put_f32(b, f);
    for (const auto& c : t.c)
      for (float f : c) put_f32(b, f);
    b.push_back(static_cast<std::uint8_t>(t.attr & 0xFFu));
    b.push_back(static_cast<std::uint8_t>(t.attr >> 8));
  }
  return b;
}

io::StlRead read(const std::vector<std::uint8_t>& b) {
  return io::read_stl_binary(std::span<const std::uint8_t>(b.data(), b.size()));
}

bool same(double a, double b) { return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b); }
bool same(Point3 a, Point3 b) { return same(a.x, b.x) && same(a.y, b.y) && same(a.z, b.z); }

bool empty_mesh(const io::StlRead& r) { return r.mesh.points.empty() && r.mesh.tris.empty(); }

std::uint64_t rng_state = 0x57A1ULL;
std::uint32_t rnd(std::uint32_t n) {
  rng_state = rng_state * 6364136223846793005ULL + 1442695040888963407ULL;
  return static_cast<std::uint32_t>((rng_state >> 33) % n);
}

}  // namespace

CAD_TEST(hand_built_file) {
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const std::vector<Tri> tris{
      {{0.0f, 0.0f, 1.0f}, {{{0.0f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}}}, 0},
      {{nan, nan, nan}, {{{1.0f, 0.0f, 0.0f}, {1.0f, 1.0f, 0.0f}, {0.0f, 1.0f, 0.0f}}}, 0xBEEF},
      // -0.0 is a different point from 0.0; a degenerate triangle (two equal corners) is kept.
      {{0.0f, 0.0f, 0.0f}, {{{-0.0f, 0.0f, 0.0f}, {0.5f, 0.25f, 0.125f}, {0.5f, 0.25f, 0.125f}}}, 7},
  };
  const io::StlRead r = read(file(tris, 3));
  CAD_REQUIRE(r.error == io::StlReadError::none);
  CAD_CHECK(r.triangle == 0u);
  const std::vector<Point3> want_pts{{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0},
                                     {1.0, 1.0, 0.0}, {-0.0, 0.0, 0.0}, {0.5, 0.25, 0.125}};
  CAD_REQUIRE(r.mesh.points.size() == want_pts.size());
  for (std::size_t i = 0; i < want_pts.size(); ++i) CAD_CHECK(same(r.mesh.points[i], want_pts[i]));
  const std::vector<std::array<std::uint32_t, 3>> want_tris{{0u, 1u, 2u}, {1u, 3u, 2u}, {4u, 5u, 5u}};
  CAD_CHECK(r.mesh.tris == want_tris);
  // No triangles: an empty mesh, and success.
  const io::StlRead e = read(file({}, 0));
  CAD_CHECK(e.error == io::StlReadError::none && empty_mesh(e));
}

CAD_TEST(float_values_exact) {
  // Values that are not round decimals: each float reads back as exactly that float.
  const float a = 0.1f, b = 1e-38f, c = 3.4e38f, d = -123456.78f, s = std::numeric_limits<float>::denorm_min();
  const std::vector<Tri> tris{{{0, 0, 0}, {{{a, b, c}, {d, s, -s}, {c, d, a}}}, 0}};
  const io::StlRead r = read(file(tris, 1));
  CAD_REQUIRE(r.error == io::StlReadError::none);
  CAD_REQUIRE(r.mesh.points.size() == 3u);
  CAD_CHECK(same(r.mesh.points[0], Point3{static_cast<double>(a), static_cast<double>(b), static_cast<double>(c)}));
  CAD_CHECK(same(r.mesh.points[1], Point3{static_cast<double>(d), static_cast<double>(s), static_cast<double>(-s)}));
  CAD_CHECK(same(r.mesh.points[2], Point3{static_cast<double>(c), static_cast<double>(d), static_cast<double>(a)}));
}

CAD_TEST(round_trip_cube) {
  const cad::mesh::MeshBuild mb = cad::mesh::mesh_polyhedron(topo_test::cube(1e-7));
  CAD_REQUIRE(mb.error == cad::mesh::MeshError::none);
  const std::vector<std::uint8_t> bytes = io::stl_binary(mb.mesh, "cube");
  const io::StlRead r = read(bytes);
  CAD_REQUIRE(r.error == io::StlReadError::none);
  CAD_CHECK(r.mesh.tris.size() == mb.mesh.tris.size());
  CAD_CHECK(r.mesh.points.size() == 8u);
  for (std::size_t t = 0; t < mb.mesh.tris.size(); ++t)
    for (int k = 0; k < 3; ++k)
      CAD_CHECK(same(r.mesh.points[r.mesh.tris[t][static_cast<std::size_t>(k)]],
                     mb.mesh.points[mb.mesh.tris[t][static_cast<std::size_t>(k)]]));
  // Writing what was read gives the same bytes.
  CAD_CHECK(io::stl_binary(r.mesh, "cube") == bytes);
}

CAD_TEST(round_trip_random) {
  for (int trial = 0; trial < 50; ++trial) {
    TriMesh m;
    const std::uint32_t np = 3 + rnd(40);
    for (std::uint32_t i = 0; i < np; ++i) {
      // Small integers over powers of two: exact in float32.
      m.points.push_back(Point3{static_cast<double>(static_cast<int>(rnd(200)) - 100) / 8.0,
                                static_cast<double>(static_cast<int>(rnd(200)) - 100) / 16.0,
                                static_cast<double>(rnd(1000)) / 4.0});
    }
    const std::uint32_t nt = rnd(300);
    for (std::uint32_t t = 0; t < nt; ++t) m.tris.push_back({rnd(np), rnd(np), rnd(np)});
    const std::vector<std::uint8_t> bytes = io::stl_binary(m, "random");
    const io::StlRead r = read(bytes);
    CAD_REQUIRE(r.error == io::StlReadError::none);
    CAD_REQUIRE(r.mesh.tris.size() == nt);
    // Expected points: first appearance of each distinct written corner (the generator can repeat
    // values, so compare by value here, which is the same as by bits for these non-zero-sign values
    // except 0.0, which the generator only makes positive).
    std::vector<Point3> want;
    std::vector<std::array<std::uint32_t, 3>> want_tris;
    for (const auto& tr : m.tris) {
      std::array<std::uint32_t, 3> ix{};
      for (int k = 0; k < 3; ++k) {
        const Point3 p = m.points[tr[static_cast<std::size_t>(k)]];
        std::uint32_t found = static_cast<std::uint32_t>(want.size());
        for (std::uint32_t i = 0; i < want.size(); ++i)
          if (same(want[i], p)) {
            found = i;
            break;
          }
        if (found == want.size()) want.push_back(p);
        ix[static_cast<std::size_t>(k)] = found;
      }
      want_tris.push_back(ix);
    }
    CAD_REQUIRE(r.mesh.points.size() == want.size());
    for (std::size_t i = 0; i < want.size(); ++i) CAD_CHECK(same(r.mesh.points[i], want[i]));
    CAD_CHECK(r.mesh.tris == want_tris);
    CAD_CHECK(io::stl_binary(r.mesh, "random") == bytes);
  }
}

CAD_TEST(errors) {
  using E = io::StlReadError;
  // Too short.
  for (std::size_t n : {std::size_t{0}, std::size_t{1}, std::size_t{80}, std::size_t{83}}) {
    const std::vector<std::uint8_t> b(n, 0);
    const io::StlRead r = read(b);
    CAD_CHECK(r.error == E::too_short && empty_mesh(r) && r.triangle == 0u);
  }
  const std::vector<Tri> two{{{0, 0, 0}, {{{0, 0, 0}, {1, 0, 0}, {0, 1, 0}}}, 0},
                             {{0, 0, 0}, {{{1, 0, 0}, {1, 1, 0}, {0, 1, 0}}}, 0}};
  // Count says 3 but 2 records; count says 1 but 2 records; a byte short; a byte extra; a huge count.
  for (std::uint32_t count : {3u, 1u, 0xFFFFFFFFu, 0x80000002u}) {  // 84 + 50 * 0x80000002 wraps to 184 in 32 bits
    const io::StlRead r = read(file(two, count));
    CAD_CHECK(r.error == E::size_mismatch && empty_mesh(r) && r.triangle == 0u);
  }
  std::vector<std::uint8_t> b = file(two, 2);
  b.pop_back();
  CAD_CHECK(read(b).error == E::size_mismatch);
  b = file(two, 2);
  b.push_back(0);
  CAD_CHECK(read(b).error == E::size_mismatch);
  // 84 bytes and a count of 0 is a valid empty file; a count of 0 with one record is not.
  CAD_CHECK(read(file({}, 0)).error == E::none);
  CAD_CHECK(read(file(two, 0)).error == E::size_mismatch);
  // Non-finite corners: the first one, by triangle.
  const float inf = std::numeric_limits<float>::infinity();
  const float nan = std::numeric_limits<float>::quiet_NaN();
  for (std::uint32_t bad_t = 0; bad_t < 3; ++bad_t) {
    for (int corner = 0; corner < 3; ++corner) {
      for (int axis = 0; axis < 3; ++axis) {
        std::vector<Tri> tris{two[0], two[1], two[0]};
        tris[bad_t].c[static_cast<std::size_t>(corner)][static_cast<std::size_t>(axis)] = (axis == 1) ? nan : -inf;
        if (bad_t < 2) tris[2].c[0][0] = inf;  // a later bad triangle does not win
        const io::StlRead r = read(file(tris, 3));
        CAD_CHECK(r.error == E::not_finite && r.triangle == bad_t && empty_mesh(r));
      }
    }
  }
}
