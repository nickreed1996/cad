// obj_test.cpp — acceptance tests for T-102: obj_text in cad/io/obj.hpp.
//
// - a hand-built mesh: the exact text, an unused point still written, 1-based indices, the name line;
// - numbers: the shortest text that reads back as the same double (-0, denormals, large and small
//   exponents), and a round trip of random finite doubles through std::from_chars, bit for bit;
// - names: empty (no o line), characters outside '!' .. '~' replaced;
// - the cube from mesh_polyhedron: 8 v lines, 12 f lines, indices in range;
// - an empty mesh.
#include "cad/io/obj.hpp"
#include "cad_test.hpp"

#include <bit>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "cad/mesh/body_mesh.hpp"
#include "../topo/polyhedron_fixture.hpp"

namespace io = cad::io;
using cad::math::Point3;
using cad::mesh::TriMesh;

namespace {

std::vector<std::string_view> lines(std::string_view s) {
  std::vector<std::string_view> out;
  std::size_t start = 0;
  for (std::size_t i = 0; i < s.size(); ++i) {
    if (s[i] == '\n') {
      out.push_back(s.substr(start, i - start));
      start = i + 1;
    }
  }
  return out;
}

std::uint64_t rng_state = 0x0B1ECAFEULL;
std::uint64_t rnd64() {
  rng_state = rng_state * 6364136223846793005ULL + 1442695040888963407ULL;
  const std::uint64_t hi = rng_state >> 32;
  rng_state = rng_state * 6364136223846793005ULL + 1442695040888963407ULL;
  return (hi << 32) | (rng_state >> 32);
}

bool same(double a, double b) { return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b); }

}  // namespace

CAD_TEST(hand_built_mesh) {
  TriMesh m;
  m.points = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0.1, -0.0, 1e300}, {5e-324, 2.5, -7}};
  m.tris = {{0u, 1u, 2u}, {1u, 3u, 2u}};
  const std::string want =
      "o my_part\n"
      "v 0 0 0\n"
      "v 1 0 0\n"
      "v 0 1 0\n"
      "v 0.1 -0 1e+300\n"
      "v 5e-324 2.5 -7\n"
      "f 1 2 3\n"
      "f 2 4 3\n";
  CAD_CHECK(io::obj_text(m, "my part") == want);
  // Without a name there is no o line.
  CAD_CHECK(io::obj_text(m, "") == want.substr(10));
}

CAD_TEST(numbers_shortest_round_trip) {
  TriMesh m;
  m.points = {{1.0 / 3.0, 123456789012345680.0, 1e16}, {123456.0, 0.000123, -1e-300}, {100.0, 1e21, 2.0e-308}};
  const std::string text = io::obj_text(m, "");
  const std::vector<std::string_view> ls = lines(text);
  CAD_REQUIRE(ls.size() == 3u);
  CAD_CHECK(ls[0] == "v 0.3333333333333333 123456789012345680 1e+16");
  CAD_CHECK(ls[1] == "v 123456 0.000123 -1e-300");
  CAD_CHECK(ls[2] == "v 100 1e+21 2e-308");
}

CAD_TEST(random_doubles_round_trip) {
  TriMesh m;
  while (m.points.size() < 3000) {
    double c[3];
    for (double& x : c) {
      do {
        x = std::bit_cast<double>(rnd64());
      } while (!std::isfinite(x));
    }
    m.points.push_back(Point3{c[0], c[1], c[2]});
  }
  const std::string text = io::obj_text(m, "r");
  const std::vector<std::string_view> ls = lines(text);
  CAD_REQUIRE(ls.size() == 1u + m.points.size());
  CAD_CHECK(ls[0] == "o r");
  for (std::size_t i = 0; i < m.points.size(); ++i) {
    const std::string_view l = ls[i + 1];
    CAD_REQUIRE(l.size() > 2u && l.substr(0, 2) == "v ");
    const char* p = l.data() + 2;
    const char* end = l.data() + l.size();
    double got[3] = {0, 0, 0};
    for (int k = 0; k < 3; ++k) {
      const std::from_chars_result r = std::from_chars(p, end, got[k]);
      CAD_REQUIRE(r.ec == std::errc{});
      p = r.ptr;
      if (k < 2) {
        CAD_REQUIRE(p < end && *p == ' ');
        ++p;
      }
    }
    CAD_CHECK(p == end);
    CAD_CHECK(same(got[0], m.points[i].x) && same(got[1], m.points[i].y) && same(got[2], m.points[i].z));
  }
}

CAD_TEST(names) {
  TriMesh m;
  CAD_CHECK(io::obj_text(m, "").empty());
  CAD_CHECK(io::obj_text(m, "a b\tc\x80~!") == "o a_b_c_~!\n");
  CAD_CHECK(io::obj_text(m, std::string_view("x\0y", 3)) == "o x_y\n");
}

CAD_TEST(cube) {
  const cad::mesh::MeshBuild mb = cad::mesh::mesh_polyhedron(topo_test::cube(1e-7));
  CAD_REQUIRE(mb.error == cad::mesh::MeshError::none);
  const std::string text = io::obj_text(mb.mesh, "cube");
  CAD_REQUIRE(!text.empty() && text.back() == '\n');
  const std::vector<std::string_view> ls = lines(text);
  CAD_REQUIRE(ls.size() == 1u + 8u + 12u);
  CAD_CHECK(ls[0] == "o cube");
  for (std::size_t i = 1; i <= 8; ++i) CAD_CHECK(ls[i].substr(0, 2) == "v ");
  for (std::size_t t = 0; t < 12; ++t) {
    const std::string_view l = ls[9 + t];
    std::string want = "f";
    for (const std::uint32_t k : mb.mesh.tris[t]) want += " " + std::to_string(k + 1u);
    CAD_CHECK(l == want);
  }
}
