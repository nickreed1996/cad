// stl_ascii_test.cpp — acceptance tests for T-086: cad::io::stl_ascii in cad/io/stl.hpp, the text of
// an ASCII STL file for a TriMesh.
//
// - one triangle: the whole text, character for character;
// - numbers in their shortest float32 form, pinned by literals: 0.1, -2.5, 16777217 -> 16777216,
//   1e8 -> 1e+08, 1e-5 -> 1e-05, 1/3 -> 0.33333334, 1234.5, -0.0 -> -0, 0.5;
// - the name: empty (no space after solid/endsolid), and characters outside '!' .. '~' replaced by '_';
// - the cube fixture and random triangles far from the origin: every number read back with
//   std::from_chars is bit for bit the float32 stl_binary writes for the same mesh;
// - a degenerate triangle's normal is "0 0 0"; the empty mesh is two lines.
#include "cad/io/stl.hpp"
#include "cad/mesh/body_mesh.hpp"
#include "cad_test.hpp"
#include "../topo/polyhedron_fixture.hpp"

#include <array>
#include <bit>
#include <charconv>
#include <cstddef>
#include <cstdint>
#include <random>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

namespace m = cad::mesh;
using cad::math::Point3;
using cad::math::Vec3;
using Tri = std::array<std::uint32_t, 3>;

namespace {

const double kTol = 1e-7;

std::vector<std::string_view> lines(std::string_view s) {
  std::vector<std::string_view> r;
  while (!s.empty()) {
    const std::size_t k = s.find('\n');
    if (k == std::string_view::npos) {
      r.push_back(s);
      break;
    }
    r.push_back(s.substr(0, k));
    s.remove_prefix(k + 1);
  }
  return r;
}

// The numbers after `prefix` on a line, read with std::from_chars as float32; false if the line does
// not start with prefix or a number does not parse to the end of its token.
bool numbers(std::string_view line, std::string_view prefix, std::array<float, 3>& out) {
  if (line.substr(0, prefix.size()) != prefix) return false;
  line.remove_prefix(prefix.size());
  for (std::size_t i = 0; i < 3; ++i) {
    const std::size_t sp = line.find(' ');
    const std::string_view tok = line.substr(0, sp);
    const auto [ptr, ec] = std::from_chars(tok.data(), tok.data() + tok.size(), out[i]);
    if (ec != std::errc{} || ptr != tok.data() + tok.size()) return false;
    if (i < 2) {
      if (sp == std::string_view::npos) return false;
      line.remove_prefix(sp + 1);
    } else if (sp != std::string_view::npos) {
      return false;
    }
  }
  return true;
}

std::uint32_t u32_at(const std::vector<std::uint8_t>& b, std::size_t at) {
  return static_cast<std::uint32_t>(b[at]) | (static_cast<std::uint32_t>(b[at + 1]) << 8) |
         (static_cast<std::uint32_t>(b[at + 2]) << 16) | (static_cast<std::uint32_t>(b[at + 3]) << 24);
}

// Every number of the ASCII text of x equals, bit for bit, the float32 at the same place in the
// binary file of x; and the lines are laid out as the format says.
bool matches_binary(const m::TriMesh& x, const std::string& name) {
  const std::string text = cad::io::stl_ascii(x, name);
  const std::vector<std::uint8_t> bin = cad::io::stl_binary(x, "");
  const std::vector<std::string_view> ls = lines(text);
  if (ls.size() != 2 + 7 * x.tris.size()) return false;
  if (ls.front() != "solid " + name || ls.back() != "endsolid " + name) return false;
  for (std::size_t k = 0; k < x.tris.size(); ++k) {
    const std::size_t l0 = 1 + 7 * k, at = 84 + 50 * k;
    std::array<float, 3> v{};
    if (!numbers(ls[l0], "  facet normal ", v)) return false;
    for (std::size_t i = 0; i < 3; ++i)
      if (std::bit_cast<std::uint32_t>(v[i]) != u32_at(bin, at + 4 * i)) return false;
    if (ls[l0 + 1] != "    outer loop") return false;
    for (std::size_t c = 0; c < 3; ++c) {
      if (!numbers(ls[l0 + 2 + c], "      vertex ", v)) return false;
      for (std::size_t i = 0; i < 3; ++i)
        if (std::bit_cast<std::uint32_t>(v[i]) != u32_at(bin, at + 12 + 12 * c + 4 * i)) return false;
    }
    if (ls[l0 + 5] != "    endloop" || ls[l0 + 6] != "  endfacet") return false;
  }
  return true;
}

}  // namespace

CAD_TEST(one_triangle_exact) {
  const m::TriMesh x{{Point3{0, 0, 0}, Point3{1, 0, 0}, Point3{0, 1, 0}}, {Tri{0, 1, 2}}};
  CAD_CHECK(cad::io::stl_ascii(x, "part") ==
            "solid part\n"
            "  facet normal 0 0 1\n"
            "    outer loop\n"
            "      vertex 0 0 0\n"
            "      vertex 1 0 0\n"
            "      vertex 0 1 0\n"
            "    endloop\n"
            "  endfacet\n"
            "endsolid part\n");
}

CAD_TEST(shortest_numbers) {
  const m::TriMesh x{{Point3{0.1, -2.5, 16777217.0}, Point3{1e8, 1e-5, 1.0 / 3.0}, Point3{1234.5, -0.0, 0.5}},
                     {Tri{0, 1, 2}}};
  const std::string s = cad::io::stl_ascii(x, "n");
  CAD_CHECK(s.find("    outer loop\n"
                   "      vertex 0.1 -2.5 16777216\n"
                   "      vertex 1e+08 1e-05 0.33333334\n"
                   "      vertex 1234.5 -0 0.5\n"
                   "    endloop\n") != std::string::npos);
  CAD_CHECK(matches_binary(x, "n"));
}

CAD_TEST(names) {
  const m::TriMesh e;
  CAD_CHECK(cad::io::stl_ascii(e, "") == "solid\nendsolid\n");
  CAD_CHECK(cad::io::stl_ascii(e, "x") == "solid x\nendsolid x\n");
  const std::string odd{'m', 'y', ' ', 'p', '\t', 'a', '\n', static_cast<char>(0xFF), static_cast<char>(0x80),
                        '!', '~', static_cast<char>(0x7F), '\0', 'z'};
  CAD_CHECK(cad::io::stl_ascii(e, odd) == "solid my_p_a___!~__z\nendsolid my_p_a___!~__z\n");
}

CAD_TEST(cube_matches_binary) {
  const m::MeshBuild mb = m::mesh_polyhedron(topo_test::cube(kTol));
  CAD_CHECK(mb.error == m::MeshError::none);
  CAD_CHECK(matches_binary(mb.mesh, "cube"));
}

CAD_TEST(random_matches_binary) {
  std::mt19937 g(8601);
  const auto r = [&](double lo, double hi) { return lo + (hi - lo) * (static_cast<double>(g()) / 4294967296.0); };
  m::TriMesh x;
  for (int k = 0; k < 300; ++k) {
    const double scale = k % 3 == 0 ? 1e-3 : (k % 3 == 1 ? 1.0 : 1e5);
    const Point3 c{r(-1e3, 1e3) * scale, r(-1e3, 1e3) * scale, r(-1e3, 1e3) * scale};
    x.points.push_back(c);
    x.points.push_back(c + Vec3{r(-5, 5), r(-5, 5), r(-5, 5)} * scale);
    x.points.push_back(c + Vec3{r(-5, 5), r(-5, 5), r(-5, 5)} * scale);
    const auto i = static_cast<std::uint32_t>(3 * k);
    x.tris.push_back(Tri{i, i + 1, i + 2});
  }
  CAD_CHECK(matches_binary(x, "random"));
}

CAD_TEST(degenerate_and_empty) {
  const m::TriMesh x{{Point3{0, 0, 0}, Point3{1, 1, 1}, Point3{3, 3, 3}}, {Tri{0, 1, 2}, Tri{1, 1, 2}}};
  const std::string s = cad::io::stl_ascii(x, "d");
  const std::vector<std::string_view> ls = lines(s);
  CAD_CHECK(ls.size() == 16u);
  if (ls.size() == 16u) {
    CAD_CHECK(ls[1] == "  facet normal 0 0 0");
    CAD_CHECK(ls[8] == "  facet normal 0 0 0");
    CAD_CHECK(ls[11] == "      vertex 1 1 1");
    CAD_CHECK(ls[12] == "      vertex 3 3 3");
  }
  CAD_CHECK(matches_binary(x, "d"));
  CAD_CHECK(s.back() == '\n');
  CAD_CHECK(s.find('\r') == std::string::npos);
}
