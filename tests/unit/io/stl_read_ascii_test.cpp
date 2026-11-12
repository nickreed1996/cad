// stl_read_ascii_test.cpp — acceptance tests for T-104: read_stl_ascii in cad/io/stl_read_ascii.hpp.
//
// - a hand-written file: any whitespace between tokens (tabs, CRLF, several spaces), names with
//   spaces, normals ignored (NaN and infinite ones too), points merged by float32 bits in order of
//   first appearance, a degenerate triangle kept;
// - round trips through stl_ascii: the same mesh as read_stl_binary(stl_binary(m)), bit for bit, for
//   the cube and random meshes, and numbers that are not round decimals;
// - errors with the line of the offending token: every keyword missing or misspelt, end of text in each
//   place, bad numbers, non-finite corners, text after endsolid; the mesh is empty on any error.
#include "cad/io/stl_read_ascii.hpp"
#include "cad_test.hpp"

#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/io/stl.hpp"
#include "cad/io/stl_read.hpp"
#include "cad/mesh/body_mesh.hpp"
#include "../topo/polyhedron_fixture.hpp"

namespace io = cad::io;
using cad::math::Point3;
using cad::mesh::TriMesh;
using E = io::StlTextError;

namespace {

bool same(double a, double b) { return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b); }
bool same(Point3 a, Point3 b) { return same(a.x, b.x) && same(a.y, b.y) && same(a.z, b.z); }
bool same(const TriMesh& a, const TriMesh& b) {
  if (a.points.size() != b.points.size() || a.tris != b.tris) return false;
  for (std::size_t i = 0; i < a.points.size(); ++i)
    if (!same(a.points[i], b.points[i])) return false;
  return true;
}

bool fails(std::string_view text, E e, std::uint32_t line) {
  const io::StlTextRead r = io::read_stl_ascii(text);
  return r.error == e && r.line == line && r.mesh.points.empty() && r.mesh.tris.empty();
}

std::uint64_t rng_state = 0xA5C11ULL;
std::uint32_t rnd(std::uint32_t n) {
  rng_state = rng_state * 6364136223846793005ULL + 1442695040888963407ULL;
  return static_cast<std::uint32_t>((rng_state >> 33) % n);
}

// One facet, in the layout stl_ascii writes, with the given corner text.
std::string facet(std::string_view a, std::string_view b, std::string_view c) {
  return std::string("  facet normal 0 0 1\n    outer loop\n      vertex ") + std::string(a) + "\n      vertex " +
         std::string(b) + "\n      vertex " + std::string(c) + "\n    endloop\n  endfacet\n";
}

}  // namespace

CAD_TEST(hand_written) {
  const std::string text =
      "solid my part  with spaces\r\n"
      "facet normal nan inf -inf\r\n"
      "\touter   loop\r\n"
      "vertex 0 0 0\r\n vertex 1 0 0 vertex 0 1 0\r\n"  // two vertices on one line
      "endloop endfacet\r\n"
      "facet normal 0 0 0 outer loop\n"
      "vertex 1 0 0\nvertex 1.0 1 0\nvertex 0e0 1 0\n"
      "endloop\nendfacet\n"
      "facet normal 0 0 0 outer loop\n"
      "vertex -0 0 0\nvertex 0.5 0.25 0.125\nvertex 0.5 0.25 0.125\n"  // -0 apart from 0; degenerate kept
      "endloop\nendfacet\n"
      "endsolid my part\r\n";
  const io::StlTextRead r = io::read_stl_ascii(text);
  CAD_REQUIRE(r.error == E::none);
  CAD_CHECK(r.line == 0u);
  const std::vector<Point3> want_pts{{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {1, 1, 0}, {-0.0, 0, 0}, {0.5, 0.25, 0.125}};
  CAD_REQUIRE(r.mesh.points.size() == want_pts.size());
  for (std::size_t i = 0; i < want_pts.size(); ++i) CAD_CHECK(same(r.mesh.points[i], want_pts[i]));
  const std::vector<std::array<std::uint32_t, 3>> want_tris{{0u, 1u, 2u}, {1u, 3u, 2u}, {4u, 5u, 5u}};
  CAD_CHECK(r.mesh.tris == want_tris);
  // No facets; endsolid with no name and no final newline; a bare "solid".
  for (std::string_view t : {"solid\nendsolid\n", "solid x\nendsolid", "solid\nendsolid x\n\n  \t\n"}) {
    const io::StlTextRead e = io::read_stl_ascii(t);
    CAD_CHECK(e.error == E::none && e.mesh.points.empty() && e.mesh.tris.empty());
  }
}

CAD_TEST(name_line_is_skipped) {
  // Everything after "solid" up to the end of its line is the name, even words that look like keywords.
  const std::string text = "solid facet endsolid vertex\n" + facet("0 0 0", "1 0 0", "0 1 0") + "endsolid\n";
  const io::StlTextRead r = io::read_stl_ascii(text);
  CAD_CHECK(r.error == E::none && r.mesh.tris.size() == 1u);
  // And after endsolid.
  CAD_CHECK(io::read_stl_ascii("solid\nendsolid facet garbage 1 2 3\n").error == E::none);
}

CAD_TEST(round_trip_cube) {
  const cad::mesh::MeshBuild mb = cad::mesh::mesh_polyhedron(topo_test::cube(1e-7));
  CAD_REQUIRE(mb.error == cad::mesh::MeshError::none);
  const io::StlTextRead r = io::read_stl_ascii(io::stl_ascii(mb.mesh, "cube"));
  CAD_REQUIRE(r.error == E::none);
  const std::vector<std::uint8_t> bin = io::stl_binary(mb.mesh, "cube");
  const io::StlRead rb = io::read_stl_binary(std::span<const std::uint8_t>(bin.data(), bin.size()));
  CAD_REQUIRE(rb.error == io::StlReadError::none);
  CAD_CHECK(same(r.mesh, rb.mesh));
  CAD_CHECK(r.mesh.points.size() == 8u && r.mesh.tris.size() == 12u);
}

CAD_TEST(round_trip_random) {
  for (int trial = 0; trial < 40; ++trial) {
    TriMesh m;
    const std::uint32_t np = 3 + rnd(30);
    for (std::uint32_t i = 0; i < np; ++i) {
      // Values that are not round decimals, and float32 rounding of doubles: the text is the float32.
      m.points.push_back(Point3{static_cast<double>(rnd(2000000)) / 7.0 - 100000.0,
                                static_cast<double>(rnd(1000)) * 1e-30, -static_cast<double>(rnd(100)) * 1e30});
    }
    const std::uint32_t nt = rnd(200);
    for (std::uint32_t t = 0; t < nt; ++t) m.tris.push_back({rnd(np), rnd(np), rnd(np)});
    const io::StlTextRead r = io::read_stl_ascii(io::stl_ascii(m, "random mesh"));
    CAD_REQUIRE(r.error == E::none);
    const std::vector<std::uint8_t> bin = io::stl_binary(m, "random");
    const io::StlRead rb = io::read_stl_binary(std::span<const std::uint8_t>(bin.data(), bin.size()));
    CAD_REQUIRE(rb.error == io::StlReadError::none);
    CAD_CHECK(same(r.mesh, rb.mesh));
  }
}

CAD_TEST(syntax_errors) {
  // Not starting with the token "solid".
  CAD_CHECK(fails("", E::syntax, 1));
  CAD_CHECK(fails("\n\n", E::syntax, 3));
  CAD_CHECK(fails("SOLID x\nendsolid\n", E::syntax, 1));
  CAD_CHECK(fails("solidx\nendsolid\n", E::syntax, 1));
  CAD_CHECK(fails("\n  facet normal", E::syntax, 2));
  // End of text before endsolid: the line is the last line (one past the final newline).
  CAD_CHECK(fails("solid x\n", E::syntax, 2));
  CAD_CHECK(fails("solid x", E::syntax, 1));
  // "solid endsolid" is a solid named "endsolid" with no end.
  CAD_CHECK(fails("solid endsolid", E::syntax, 1));
  CAD_CHECK(fails("solid x\n" + facet("0 0 0", "1 0 0", "0 1 0"), E::syntax, 9));
  // Each keyword misspelt in turn: line of the bad token.
  const std::string good = "solid s\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nvertex 0 1 0\n"
                           "endloop\nendfacet\nendsolid s\n";
  CAD_REQUIRE(io::read_stl_ascii(good).error == E::none);
  struct Bad {
    std::string_view from, to;
    std::uint32_t line;
  };
  for (const Bad& b : {Bad{"facet", "facets", 2}, Bad{"normal", "norm", 2}, Bad{"outer", "Outer", 3},
                       Bad{"loop", "lop", 3}, Bad{"vertex 1", "vertx 1", 5}, Bad{"endloop", "end loop", 7},
                       Bad{"endfacet", "endfacet2", 8}, Bad{"endsolid", "end", 9}}) {
    std::string t = good;
    t.replace(t.find(b.from), b.from.size(), b.to);
    CAD_CHECK(fails(t, E::syntax, b.line));
  }
  // A missing number: the next keyword is not a number (bad_number), or the text ends (syntax).
  CAD_CHECK(fails("solid\nfacet normal 0 0\nouter loop", E::bad_number, 3));
  CAD_CHECK(fails("solid\nfacet normal 0 0 1 outer loop vertex 1 2", E::syntax, 2));
  // Two vertices only.
  CAD_CHECK(fails("solid\nfacet normal 0 0 1 outer loop\nvertex 0 0 0\nvertex 1 0 0\nendloop\nendfacet\nendsolid\n",
                  E::syntax, 5));
  // Anything after the endsolid line.
  CAD_CHECK(fails("solid\nendsolid\nsolid\nendsolid\n", E::syntax, 3));
  CAD_CHECK(fails("solid\nendsolid x\n\n\n  x", E::syntax, 5));
}

CAD_TEST(number_errors) {
  const auto with = [](std::string_view v) {
    return "solid t\n" + facet("0 0 0", "1 0 0", "0 1 0") + facet("0 0 0", v, "0 1 0") + "endsolid t\n";
  };
  CAD_REQUIRE(io::read_stl_ascii(with("1 0 0")).error == E::none);
  // The second facet's second vertex is on line 2 + 7 + 3 = 12.
  for (std::string_view v : {"1.0.0 0 0", "abc 0 0", "1 0x10 0", "1 0 +1", "1 0 1e", "1 0 1e39", "1 0 -3.5e+40",
                             "1,0 0 0", "1 . 0"}) {
    CAD_CHECK(fails(with(v), E::bad_number, 12));
  }
  for (std::string_view v : {"inf 0 0", "1 -inf 0", "1 0 nan", "1 0 infinity", "1 NaN 0"}) {
    CAD_CHECK(fails(with(v), E::not_finite, 12));
  }
  // The first error in text order wins: a bad number in a normal before a non-finite corner.
  CAD_CHECK(fails("solid\nfacet normal 0 0 x outer loop vertex inf 0 0", E::bad_number, 2));
  CAD_CHECK(fails("solid\nfacet normal 0 0 1 outer loop vertex nan 0 0\nvertex 1 0 q", E::not_finite, 2));
  // Normals may be any float, but must be numbers.
  CAD_CHECK(fails("solid\nfacet normal 0 zero 1", E::bad_number, 2));
}
