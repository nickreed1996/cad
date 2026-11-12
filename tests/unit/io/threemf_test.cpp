// threemf_test.cpp — acceptance tests for T-095: the 3MF writer in cad/io/threemf.hpp.
//
// - the two fixed parts, byte for byte;
// - the model text of a small mesh, byte for byte (numbers chosen to exercise the shortest-text rule);
// - the package equals zip_store of the three parts in order;
// - random meshes: every number reads back as exactly the double written (sign of zero included), the
//   triangles read back, and every number uses only the characters 3MF's ST_Number allows;
// - a cube from mesh_polyhedron;
// - errors: no triangles, a non-finite coordinate anywhere.
#include "cad/io/threemf.hpp"
#include "cad_test.hpp"

#include <array>
#include <bit>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/io/zip.hpp"
#include "cad/mesh/body_mesh.hpp"
#include "../topo/polyhedron_fixture.hpp"

namespace io = cad::io;
using cad::math::Point3;
using cad::mesh::TriMesh;

namespace {

std::vector<std::uint8_t> bytes(std::string_view s) {
  std::vector<std::uint8_t> v;
  for (char ch : s) v.push_back(static_cast<std::uint8_t>(static_cast<unsigned char>(ch)));
  return v;
}

// The values of attribute `key` (e.g. ` x="`) on every line that starts with `prefix`, in order.
std::vector<std::string> attrs(const std::string& text, std::string_view prefix, std::string_view key) {
  std::vector<std::string> out;
  std::size_t pos = 0;
  while (pos < text.size()) {
    std::size_t eol = text.find('\n', pos);
    if (eol == std::string::npos) eol = text.size();
    const std::string_view line(text.data() + pos, eol - pos);
    if (line.substr(0, prefix.size()) == prefix) {
      const std::size_t k = line.find(key);
      if (k != std::string_view::npos) {
        const std::size_t b = k + key.size();
        const std::size_t e = line.find('"', b);
        out.emplace_back(line.substr(b, e - b));
      }
    }
    pos = eol + 1;
  }
  return out;
}

bool st_number_chars(const std::string& s) {
  if (s.empty()) return false;
  for (char c : s) {
    const bool ok = (c >= '0' && c <= '9') || c == '-' || c == '+' || c == '.' || c == 'e';
    if (!ok) return false;
  }
  return true;
}

bool same_double(double a, double b) { return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b); }

struct SplitMix {
  std::uint64_t s;
  std::uint64_t next() {
    std::uint64_t z = (s += 0x9E3779B97F4A7C15ULL);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31);
  }
};

double random_double(SplitMix& g) {
  switch (g.next() % 4u) {
    case 0: {  // any finite bit pattern (subnormals, huge, tiny)
      double d;
      do {
        d = std::bit_cast<double>(g.next());
      } while (!std::isfinite(d));
      return d;
    }
    case 1:
      return static_cast<double>(static_cast<std::int64_t>(g.next() % 2001u) - 1000) / 8.0;
    case 2:
      return static_cast<double>(g.next() % 1000000u) * 0.001 - 500.0;
    default:
      return (g.next() & 1u) != 0u ? 0.0 : -0.0;
  }
}

}  // namespace

CAD_TEST(fixed_parts) {
  CAD_CHECK(io::kThreeMfContentTypes ==
            "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
            "<Types xmlns=\"http://schemas.openxmlformats.org/package/2006/content-types\">"
            "<Default Extension=\"rels\" ContentType=\"application/vnd.openxmlformats-package.relationships+xml\"/>"
            "<Default Extension=\"model\" ContentType=\"application/vnd.ms-package.3dmanufacturing-3dmodel+xml\"/>"
            "</Types>\n");
  CAD_CHECK(io::kThreeMfRels ==
            "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
            "<Relationships xmlns=\"http://schemas.openxmlformats.org/package/2006/relationships\">"
            "<Relationship Target=\"/3D/3dmodel.model\" Id=\"rel0\" "
            "Type=\"http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel\"/>"
            "</Relationships>\n");
}

CAD_TEST(exact_model_text) {
  TriMesh m;
  m.points = {Point3{0.0, 0.0, 0.0}, Point3{1.0, 0.0, 0.0}, Point3{0.1, 2.0, -0.0},
              Point3{1e20, -2.5, 123456.789}, Point3{7.0, 8.0, 9.0}};
  m.tris = {{0u, 1u, 2u}, {0u, 2u, 3u}, {1u, 3u, 2u}, {0u, 3u, 1u}};
  const std::string want =
      "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
      "<model unit=\"millimeter\" xml:lang=\"en-US\" "
      "xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\">\n"
      " <resources>\n"
      "  <object id=\"1\" type=\"model\">\n"
      "   <mesh>\n"
      "    <vertices>\n"
      "     <vertex x=\"0\" y=\"0\" z=\"0\"/>\n"
      "     <vertex x=\"1\" y=\"0\" z=\"0\"/>\n"
      "     <vertex x=\"0.1\" y=\"2\" z=\"-0\"/>\n"
      "     <vertex x=\"1e+20\" y=\"-2.5\" z=\"123456.789\"/>\n"
      "     <vertex x=\"7\" y=\"8\" z=\"9\"/>\n"
      "    </vertices>\n"
      "    <triangles>\n"
      "     <triangle v1=\"0\" v2=\"1\" v3=\"2\"/>\n"
      "     <triangle v1=\"0\" v2=\"2\" v3=\"3\"/>\n"
      "     <triangle v1=\"1\" v2=\"3\" v3=\"2\"/>\n"
      "     <triangle v1=\"0\" v2=\"3\" v3=\"1\"/>\n"
      "    </triangles>\n"
      "   </mesh>\n"
      "  </object>\n"
      " </resources>\n"
      " <build>\n"
      "  <item objectid=\"1\"/>\n"
      " </build>\n"
      "</model>\n";
  const std::optional<std::string> t = io::threemf_model(m);
  CAD_REQUIRE(t.has_value());
  CAD_CHECK(*t == want);
}

CAD_TEST(package_is_three_parts_in_order) {
  TriMesh m;
  m.points = {Point3{0.0, 0.0, 0.0}, Point3{10.0, 0.0, 0.0}, Point3{0.0, 10.0, 0.0}, Point3{0.0, 0.0, 10.0}};
  m.tris = {{0u, 2u, 1u}, {0u, 1u, 3u}, {0u, 3u, 2u}, {1u, 2u, 3u}};
  const std::optional<std::string> model = io::threemf_model(m);
  CAD_REQUIRE(model.has_value());
  const std::vector<io::ZipEntry> e{
      {"[Content_Types].xml", bytes(io::kThreeMfContentTypes)},
      {"_rels/.rels", bytes(io::kThreeMfRels)},
      {"3D/3dmodel.model", bytes(*model)},
  };
  const std::optional<std::vector<std::uint8_t>> want = io::zip_store(std::span<const io::ZipEntry>(e.data(), e.size()));
  CAD_REQUIRE(want.has_value());
  const std::optional<std::vector<std::uint8_t>> got = io::threemf(m);
  CAD_REQUIRE(got.has_value());
  CAD_CHECK(*got == *want);
}

CAD_TEST(random_meshes_read_back) {
  SplitMix g{0x3333F00DULL};
  for (int trial = 0; trial < 80; ++trial) {
    TriMesh m;
    const std::size_t np = 3 + static_cast<std::size_t>(g.next() % 60u);
    const std::size_t nt = 1 + static_cast<std::size_t>(g.next() % 80u);
    for (std::size_t i = 0; i < np; ++i) m.points.push_back(Point3{random_double(g), random_double(g), random_double(g)});
    for (std::size_t i = 0; i < nt; ++i) {
      m.tris.push_back({static_cast<std::uint32_t>(g.next() % np), static_cast<std::uint32_t>(g.next() % np),
                        static_cast<std::uint32_t>(g.next() % np)});
    }
    const std::optional<std::string> t = io::threemf_model(m);
    CAD_REQUIRE(t.has_value());
    const std::vector<std::string> xs = attrs(*t, "     <vertex ", " x=\"");
    const std::vector<std::string> ys = attrs(*t, "     <vertex ", " y=\"");
    const std::vector<std::string> zs = attrs(*t, "     <vertex ", " z=\"");
    CAD_REQUIRE(xs.size() == np && ys.size() == np && zs.size() == np);
    for (std::size_t i = 0; i < np; ++i) {
      const std::array<const std::string*, 3> txt{&xs[i], &ys[i], &zs[i]};
      const std::array<double, 3> val{m.points[i].x, m.points[i].y, m.points[i].z};
      for (std::size_t k = 0; k < 3; ++k) {
        CAD_CHECK(st_number_chars(*txt[k]));
        double back = 0.0;
        const std::from_chars_result r = std::from_chars(txt[k]->data(), txt[k]->data() + txt[k]->size(), back);
        CAD_CHECK(r.ec == std::errc{} && r.ptr == txt[k]->data() + txt[k]->size());
        CAD_CHECK(same_double(back, val[k]));
        // Shortest: the text is what to_chars writes.
        char buf[64];
        const std::to_chars_result w = std::to_chars(buf, buf + 64, val[k]);
        CAD_CHECK(*txt[k] == std::string(buf, w.ptr));
      }
    }
    const std::vector<std::string> v1 = attrs(*t, "     <triangle ", " v1=\"");
    const std::vector<std::string> v2 = attrs(*t, "     <triangle ", " v2=\"");
    const std::vector<std::string> v3 = attrs(*t, "     <triangle ", " v3=\"");
    CAD_REQUIRE(v1.size() == nt && v2.size() == nt && v3.size() == nt);
    for (std::size_t i = 0; i < nt; ++i) {
      CAD_CHECK(v1[i] == std::to_string(m.tris[i][0]));
      CAD_CHECK(v2[i] == std::to_string(m.tris[i][1]));
      CAD_CHECK(v3[i] == std::to_string(m.tris[i][2]));
    }
    CAD_CHECK(io::threemf(m).has_value());
  }
  // Large indices are written in full.
  TriMesh big;
  big.points.assign(4000001u, Point3{1.0, 2.0, 3.0});
  big.tris = {{4000000u, 3999999u, 1234567u}};
  const std::optional<std::string> t = io::threemf_model(big);
  CAD_REQUIRE(t.has_value());
  CAD_CHECK(t->find("     <triangle v1=\"4000000\" v2=\"3999999\" v3=\"1234567\"/>\n") != std::string::npos);
}

CAD_TEST(cube_from_mesh_polyhedron) {
  const cad::topo::Body b = topo_test::cube(1e-7);
  const cad::mesh::MeshBuild mb = cad::mesh::mesh_polyhedron(b);
  CAD_REQUIRE(mb.error == cad::mesh::MeshError::none);
  const std::optional<std::string> t = io::threemf_model(mb.mesh);
  CAD_REQUIRE(t.has_value());
  CAD_CHECK(attrs(*t, "     <vertex ", " x=\"").size() == 8u);
  CAD_CHECK(attrs(*t, "     <triangle ", " v1=\"").size() == 12u);
  CAD_CHECK(io::threemf(mb.mesh).has_value());
}

CAD_TEST(errors) {
  TriMesh m;
  m.points = {Point3{0.0, 0.0, 0.0}, Point3{1.0, 0.0, 0.0}, Point3{0.0, 1.0, 0.0}};
  CAD_CHECK(!io::threemf_model(m).has_value());  // no triangles
  CAD_CHECK(!io::threemf(m).has_value());
  m.tris = {{0u, 1u, 2u}};
  CAD_CHECK(io::threemf_model(m).has_value());
  const double bad[3] = {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity(),
                         -std::numeric_limits<double>::infinity()};
  for (const double x : bad) {
    for (std::size_t p = 0; p < 3; ++p) {
      for (int k = 0; k < 3; ++k) {
        TriMesh n = m;
        if (k == 0) n.points[p].x = x;
        if (k == 1) n.points[p].y = x;
        if (k == 2) n.points[p].z = x;
        CAD_CHECK(!io::threemf_model(n).has_value());
        CAD_CHECK(!io::threemf(n).has_value());
      }
    }
  }
  // A non-finite point that no triangle uses still refuses: every point is written.
  TriMesh u = m;
  u.points.push_back(Point3{0.0, std::numeric_limits<double>::infinity(), 0.0});
  CAD_CHECK(!io::threemf_model(u).has_value());
}
