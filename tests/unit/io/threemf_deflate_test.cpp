// threemf_deflate_test.cpp — acceptance tests for T-421: the 3MF package is zip_deflate of its three
// parts (cad/io/threemf.hpp, cad/io/zip.hpp; D-062).
//
// - the package equals zip_deflate of the three parts in order, each unchanged;
// - a larger mesh's package is smaller than zip_store of the same parts, its model part deflated
//   (method 8 in its local header).
#include "cad/io/threemf.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/io/zip.hpp"
#include "cad/mesh/body_mesh.hpp"

namespace io = cad::io;
using cad::math::Point3;
using cad::mesh::TriMesh;

namespace {

std::vector<std::uint8_t> bytes(std::string_view s) { return std::vector<std::uint8_t>(s.begin(), s.end()); }

std::vector<io::ZipEntry> parts(const TriMesh& m) {
  const std::optional<std::string> model = io::threemf_model(m);
  if (!model.has_value()) return {};
  return {{"[Content_Types].xml", bytes(io::kThreeMfContentTypes)},
          {"_rels/.rels", bytes(io::kThreeMfRels)},
          {"3D/3dmodel.model", bytes(*model)}};
}

// A strip of n x n squares, two triangles each: a model part of some size.
TriMesh grid(std::uint32_t n) {
  TriMesh m;
  for (std::uint32_t j = 0; j <= n; ++j)
    for (std::uint32_t i = 0; i <= n; ++i) m.points.push_back(Point3{static_cast<double>(i), static_cast<double>(j), 0.0});
  for (std::uint32_t j = 0; j < n; ++j)
    for (std::uint32_t i = 0; i < n; ++i) {
      const std::uint32_t a = j * (n + 1) + i;
      m.tris.push_back({a, a + 1, a + n + 2});
      m.tris.push_back({a, a + n + 2, a + n + 1});
    }
  return m;
}

}  // namespace

CAD_TEST(package_is_zip_deflate_of_three_parts) {
  TriMesh m;
  m.points = {Point3{0.0, 0.0, 0.0}, Point3{10.0, 0.0, 0.0}, Point3{0.0, 10.0, 0.0}, Point3{0.0, 0.0, 10.0}};
  m.tris = {{0u, 2u, 1u}, {0u, 1u, 3u}, {0u, 3u, 2u}, {1u, 2u, 3u}};
  const std::vector<io::ZipEntry> e = parts(m);
  CAD_REQUIRE(e.size() == 3u);
  const std::optional<std::vector<std::uint8_t>> want = io::zip_deflate(std::span<const io::ZipEntry>(e.data(), e.size()));
  const std::optional<std::vector<std::uint8_t>> got = io::threemf(m);
  CAD_REQUIRE(want.has_value() && got.has_value());
  CAD_CHECK(*got == *want);
}

CAD_TEST(larger_mesh_is_smaller) {
  const TriMesh m = grid(30);
  const std::vector<io::ZipEntry> e = parts(m);
  CAD_REQUIRE(e.size() == 3u);
  const std::optional<std::vector<std::uint8_t>> got = io::threemf(m);
  const std::optional<std::vector<std::uint8_t>> stored = io::zip_store(std::span<const io::ZipEntry>(e.data(), e.size()));
  CAD_REQUIRE(got.has_value() && stored.has_value());
  CAD_CHECK(*got == *io::zip_deflate(std::span<const io::ZipEntry>(e.data(), e.size())));
  CAD_CHECK(got->size() * 3u < stored->size());
  // The first local header is "[Content_Types].xml"; the model part's is the third. Find it by name and
  // read its method field (offset 8 from the header): 8, deflated.
  const std::string name = "3D/3dmodel.model";
  bool found = false;
  for (std::size_t p = 0; p + 30 + name.size() <= got->size(); ++p) {
    if ((*got)[p] == 0x50 && (*got)[p + 1] == 0x4B && (*got)[p + 2] == 3 && (*got)[p + 3] == 4 &&
        std::string(got->begin() + static_cast<std::ptrdiff_t>(p + 30), got->begin() + static_cast<std::ptrdiff_t>(p + 30 + name.size())) == name) {
      found = (*got)[p + 8] == 8 && (*got)[p + 9] == 0;
      break;
    }
  }
  CAD_CHECK(found);
}
