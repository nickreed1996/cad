// raster_shared_edge_test.cpp — acceptance tests for T-422: raster_triangle evaluates a shared edge the
// same way from both triangles, so a pixel centre on it is drawn by exactly one of them, never by
// neither and never by both (cad/mesh/raster.hpp; D-058 point 3 and its 2026-11-30 note).
//
// Found 2026-11-30: a crack of outline pixels in the top view of SPEC §0's bracket. The plate's corner
// projects to whole pixel coordinates, and a tessellated face's edge leaves it at 45 degrees, so pixel
// centres lie on that edge; its far end comes from cos and sin and is not exact, and the edge value
// computed from one end in one triangle and from the other end in the other is not the exact negative,
// so both triangles can refuse a centre (a crack) or both take it.
//
// Here: convex quads split along the diagonal A -> C, A on whole coordinates, C at a rational slope
// (1:1, 1:2, 1:0, ...) computed with cos and sin, B and D well to either side. Every centre on the
// exact line from A toward C, strictly between them, must be drawn (it is inside the quad), and the two
// triangles drawn alone must write together exactly as many pixels as drawn into one image.
#include "cad/mesh/raster.hpp"
#include "cad_test.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace m = cad::mesh;

namespace {

constexpr std::array<std::uint8_t, 3> kWhite{255, 255, 255};
constexpr std::array<std::uint8_t, 3> kGrey{120, 120, 120};
constexpr std::uint32_t kSide = 160;

bool drawn(const m::Image& im, std::size_t p) { return im.depth[p] < 1e300; }

}  // namespace

CAD_TEST(diagonals_through_pixel_centres) {
  const double dirs[][2] = {{1, 1}, {-1, 1}, {1, -1}, {-1, -1}, {1, 2}, {2, 1},
                            {-1, 2}, {2, -1}, {1, 0}, {0, 1}, {3, 1}, {1, 3}};
  std::size_t missing = 0, twice = 0, on_line = 0, quads = 0;
  for (int s = 0; s < 60; ++s) {
    for (const auto& d : dirs) {
      const double ax = 20.0 + (s % 7), ay = 30.0 + (s % 5);
      const double t = std::atan2(d[1], d[0]);
      const double len = 40.0 + 1.37 * s;
      const m::RasterPoint a{ax, ay, 0.0};
      const m::RasterPoint c{ax + len * std::cos(t), ay + len * std::sin(t), 0.0};
      const double nx = -std::sin(t), ny = std::cos(t);
      const double mx = (a.x + c.x) / 2.0, my = (a.y + c.y) / 2.0;
      const m::RasterPoint b{mx + 9.3 * nx, my + 9.3 * ny, 0.0};
      const m::RasterPoint dd{mx - 7.1 * nx, my - 7.1 * ny, 0.0};
      m::Image one = m::make_image(kSide, kSide, kWhite);
      m::Image two = m::make_image(kSide, kSide, kWhite);
      m::Image all = m::make_image(kSide, kSide, kWhite);
      const std::size_t sum = m::raster_triangle(one, a, b, c, kGrey) + m::raster_triangle(two, a, c, dd, kGrey);
      m::raster_triangle(all, a, b, c, kGrey);
      m::raster_triangle(all, a, c, dd, kGrey);
      std::size_t union_count = 0;
      for (std::size_t p = 0; p < all.depth.size(); ++p)
        if (drawn(all, p)) ++union_count;
      twice += sum - union_count;
      // Centres on the exact line from (ax, ay) in direction d (integer arithmetic on the doubled
      // coordinates), strictly between A and C.
      const double dl = std::sqrt(d[0] * d[0] + d[1] * d[1]);
      for (std::uint32_t j = 0; j < kSide; ++j)
        for (std::uint32_t i = 0; i < kSide; ++i) {
          const double sx = i + 0.5 - ax, sy = j + 0.5 - ay;  // exact: halves of small integers
          const double cross = sx * d[1] - sy * d[0];
          if (cross < 0.0 || cross > 0.0) continue;
          const double along = (sx * d[0] + sy * d[1]) / dl;
          if (!(along > 1e-6) || !(along < len - 1e-6)) continue;
          ++on_line;
          if (!drawn(all, std::size_t{j} * kSide + i)) ++missing;
        }
      ++quads;
    }
  }
  CAD_CHECK(quads == 720u);
  CAD_CHECK(on_line > 10000u);
  CAD_CHECK(missing == 0u);
  CAD_CHECK(twice == 0u);
}
