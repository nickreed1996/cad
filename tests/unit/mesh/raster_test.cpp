// raster_test.cpp — acceptance tests for T-409: make_image and raster_triangle draw triangles into an
// image sampled at pixel centres with a depth test (cad/mesh/raster.hpp; D-058 point 3).
//
// - make_image: size, background, infinite depth;
// - coverage: a triangle's pixels, the same in either vertex order; centres on an edge decided by the
//   ownership rule; a square in two triangles (either diagonal, edges through centres or not) covers
//   every centre inside exactly once; a fan of triangles about one centre leaves no gap or overlap;
// - depth: interpolated linearly; nearer wins in either draw order; a tie keeps the first;
// - clipping at the image's sides; degenerate and non-finite triangles draw nothing.
#include "cad/mesh/raster.hpp"
#include "cad_test.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

namespace m = cad::mesh;
using C = std::array<std::uint8_t, 3>;

namespace {

constexpr C kWhite{255, 255, 255};
constexpr C kRed{200, 0, 0};
constexpr C kBlue{0, 0, 200};
const double kInf = std::numeric_limits<double>::infinity();

C at(const m::Image& im, std::uint32_t i, std::uint32_t j) {
  const std::size_t k = 3u * (std::size_t{j} * im.width + i);
  return C{im.rgb[k], im.rgb[k + 1], im.rgb[k + 2]};
}

double depth(const m::Image& im, std::uint32_t i, std::uint32_t j) { return im.depth[std::size_t{j} * im.width + i]; }

std::size_t count(const m::Image& im, C c) {
  std::size_t n = 0;
  for (std::uint32_t j = 0; j < im.height; ++j)
    for (std::uint32_t i = 0; i < im.width; ++i)
      if (at(im, i, j) == c) ++n;
  return n;
}

m::RasterPoint p(double x, double y, double z = 0.0) { return m::RasterPoint{x, y, z}; }

}  // namespace

CAD_TEST(make_image) {
  const m::Image im = m::make_image(3, 2, C{1, 2, 3});
  CAD_CHECK(im.width == 3u && im.height == 2u && im.rgb.size() == 18u && im.depth.size() == 6u);
  bool ok = true;
  for (std::size_t k = 0; k < 6; ++k) ok = ok && im.rgb[3 * k] == 1 && im.rgb[3 * k + 1] == 2 && im.rgb[3 * k + 2] == 3 && im.depth[k] == kInf;
  CAD_CHECK(ok);
  const m::Image e = m::make_image(0, 0, kWhite);
  CAD_CHECK(e.rgb.empty() && e.depth.empty());
}

CAD_TEST(coverage) {
  // The triangle (0, 0), (4, 0), (0, 4): the centres with i + j + 1 < 4 are strictly inside (6 of them);
  // those with i + j + 1 == 4 lie on the long edge. That edge, in the turned triangle, runs (4, 0) -> (0, 4):
  // dy = 4 > 0, owned, so its 4 centres are drawn too: 10 pixels.
  {
    m::Image im = m::make_image(4, 4, kWhite);
    CAD_CHECK(m::raster_triangle(im, p(0, 0), p(4, 0), p(0, 4), kRed) == 10u);
    CAD_CHECK(at(im, 0, 0) == kRed && at(im, 2, 0) == kRed && at(im, 3, 0) == kRed && at(im, 0, 3) == kRed);
    CAD_CHECK(at(im, 1, 2) == kRed && at(im, 2, 1) == kRed && at(im, 3, 1) == kWhite && at(im, 2, 2) == kWhite);
    // The other vertex order gives the same pixels.
    m::Image im2 = m::make_image(4, 4, kWhite);
    CAD_CHECK(m::raster_triangle(im2, p(0, 0), p(0, 4), p(4, 0), kRed) == 10u);
    CAD_CHECK(im2.rgb == im.rgb);
  }
  // The mirror triangle (4, 4), (0, 4), (4, 0) shares that long edge and passes it the other way: it does
  // not own it, so it draws the other 6 pixels, and the two together cover all 16 once.
  {
    m::Image im = m::make_image(4, 4, kWhite);
    const std::size_t n1 = m::raster_triangle(im, p(0, 0), p(4, 0), p(0, 4), kRed);
    const std::size_t n2 = m::raster_triangle(im, p(4, 4), p(0, 4), p(4, 0), kBlue);
    CAD_CHECK(n1 == 10u && n2 == 6u && count(im, kWhite) == 0u);
  }
  // A square whose corners are pixel centres, (0.5, 0.5) to (3.5, 3.5), in two triangles by either
  // diagonal. Turned as step 2 turns them, the square's right side runs down (dy > 0, owned) and its
  // bottom runs left (dy == 0, dx < 0, owned); its top runs right and its left side up (not owned). So
  // the 4 inner centres, the right column below the top and the bottom row right of the left are drawn,
  // 9 pixels, each once, and the same 9 whichever diagonal splits the square.
  std::vector<std::uint8_t> drawn[2];
  for (int diag = 0; diag < 2; ++diag) {
    m::Image im = m::make_image(4, 4, kWhite);
    std::size_t n = 0;
    if (diag == 0) {
      n += m::raster_triangle(im, p(0.5, 0.5), p(3.5, 0.5), p(3.5, 3.5), kRed);
      n += m::raster_triangle(im, p(0.5, 0.5), p(3.5, 3.5), p(0.5, 3.5), kBlue);
    } else {
      n += m::raster_triangle(im, p(0.5, 0.5), p(3.5, 0.5), p(0.5, 3.5), kRed);
      n += m::raster_triangle(im, p(3.5, 0.5), p(3.5, 3.5), p(0.5, 3.5), kBlue);
    }
    CAD_CHECK(n == 9u && count(im, kWhite) == 7u);
    CAD_CHECK(at(im, 1, 1) != kWhite && at(im, 2, 1) != kWhite && at(im, 1, 2) != kWhite && at(im, 2, 2) != kWhite);
    CAD_CHECK(at(im, 3, 1) != kWhite && at(im, 3, 2) != kWhite && at(im, 3, 3) != kWhite);
    CAD_CHECK(at(im, 1, 3) != kWhite && at(im, 2, 3) != kWhite);
    CAD_CHECK(at(im, 0, 0) == kWhite && at(im, 1, 0) == kWhite && at(im, 3, 0) == kWhite);
    CAD_CHECK(at(im, 0, 1) == kWhite && at(im, 0, 3) == kWhite);
    for (std::uint32_t k = 0; k < 16; ++k) drawn[diag].push_back(at(im, k % 4, k / 4) == kWhite ? 0 : 1);
  }
  CAD_CHECK(drawn[0] == drawn[1]);
  // A fan of 8 triangles about the centre (4.5, 4.5) of a 9 x 9 image, corners on the image's sides:
  // every pixel drawn exactly once.
  {
    m::Image im = m::make_image(9, 9, kWhite);
    const double ring[8][2] = {{0, 0}, {4.5, 0}, {9, 0}, {9, 4.5}, {9, 9}, {4.5, 9}, {0, 9}, {0, 4.5}};
    std::size_t n = 0;
    for (int k = 0; k < 8; ++k)
      n += m::raster_triangle(im, p(4.5, 4.5), p(ring[k][0], ring[k][1]), p(ring[(k + 1) % 8][0], ring[(k + 1) % 8][1]),
                              (k % 2 == 0) ? kRed : kBlue);
    CAD_CHECK(n == 81u && count(im, kWhite) == 0u);
  }
}

CAD_TEST(depth_test) {
  // Depth along the triangle (0, 0, 0), (8, 0, 8), (0, 8, 16): z = x + 2 y at every centre drawn.
  {
    m::Image im = m::make_image(8, 8, kWhite);
    m::raster_triangle(im, p(0, 0, 0), p(8, 0, 8), p(0, 8, 16), kRed);
    CAD_CHECK(std::fabs(depth(im, 0, 0) - 1.5) < 1e-12);
    CAD_CHECK(std::fabs(depth(im, 3, 2) - (3.5 + 5.0)) < 1e-12);
    CAD_CHECK(depth(im, 7, 7) == kInf);
  }
  // Two overlapping triangles: the nearer wins whichever is drawn first.
  for (int order = 0; order < 2; ++order) {
    m::Image im = m::make_image(4, 4, kWhite);
    auto near_ = [&] { return m::raster_triangle(im, p(0, 0, 1), p(4, 0, 1), p(0, 4, 1), kRed); };
    auto far_ = [&] { return m::raster_triangle(im, p(0, 0, 2), p(4, 0, 2), p(0, 4, 2), kBlue); };
    if (order == 0) {
      CAD_CHECK(near_() == 10u && far_() == 0u);
    } else {
      CAD_CHECK(far_() == 10u && near_() == 10u);
    }
    CAD_CHECK(at(im, 1, 1) == kRed && count(im, kBlue) == 0u);
  }
  // A tie keeps the triangle drawn first.
  {
    m::Image im = m::make_image(4, 4, kWhite);
    m::raster_triangle(im, p(0, 0, 1), p(4, 0, 1), p(0, 4, 1), kRed);
    CAD_CHECK(m::raster_triangle(im, p(0, 0, 1), p(4, 0, 1), p(0, 4, 1), kBlue) == 0u);
    CAD_CHECK(count(im, kBlue) == 0u);
  }
}

CAD_TEST(clipping_and_degenerate) {
  // Far larger than the image: every pixel drawn once, nothing outside touched.
  {
    m::Image im = m::make_image(5, 3, kWhite);
    CAD_CHECK(m::raster_triangle(im, p(-100, -100), p(300, -100), p(-100, 300), kRed) == 15u);
    CAD_CHECK(im.rgb.size() == 45u && count(im, kRed) == 15u);
  }
  // Wholly outside: nothing.
  {
    m::Image im = m::make_image(5, 3, kWhite);
    CAD_CHECK(m::raster_triangle(im, p(10, 10), p(20, 10), p(10, 20), kRed) == 0u);
    CAD_CHECK(m::raster_triangle(im, p(-20, -20), p(-10, -20), p(-20, -10), kRed) == 0u);
    CAD_CHECK(count(im, kRed) == 0u);
  }
  // Collinear, a repeated point, a NaN or an infinity: nothing.
  {
    m::Image im = m::make_image(5, 5, kWhite);
    CAD_CHECK(m::raster_triangle(im, p(0, 0), p(2, 2), p(4, 4), kRed) == 0u);
    CAD_CHECK(m::raster_triangle(im, p(0, 0), p(0, 0), p(4, 1), kRed) == 0u);
    const double nan = std::numeric_limits<double>::quiet_NaN();
    CAD_CHECK(m::raster_triangle(im, p(0, 0), p(4, 0), p(0, nan), kRed) == 0u);
    CAD_CHECK(m::raster_triangle(im, p(0, 0), p(4, 0, nan), p(0, 4), kRed) == 0u);
    CAD_CHECK(m::raster_triangle(im, p(0, 0), p(kInf, 0), p(0, 4), kRed) == 0u);
    CAD_CHECK(m::raster_triangle(im, p(0, 0), p(4, 0), p(0, 4, -kInf), kRed) == 0u);  // would win every depth test
    CAD_CHECK(count(im, kRed) == 0u);
  }
  // An empty image takes any triangle and draws nothing.
  {
    m::Image im = m::make_image(0, 0, kWhite);
    CAD_CHECK(m::raster_triangle(im, p(0, 0), p(4, 0), p(0, 4), kRed) == 0u);
  }
}
