// outline_test.cpp — acceptance tests for T-413: draw_outlines darkens drawn pixels that border the
// background or a surface farther than `step` (cad/mesh/outline.hpp; D-059).
//
// - a square in the middle: its border ring, not its inside; a square in a corner: the image's sides are
//   not a silhouette; a full image of one depth: nothing;
// - a step in depth: only the nearer side, only when the jump is more than step; a smooth slope: nothing
//   until step is below the change per pixel;
// - the colour written, the depth kept, the count returned; a bad step changes nothing; 0 x 0.
#include "cad/mesh/outline.hpp"
#include "cad_test.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

#include "cad/mesh/raster.hpp"

namespace m = cad::mesh;
using C = std::array<std::uint8_t, 3>;

namespace {

constexpr C kWhite{255, 255, 255};
constexpr C kGrey{150, 150, 150};
constexpr C kLine{40, 40, 40};

// A w x h image whose pixels (i, j) with draw(i, j) are grey at depth z(i, j).
template <class Draw, class Z>
m::Image image(std::uint32_t w, std::uint32_t h, Draw draw, Z z) {
  m::Image im = m::make_image(w, h, kWhite);
  for (std::uint32_t j = 0; j < h; ++j)
    for (std::uint32_t i = 0; i < w; ++i)
      if (draw(i, j)) {
        const std::size_t k = std::size_t{j} * w + i;
        im.depth[k] = z(i, j);
        im.rgb[3 * k] = kGrey[0];
        im.rgb[3 * k + 1] = kGrey[1];
        im.rgb[3 * k + 2] = kGrey[2];
      }
  return im;
}

C at(const m::Image& im, std::uint32_t i, std::uint32_t j) {
  const std::size_t k = 3u * (std::size_t{j} * im.width + i);
  return C{im.rgb[k], im.rgb[k + 1], im.rgb[k + 2]};
}

std::size_t count(const m::Image& im, C c) {
  std::size_t n = 0;
  for (std::uint32_t j = 0; j < im.height; ++j)
    for (std::uint32_t i = 0; i < im.width; ++i)
      if (at(im, i, j) == c) ++n;
  return n;
}

}  // namespace

CAD_TEST(silhouettes) {
  // A 3 x 3 square in the middle of 5 x 5: its 8 outer pixels border the background, the middle not.
  {
    m::Image im = image(5, 5, [](std::uint32_t i, std::uint32_t j) { return i >= 1 && i <= 3 && j >= 1 && j <= 3; },
                        [](std::uint32_t, std::uint32_t) { return 1.0; });
    const std::vector<double> before = im.depth;
    CAD_CHECK(m::draw_outlines(im, 0.5, kLine) == 8u);
    CAD_CHECK(count(im, kLine) == 8u && at(im, 2, 2) == kGrey && at(im, 1, 1) == kLine && at(im, 3, 2) == kLine);
    CAD_CHECK(count(im, kWhite) == 16u);
    CAD_CHECK(im.depth == before);
  }
  // A 3 x 3 square in the top-left corner: the image's sides are not a silhouette, so only the 5 pixels
  // next to the background inside the image are outlined.
  {
    m::Image im = image(5, 5, [](std::uint32_t i, std::uint32_t j) { return i <= 2 && j <= 2; },
                        [](std::uint32_t, std::uint32_t) { return 1.0; });
    CAD_CHECK(m::draw_outlines(im, 0.5, kLine) == 5u);
    CAD_CHECK(at(im, 0, 0) == kGrey && at(im, 1, 0) == kGrey && at(im, 0, 1) == kGrey && at(im, 1, 1) == kGrey);
    CAD_CHECK(at(im, 2, 0) == kLine && at(im, 2, 2) == kLine && at(im, 0, 2) == kLine);
  }
  // Every pixel drawn at one depth: nothing.
  {
    m::Image im = image(4, 3, [](std::uint32_t, std::uint32_t) { return true; }, [](std::uint32_t, std::uint32_t) { return 2.0; });
    CAD_CHECK(m::draw_outlines(im, 0.5, kLine) == 0u && count(im, kGrey) == 12u);
  }
}

CAD_TEST(depth_steps) {
  // Columns 0..1 at depth 0 (near), columns 2..3 at depth 10 (far): the near side of the step, column 1.
  auto stepped = [] {
    return image(4, 4, [](std::uint32_t, std::uint32_t) { return true; },
                 [](std::uint32_t i, std::uint32_t) { return i < 2 ? 0.0 : 10.0; });
  };
  {
    m::Image im = stepped();
    CAD_CHECK(m::draw_outlines(im, 5.0, kLine) == 4u);
    bool col1 = true;
    for (std::uint32_t j = 0; j < 4; ++j) col1 = col1 && at(im, 1, j) == kLine && at(im, 2, j) == kGrey && at(im, 0, j) == kGrey;
    CAD_CHECK(col1);
  }
  {  // A jump of exactly step is not more than step.
    m::Image im = stepped();
    CAD_CHECK(m::draw_outlines(im, 10.0, kLine) == 0u);
    m::Image im2 = stepped();
    CAD_CHECK(m::draw_outlines(im2, 9.999, kLine) == 4u);
  }
  {  // Rows: row 0 far, rows 1..2 near: row 1 is outlined (its upper neighbour is farther).
    m::Image im = image(3, 3, [](std::uint32_t, std::uint32_t) { return true; },
                        [](std::uint32_t, std::uint32_t j) { return j == 0 ? 7.0 : 1.0; });
    CAD_CHECK(m::draw_outlines(im, 1.0, kLine) == 3u);
    CAD_CHECK(at(im, 0, 1) == kLine && at(im, 2, 1) == kLine && at(im, 1, 0) == kGrey && at(im, 1, 2) == kGrey);
  }
  {  // A smooth slope, depth = i along 6 columns: no line while step >= 1; with step 0.5 every pixel
     // but the last column (its right neighbour is 1 farther).
    auto slope = [] {
      return image(6, 2, [](std::uint32_t, std::uint32_t) { return true; },
                   [](std::uint32_t i, std::uint32_t) { return static_cast<double>(i); });
    };
    m::Image a = slope();
    CAD_CHECK(m::draw_outlines(a, 1.0, kLine) == 0u);
    m::Image b = slope();
    CAD_CHECK(m::draw_outlines(b, 0.5, kLine) == 10u && at(b, 5, 0) == kGrey && at(b, 4, 1) == kLine);
  }
}

CAD_TEST(bad_input) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  for (const double step : {0.0, -1.0, nan, inf}) {
    m::Image im = image(3, 3, [](std::uint32_t i, std::uint32_t) { return i == 1; }, [](std::uint32_t, std::uint32_t) { return 1.0; });
    const std::vector<std::uint8_t> before = im.rgb;
    CAD_CHECK(m::draw_outlines(im, step, kLine) == 0u && im.rgb == before);
  }
  m::Image e = m::make_image(0, 0, kWhite);
  CAD_CHECK(m::draw_outlines(e, 1.0, kLine) == 0u);
  // A one-pixel image, drawn: no neighbour inside, no outline.
  m::Image one = image(1, 1, [](std::uint32_t, std::uint32_t) { return true; }, [](std::uint32_t, std::uint32_t) { return 3.0; });
  CAD_CHECK(m::draw_outlines(one, 1.0, kLine) == 0u);
}
