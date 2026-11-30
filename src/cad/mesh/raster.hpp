// raster.hpp — one triangle drawn into an image with a colour and a depth test (D-058 point 3,
// `mesh` module). This is the drawing step `cad render` builds on: nothing here knows about views,
// cameras or shading, and nothing uses it yet.
//
// The image. An Image holds one byte per colour channel and a double depth for every pixel, in two
// flat arrays, row 0 at the top and each row left to right. A pixel's column i runs from 0 at the
// left edge to width - 1 at the right, its row j from 0 at the top edge downward, so pixel (i, j) is
// sampled once, at its centre (i + 0.5, j + 0.5). Depth is smaller nearer the viewer, and starts at
// +infinity where nothing has been drawn. Because every pixel is sampled once at a fixed point, an
// image is a pure function of the triangles drawn into it.
//
// Which pixels a triangle covers. The three points are turned so area = E(a, b, c) > 0, and then s is
// covered when E(b, c, s), E(c, a, s) and E(a, b, s) are all positive. An edge value starts from
// E0(p, q, s) = (q.x - p.x) * (s.y - p.y) - (q.y - p.y) * (s.x - p.x), which takes the edge p -> q
// from its start p, and E(p, q, s) is that quantity taken from one fixed end of the edge instead:
// E0(p, q, s) when p has the lower y, or the lower x when the edge is horizontal, and -E0(q, p, s)
// otherwise. A centre that lands exactly on an edge is decided by ownership instead: owned(p, q) is
// true when that edge runs downward (dy > 0), or is horizontal and runs leftward (dy zero, dx < 0),
// and the pixel is covered when the zero edge value belongs to an owned edge. Two triangles sharing
// an edge traverse it in opposite directions, and exactly one of the two directions is owned, so a
// centre on a shared edge is drawn by exactly one of them: no gaps and no double writes (the
// "top-left" rule of rasterisers).
//
// Why the fixed end (D-058 point 3 and its 2026-11-30 note). Both ends describe the same real number
// for one triangle, so the choice only decides how the value rounds. Computed from each triangle's
// own start, the two values a centre gets for a shared edge are not exact negatives, and the centre
// can be refused by both triangles (a crack) or taken by both. Computed from one fixed end they are
// exact negatives, so the sign is the same fact seen from both sides: the centre is strictly inside
// exactly one of the two triangles, or exactly on the edge and ownership decides. The order is fixed
// so the image bytes are the same on every machine (D-004); any fixed order would close the cracks.
// It matters where a projected edge lands on whole pixel coordinates, as the plate's corner does in
// the bracket's top view of SPEC §0.
//
// The depth of a covered pixel. z = (e0 * a.z + e1 * b.z + e2 * c.z) / area, with the same three edge
// values that decided coverage. They are the triangle's area times the barycentric coordinates of the
// sample, so z is the corner depths interpolated linearly across the triangle. The pixel is written
// only when z is strictly less than the depth already stored, so on a tie the triangle drawn first
// keeps the pixel and the mesh order decides the result (D-004).
//
// What it does not do. No antialiasing — a pixel is fully the triangle's colour or untouched. No
// clipping: only the image's bounds are applied, and nothing rejects a depth outside a range or a
// triangle whose points straddle the viewer.
//
// Reproducibility (D-004). The coverage test, the ownership rule and the depth use only + - * / and
// std::floor/std::ceil, so the same pixels are written in every build and at any optimisation level.
// Pixels are visited in a fixed order — rows top to bottom, each left to right — so which of two
// triangles at equal depth keeps a pixel is fixed too.
//
// Cost: O(pixels in the triangle's bounding box, clamped to the image); no allocation.
//
// Thread safety: raster_triangle writes only the image it is given, so concurrent calls on separate
// images are safe; two threads drawing into one image would race. make_image writes only its own
// return value.
//
// Only <algorithm>, <array>, <cmath>, <cstddef>, <cstdint>, <limits> and <vector>.
// Decisions: D-058 (one sample per pixel, nearest triangle wins), D-004 (reproducible results).
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

namespace cad::mesh {

// An image raster_triangle draws into: 3 * width * height colour bytes and width * height depths,
// row 0 at the top, each row left to right. A depth of +infinity means nothing has been drawn to
// that pixel yet.
struct Image {
  std::uint32_t width = 0;
  std::uint32_t height = 0;
  std::vector<std::uint8_t> rgb;  // 3 * width * height bytes, row 0 at the top, each row left to right
  std::vector<double> depth;      // width * height; +infinity where nothing has been drawn
};

// An image of the given size filled with background, every depth +infinity. width or height 0 gives
// empty vectors. Cost: O(width * height), two allocations.
inline Image make_image(std::uint32_t width, std::uint32_t height, std::array<std::uint8_t, 3> background) {
  const std::size_t n = static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
  Image im;
  im.width = width;
  im.height = height;
  im.rgb.assign(3 * n, 0);
  im.depth.assign(n, std::numeric_limits<double>::infinity());
  for (std::size_t p = 0; p < n; ++p) {
    for (std::size_t c = 0; c < 3; ++c) im.rgb[3 * p + c] = background[c];
  }
  return im;
}

// A corner of a triangle as the rasteriser sees it: a position in pixels from the image's top-left
// corner, with +y downward, and a depth where smaller is nearer the viewer.
struct RasterPoint {
  double x = 0.0;  // pixels from the image's left edge
  double y = 0.0;  // pixels from the image's top edge (down is +y)
  double z = 0.0;  // depth: smaller is nearer the viewer
};

// Draws triangle (a, b, c) in the given colour into im, returning the number of pixels written.
// Pixels are the image's own; a pixel is written when the triangle covers its centre (see the file
// header for the coverage and ownership rule) and the interpolated depth there is strictly less than
// the depth stored, which the write replaces. The area and the three edge values are each taken from
// one fixed end of the edge — the lower y, or the lower x of a horizontal edge — so a centre on an
// edge two triangles share is drawn by exactly one of them (D-058 point 3 and its 2026-11-30 note)
// and the bytes do not depend on the machine (D-004). Any non-finite coordinate, a triangle with zero
// area, and a triangle whose bounding box misses the image all write nothing and return 0. The colour
// is written as given — no shading, no antialiasing — and depth is never reduced without its colour.
//
// Cost: O(pixels in the bounding box, clamped to the image), no allocation. Writes im only, so
// concurrent calls on separate images are safe.
inline std::size_t raster_triangle(Image& im, RasterPoint a, RasterPoint b, RasterPoint c,
                                   std::array<std::uint8_t, 3> color) {
  if (!std::isfinite(a.x) || !std::isfinite(a.y) || !std::isfinite(a.z) || !std::isfinite(b.x) ||
      !std::isfinite(b.y) || !std::isfinite(b.z) || !std::isfinite(c.x) || !std::isfinite(c.y) ||
      !std::isfinite(c.z)) {
    return 0;
  }
  const auto E0 = [](const RasterPoint& p, const RasterPoint& q, const RasterPoint& s) {
    return (q.x - p.x) * (s.y - p.y) - (q.y - p.y) * (s.x - p.x);
  };
  // The edge value of p -> q at s, always computed from one fixed end of the edge: the end with the
  // lower y, or the lower x when the edge is horizontal. Both ends describe the same real number, so
  // this differs from E0 only in which of them the rounding starts from. See the file header.
  const auto E = [&E0](const RasterPoint& p, const RasterPoint& q, const RasterPoint& s) {
    const bool p_first = (p.y < q.y) || ((!(p.y < q.y) && !(p.y > q.y)) && p.x < q.x);
    return p_first ? E0(p, q, s) : -E0(q, p, s);
  };
  double area = E(a, b, c);
  if (!(area < 0.0) && !(area > 0.0)) return 0;
  if (area < 0.0) {
    const RasterPoint t = b;
    b = c;
    c = t;
    area = -area;
  }
  // True for exactly one of the two directions along an edge, so a centre on a shared edge is
  // covered by exactly one of the two triangles that share it.
  const auto owned = [](const RasterPoint& p, const RasterPoint& q) {
    const double dx = q.x - p.x;
    const double dy = q.y - p.y;
    return (dy > 0.0) || ((!(dy < 0.0) && !(dy > 0.0)) && dx < 0.0);
  };
  const auto covers = [&owned](double e, const RasterPoint& p, const RasterPoint& q) {
    return (e > 0.0) || ((!(e < 0.0) && !(e > 0.0)) && owned(p, q));
  };

  const double w = static_cast<double>(im.width);
  const double h = static_cast<double>(im.height);
  const double i0 = std::max(0.0, std::ceil(std::min(a.x, std::min(b.x, c.x)) - 0.5));
  const double i1 = std::min(w - 1.0, std::floor(std::max(a.x, std::max(b.x, c.x)) - 0.5));
  const double j0 = std::max(0.0, std::ceil(std::min(a.y, std::min(b.y, c.y)) - 0.5));
  const double j1 = std::min(h - 1.0, std::floor(std::max(a.y, std::max(b.y, c.y)) - 0.5));
  if (!(i0 > i1) && !(j0 > j1)) {
    const std::int64_t ic0 = static_cast<std::int64_t>(i0);
    const std::int64_t ic1 = static_cast<std::int64_t>(i1);
    const std::int64_t jc0 = static_cast<std::int64_t>(j0);
    const std::int64_t jc1 = static_cast<std::int64_t>(j1);
    const std::size_t stride = static_cast<std::size_t>(im.width);
    std::size_t written = 0;
    for (std::int64_t j = jc0; j <= jc1; ++j) {
      for (std::int64_t i = ic0; i <= ic1; ++i) {
        const RasterPoint s{static_cast<double>(i) + 0.5, static_cast<double>(j) + 0.5, 0.0};
        const double e0 = E(b, c, s);
        const double e1 = E(c, a, s);
        const double e2 = E(a, b, s);
        if (!covers(e0, b, c) || !covers(e1, c, a) || !covers(e2, a, b)) continue;
        const double z = (e0 * a.z + e1 * b.z + e2 * c.z) / area;
        const std::size_t p = static_cast<std::size_t>(j) * stride + static_cast<std::size_t>(i);
        if (!(z < im.depth[p])) continue;
        im.depth[p] = z;
        im.rgb[3 * p] = color[0];
        im.rgb[3 * p + 1] = color[1];
        im.rgb[3 * p + 2] = color[2];
        ++written;
      }
    }
    return written;
  }
  return 0;
}

}  // namespace cad::mesh
