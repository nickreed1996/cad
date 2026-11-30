// outline.hpp: draws the silhouettes and the depth steps of a rendered image.
//
// A render's flat shading (D-059) gives every face of one orientation the same grey, so a view
// straight at a part hides its pockets and holes. This marks them in image space, from the depth
// buffer alone: a drawn pixel is outlined when one of its four in-image neighbours is not drawn (a
// silhouette against the background) or lies more than `step` farther away (the near edge of a
// step, such as the top of a wall above a pocket floor). Only the nearer side is marked, so a line
// is one pixel wide and lies on the surface in front. Every pixel is judged against the depth as it
// was on entry, so the result does not depend on the order pixels are visited in (D-004).
//
// What it does not do: it never reads the B-rep, so it does not mark the part's edges where those
// do not change the depth, and it does no antialiasing — an outlined pixel takes one flat colour.
// Cost is O(pixels). It writes only the image it is given, so a caller may outline separate images
// in parallel. See decisions D-059, D-058 and D-004.

#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

#include "cad/mesh/raster.hpp"

namespace cad::mesh {

// Darkens the outline pixels of `im` to `color` and returns how many were outlined.
//
// Inputs: `im` a rendered image, row 0 at the top; `step` the least depth difference that counts as
// a step, in the image's own depth units; `color` the three bytes written to an outlined pixel.
// Returns 0 and changes nothing unless `step` is finite and greater than 0.
//
// A pixel is drawn when its depth is finite; a NaN depth counts as not drawn. A drawn pixel is
// outlined when, for some neighbour n among the four pixels inside the image left, right, above and
// below it, n is not drawn or d[n] - d[k] > `step`, where d is the depth as it was on entry. A
// pixel at the image's own sides is not outlined for that reason: it does not look past them. Only
// `im`.rgb is written; `im`.depth is not changed, so the test for every pixel uses the same depths
// and the count does not depend on visit order. A face at an angle changes depth smoothly, so the
// caller picks `step` (D-059: 4 pixels' width) so that such a face is not striped.
//
// Returns 0 and changes nothing if the image is too small to walk: `im`.depth must hold
// width * height entries and `im`.rgb 3 * width * height bytes.
inline std::size_t draw_outlines(Image& im, double step, std::array<std::uint8_t, 3> color) {
  if (!(std::isfinite(step) && step > 0.0))
    return 0;
  const std::size_t width = im.width;
  const std::size_t height = im.height;
  const std::size_t pixels = width * height;
  if (im.depth.size() < pixels || im.rgb.size() < 3 * pixels)
    return 0;
  const std::vector<double> d = im.depth;
  const double* const dn = d.data();
  if (dn == nullptr)
    return 0;  // no depth buffer, so no drawn pixel and nothing to outline
  const double inf = std::numeric_limits<double>::infinity();
  std::size_t count = 0;
  for (std::size_t j = 0; j < height; ++j) {
    for (std::size_t i = 0; i < width; ++i) {
      const std::size_t k = j * width + i;
      if (!(dn[k] < inf))
        continue;
      bool outlined = false;
      const auto look = [&](std::size_t n) {
        if (!(dn[n] < inf) || dn[n] - dn[k] > step)
          outlined = true;
      };
      if (i > 0)
        look(k - 1);
      if (i + 1 < width)
        look(k + 1);
      if (j > 0)
        look(k - width);
      if (j + 1 < height)
        look(k + width);
      if (!outlined)
        continue;
      const std::size_t b = 3 * k;
      im.rgb[b] = color[0];
      im.rgb[b + 1] = color[1];
      im.rgb[b + 2] = color[2];
      ++count;
    }
  }
  return count;
}

}  // namespace cad::mesh
