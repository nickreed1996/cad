// render_diff.hpp — the old and the new part drawn with one fit, compared pixel by pixel
// (D-064 point 3, SPEC §7.1.1).
//
// What it shows: given the two depth images of the same part drawn with the same fit
// (render_mesh_fit, T-425), each pixel is classed by its two depths.
//   unchanged — both surfaces were drawn here and the two depths do not differ by more than tol;
//   added — the new surface is nearer than the old one, so material was added in front;
//   removed — the old surface is nearer, so material in front was removed (a deeper pocket seen
//     from the top, a new hole).
// A change hidden behind other material in this view does not show (D-064 point 4).
//
// Colours: unchanged keeps the new image's bytes; added is green, removed is red, each keeping the
// grey's shading (the channel scaled by 9/20) so faces stay readable; where neither surface was
// drawn the pixel stays white. The scaled bytes come from unsigned integer arithmetic, so they are
// exact (D-004).
//
// out's depth is the nearer of the two surfaces, so outlines drawn afterwards (D-059) follow what
// is seen.
//
// What it does not do: no booleans, one view only.
//
// Cost: O(pixels). Thread safety: pure — it reads its two images and no shared state.

#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <vector>

#include "cad/mesh/raster.hpp"

namespace cad::mesh {

// Compares the old and the new render of one part pixel by pixel.
//
// Inputs: old_im and new_im, the two images, which must have equal widths, equal heights and, with
// n = width * height, n depth entries and 3 * n rgb bytes each; depths are screen depths, +infinity
// where nothing was drawn. tol is the largest depth change, in the same units as the depths, that
// still counts as unchanged; it must be finite and not < 0.
//
// Returns the composed image, or std::nullopt if any input check fails. A pixel where neither depth
// is drawn stays white with depth +infinity; a pixel where both are drawn within tol keeps new_im's
// bytes and takes the smaller depth; any other pixel is green where new_im is nearer and red where
// old_im is, and takes the nearer depth. Pure.
inline std::optional<Image> diff_image(const Image& old_im, const Image& new_im, double tol) {
  if (!std::isfinite(tol) || !(tol >= 0.0)) {
    return std::nullopt;
  }
  if (old_im.width != new_im.width || old_im.height != new_im.height) {
    return std::nullopt;
  }
  const std::size_t n =
      static_cast<std::size_t>(old_im.width) * static_cast<std::size_t>(old_im.height);
  if (old_im.depth.size() != n || new_im.depth.size() != n) {
    return std::nullopt;
  }
  if (old_im.rgb.size() != 3u * n || new_im.rgb.size() != 3u * n) {
    return std::nullopt;
  }

  const double inf = std::numeric_limits<double>::infinity();
  Image out = make_image(old_im.width, old_im.height, std::array<std::uint8_t, 3>{255, 255, 255});
  for (std::size_t k = 0; k < n; ++k) {
    const double d_old = old_im.depth[k];
    const double d_new = new_im.depth[k];
    const bool old_drawn = d_old < inf;
    const bool new_drawn = d_new < inf;
    if (!old_drawn && !new_drawn) {
      continue;
    }
    const std::size_t b = 3u * k;
    if (old_drawn && new_drawn && !(std::fabs(d_new - d_old) > tol)) {
      out.rgb[b] = new_im.rgb[b];
      out.rgb[b + 1] = new_im.rgb[b + 1];
      out.rgb[b + 2] = new_im.rgb[b + 2];
      out.depth[k] = (d_old < d_new) ? d_old : d_new;
      continue;
    }
    if (d_new < d_old) {
      const unsigned g = new_im.rgb[b];
      out.rgb[b] = static_cast<std::uint8_t>(g * 9u / 20u);
      out.rgb[b + 1] = static_cast<std::uint8_t>(g);
      out.rgb[b + 2] = static_cast<std::uint8_t>(g * 9u / 20u);
      out.depth[k] = d_new;
    } else {
      const unsigned g = old_im.rgb[b];
      out.rgb[b] = static_cast<std::uint8_t>(g);
      out.rgb[b + 1] = static_cast<std::uint8_t>(g * 9u / 20u);
      out.rgb[b + 2] = static_cast<std::uint8_t>(g * 9u / 20u);
      out.depth[k] = d_old;
    }
  }
  return out;
}

}  // namespace cad::mesh
