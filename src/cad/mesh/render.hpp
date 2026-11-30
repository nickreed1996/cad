// render.hpp — render_mesh: one triangle mesh drawn as a shaded orthographic image (D-058).
//
// What this is for. `cad render` shows the part's mesh from one of four views, fitted to the image
// and flat-shaded grey by one fixed light (D-058 points 2 to 4). This file is that picture: the four
// view frames and the draw into an Image (cad/mesh/raster.hpp) with raster_triangle. The command
// itself is a later task.
//
// The views. A ViewFrame holds the camera's three unit axes, right-handed: right x up is toward, and
// toward points from the part toward the viewer. top looks along -Z with up +Y; front looks along +Y
// and right along -X, both with up +Z; iso looks from the direction (1, -1, 1)/sqrt(3).
//
// The fit (D-058 point 2). Points are projected orthographically, no perspective: with O the origin
// and d = P - O, u = dot(d, right), v = dot(d, up), w = dot(d, toward). The bounding box of the
// points the triangles use is centred in the image and its larger side scaled to 0.9 * size, so 5% of
// the image is left over on each side. Depth is z = -w: nearer points have larger w and
// raster_triangle keeps the smaller z.
//
// The scale. RenderResult reports the pixels per mm that fit used, 0.9 * size / extent, so a caller can
// turn a width in pixels into the part's millimetres: `cad render` outlines the finished image with a
// step of 4 pixels' width in mm (D-059 point 2). A refused render reports 0.
//
// The shading. One triangle at a time, in the order the mesh lists them. Its normal is
// cross(p1 - p0, p2 - p0), turned toward the viewer, so a face is lit the same whichever way its
// triangle winds; a triangle whose normal has zero length is skipped. Back faces are drawn like front
// faces — the depth test of raster_triangle is what hides them. The light is fixed in the view,
// (-0.4, 0.6, 0.7) along (right, up, toward) normalised: from the upper left, toward the viewer. The
// grey is 60 + floor(170 * max(0, dot(n, light)) + 0.5), which lands between 60 and 230; a face
// straight on to the viewer is lit by 0.7 / |L|.
//
// Reproducibility (D-004). Only + - * /, std::sqrt, std::floor, std::min and std::max, and the
// triangles are drawn in the mesh's own order, so the same bytes come out of every run and build.
//
// Cost: O(points + triangles + pixels covered). Thread safety: builds a new image and reads the mesh,
// so two calls over the same mesh may run at the same time.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/mesh/body_mesh.hpp"
#include "cad/mesh/raster.hpp"

namespace cad::mesh {

// The direction the part is drawn from.
enum class View : std::uint8_t {
  iso,    // from (1, -1, 1)/sqrt(3): three faces of a box visible
  top,    // looking down -Z, up is +Y
  front,  // looking along +Y, up is +Z
  right,  // looking along -X, up is +Z
};

// The camera axes of a view: three unit vectors, right-handed, right x up == toward.
struct ViewFrame {
  cad::math::Vec3 right;   // image right, unit
  cad::math::Vec3 up;      // image up, unit
  cad::math::Vec3 toward;  // from the part toward the viewer, unit; right x up == toward
};

// The frame of a view, exactly as listed here so every build projects the same way (D-004).
inline ViewFrame view_frame(View v) {
  const double s2 = std::sqrt(2.0);
  const double s3 = std::sqrt(3.0);
  const double s6 = std::sqrt(6.0);
  switch (v) {
    case View::iso:
      return {{1.0 / s2, 1.0 / s2, 0.0}, {-1.0 / s6, 1.0 / s6, 2.0 / s6}, {1.0 / s3, -1.0 / s3, 1.0 / s3}};
    case View::top:
      return {{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};
    case View::front:
      return {{1.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, {0.0, -1.0, 0.0}};
    case View::right:
      return {{0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}, {1.0, 0.0, 0.0}};
  }
  return view_frame(View::iso);
}

// Why a render_mesh call produced no image. none means the image is there; every other value leaves it
// empty.
enum class RenderError : std::uint8_t {
  none,
  bad_size,   // size < 16 or size > 4096
  empty,      // no triangles
  bad_point,  // a point used by a triangle is out of range or not finite
  flat,       // every point projects to one place (no extent in the view)
};

// The outcome: error, and on success the size x size image and the scale it was drawn at.
struct RenderResult {
  RenderError error = RenderError::none;
  Image image;         // size x size on success; empty otherwise
  double scale = 0.0;  // pixels per mm on success (0.9 * size / extent); 0 otherwise
};

// Draws a mesh into a new size x size grey-shaded orthographic view of it.
//
// Inputs: the mesh to draw; the view; the image side in pixels, valid from 16 to 4096 inclusive.
// The points a triangle uses are projected with view_frame(view), the bounding box of those points is
// centred and scaled to 0.9 * size, and each triangle is drawn in mesh order with raster_triangle in
// the flat grey its normal gets from the view's fixed light.
//
// Returns the image, or the first failure that applies, in this order: bad_size for a size outside
// 16..4096; empty when the mesh has no triangles; bad_point when an index of a triangle is past the
// end of mesh.points or one of the points a triangle uses has a non-finite coordinate; flat when the
// projected points have no extent, i.e. max(umax - umin, vmax - vmin) is not greater than zero, which
// a NaN extent also gives. Steps are in that order, so a mesh that is both empty and badly sized
// reports bad_size.
//
// On success the result's scale is the pixels per mm the fit used, 0.9 * size / extent; a refusal leaves
// it 0. `cad render` divides a width in pixels by it to get the outline step in mm (D-059 point 2).
inline RenderResult render_mesh(const TriMesh& mesh, View view, std::uint32_t size) {
  RenderResult result;
  if (size < 16 || size > 4096) {
    result.error = RenderError::bad_size;
    return result;
  }
  if (mesh.tris.empty()) {
    result.error = RenderError::empty;
    return result;
  }

  const std::size_t np = mesh.points.size();
  std::vector<char> used(np, 0);
  for (const std::array<std::uint32_t, 3>& tri : mesh.tris) {
    for (const std::uint32_t k : tri) {
      if (k >= np) {
        result.error = RenderError::bad_point;
        return result;
      }
      const cad::math::Point3& p = mesh.points[k];
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
        result.error = RenderError::bad_point;
        return result;
      }
      used[k] = 1;
    }
  }

  // The view coordinates of every point a triangle uses, and their bounding box.
  const ViewFrame f = view_frame(view);
  std::vector<double> us(np, 0.0);
  std::vector<double> vs(np, 0.0);
  std::vector<double> ws(np, 0.0);
  double umin = 0.0, umax = 0.0, vmin = 0.0, vmax = 0.0;
  bool first = true;
  for (std::size_t k = 0; k < np; ++k) {
    if (!used[k]) continue;
    const cad::math::Vec3 d = mesh.points[k] - cad::math::Point3{0.0, 0.0, 0.0};
    const double u = dot(d, f.right);
    const double v = dot(d, f.up);
    const double w = dot(d, f.toward);
    us[k] = u;
    vs[k] = v;
    ws[k] = w;
    if (first) {
      umin = u;
      umax = u;
      vmin = v;
      vmax = v;
      first = false;
    } else {
      umin = std::min(umin, u);
      umax = std::max(umax, u);
      vmin = std::min(vmin, v);
      vmax = std::max(vmax, v);
    }
  }
  const double extent = std::max(umax - umin, vmax - vmin);
  if (!(extent > 0.0)) {
    result.error = RenderError::flat;
    return result;
  }

  const double scale = 0.9 * static_cast<double>(size) / extent;
  result.scale = scale;
  const double cu = (umin + umax) / 2.0;
  const double cv = (vmin + vmax) / 2.0;
  const double half = static_cast<double>(size) / 2.0;
  std::vector<RasterPoint> proj(np);
  for (std::size_t k = 0; k < np; ++k) {
    if (!used[k]) continue;
    proj[k] = {half + (us[k] - cu) * scale, half - (vs[k] - cv) * scale, -ws[k]};
  }

  result.image = make_image(size, size, std::array<std::uint8_t, 3>{255, 255, 255});

  const cad::math::Vec3 light_v = (-0.4) * f.right + 0.6 * f.up + 0.7 * f.toward;
  const cad::math::Vec3 light = light_v / length(light_v);

  for (const std::array<std::uint32_t, 3>& tri : mesh.tris) {
    const cad::math::Point3& p0 = mesh.points[tri[0]];
    const cad::math::Point3& p1 = mesh.points[tri[1]];
    const cad::math::Point3& p2 = mesh.points[tri[2]];
    const cad::math::Vec3 raw_n = cross(p1 - p0, p2 - p0);
    const double len = length(raw_n);
    if (!(len > 0.0)) continue;
    cad::math::Vec3 n = raw_n / len;
    if (dot(n, f.toward) < 0.0) n = -n;
    const double d = std::max(0.0, dot(n, light));
    const int grey = 60 + static_cast<int>(std::floor(170.0 * d + 0.5));
    const std::array<std::uint8_t, 3> color = {
        static_cast<std::uint8_t>(grey), static_cast<std::uint8_t>(grey), static_cast<std::uint8_t>(grey)};
    raster_triangle(result.image, proj[tri[0]], proj[tri[1]], proj[tri[2]], color);
  }
  return result;
}

}  // namespace cad::mesh
