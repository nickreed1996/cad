// render.hpp — a triangle mesh drawn as a shaded orthographic image (D-058), in two steps that can
// also be run one after the other as fit_view and render_mesh_fit (D-064 point 2).
//
// What this is for. `cad render` shows the part's mesh from one of four views, fitted to the image
// and flat-shaded grey by one fixed light (D-058 points 2 to 4). This file is that picture: the four
// view frames, the fit of a mesh to the image, and the draw into an Image (cad/mesh/raster.hpp) with
// raster_triangle. The command itself is a later task.
//
// The views. A ViewFrame holds the camera's three unit axes, right-handed: right x up is toward, and
// toward points from the part toward the viewer. top looks along -Z with up +Y; front looks along +Y
// and right along -X, both with up +Z; iso looks from the direction (1, -1, 1)/sqrt(3).
//
// The fit (D-058 point 2), fit_view. Points are projected orthographically, no perspective: with O
// the origin and d = P - O, u = dot(d, right), v = dot(d, up), w = dot(d, toward). The bounding box of
// the points the triangles use is centred in the image and its larger side scaled to 0.9 * size, so 5%
// of the image is left over on each side. Depth is z = -w: nearer points have larger w and
// raster_triangle keeps the smaller z.
//
// Why the fit is its own step (D-064 point 2). `cad render --diff` draws two meshes, the old and the
// new part, and the two pictures must be comparable pixel by pixel, so they are drawn with one fit:
// the box of both meshes. fit_view is that fit for any number of meshes, and render_mesh_fit draws one
// mesh with a fit it is given. A mesh with no triangles is drawable with a fit — the background, the
// picture of a part with nothing to show in a diff — so only fit_view reports empty, and only when no
// mesh of the ones it was given has a triangle.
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
// render_mesh is fit_view and then render_mesh_fit with the same arithmetic in the same order as the
// single step was, so its bytes are unchanged.
//
// Cost: fit_view O(points + triangles); render_mesh_fit O(points + triangles + pixels covered). Thread
// safety: both read their inputs and build a new image, so two calls over the same meshes may run at
// the same time.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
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

// Why a fit or a draw produced no image. none means the result is there; every other value leaves a
// RenderResult's image empty and its scale 0.
enum class RenderError : std::uint8_t {
  none,
  bad_size,   // size < 16 or size > 4096
  empty,      // fit_view: no mesh it was given has a triangle
  bad_point,  // a point used by a triangle is out of range or not finite
  flat,       // no extent in the view; render_mesh_fit: the fit given is not usable
};

// The outcome: error, and on success the size x size image and the scale it was drawn at.
struct RenderResult {
  RenderError error = RenderError::none;
  Image image;         // size x size on success; empty otherwise
  double scale = 0.0;  // pixels per mm on success (0.9 * size / extent); 0 otherwise
};

// The view several meshes are drawn in: pixels per mm, and the centre of their box in the view's
// (right, up) coordinates.
struct ViewFit {
  double scale = 0.0;
  double cu = 0.0;
  double cv = 0.0;
};

// The outcome of fit_view: error, and on success the fit in fit.
struct FitResult {
  RenderError error = RenderError::none;
  ViewFit fit;  // set when error is none
};

// The fit one image draws all the given meshes in, so a pixel means the same place in every one of
// them (D-064 point 2: `cad render --diff` draws the old and the new mesh this way).
//
// Inputs: the meshes, read only; the view; the image side in pixels, valid from 16 to 4096 inclusive.
// With f = view_frame(view) and d = p - origin, every point some triangle of its own mesh uses is
// projected to u = dot(d, f.right), v = dot(d, f.up); the box of all those (u, v) over all the meshes
// is centred and its larger side scaled to 0.9 * size.
//
// Returns the fit, or the first failure that applies, in this order: bad_size for a size outside
// 16..4096; empty when no mesh has a triangle (points alone do not count); bad_point when, in any
// mesh, a triangle's index is past that mesh's points or a point a triangle uses has a non-finite
// coordinate; flat when extent = max(umax - umin, vmax - vmin) is not greater than zero, which a NaN
// extent also gives. A mesh with no triangles is not an error here as long as one of the others has
// one: it contributes nothing to the box.
//
// Cost: O(points + triangles), one allocation per mesh. Thread safety: reads only, so two calls over
// the same meshes may run at the same time.
inline FitResult fit_view(std::span<const TriMesh> meshes, View view, std::uint32_t size) {
  FitResult result;
  if (size < 16 || size > 4096) {
    result.error = RenderError::bad_size;
    return result;
  }
  bool any_tri = false;
  for (const TriMesh& mesh : meshes) {
    if (!mesh.tris.empty()) {
      any_tri = true;
      break;
    }
  }
  if (!any_tri) {
    result.error = RenderError::empty;
    return result;
  }

  const ViewFrame f = view_frame(view);
  double umin = 0.0, umax = 0.0, vmin = 0.0, vmax = 0.0;
  bool first = true;
  for (const TriMesh& mesh : meshes) {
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
    for (std::size_t k = 0; k < np; ++k) {
      if (!used[k]) continue;
      const cad::math::Vec3 d = mesh.points[k] - cad::math::Point3{0.0, 0.0, 0.0};
      const double u = dot(d, f.right);
      const double v = dot(d, f.up);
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
  }
  const double extent = std::max(umax - umin, vmax - vmin);
  if (!(extent > 0.0)) {
    result.error = RenderError::flat;
    return result;
  }
  result.fit.scale = 0.9 * static_cast<double>(size) / extent;
  result.fit.cu = (umin + umax) / 2.0;
  result.fit.cv = (vmin + vmax) / 2.0;
  return result;
}

// Draws one mesh into a new size x size grey-shaded orthographic view of it, with a fit it is given.
//
// Inputs: the mesh to draw; the view, which fixes the frame the mesh is projected with and its light;
// the image side in pixels, valid from 16 to 4096 inclusive; the fit to draw at, from fit_view of this
// mesh or of a set of meshes that includes it. Every point a triangle uses goes to
// {half + (u - fit.cu) * fit.scale, half - (v - fit.cv) * fit.scale, -w}, half = size / 2, and every
// triangle is then drawn in mesh order with raster_triangle in the flat grey its normal gets from the
// view's fixed light.
//
// Returns the image, its scale set to fit.scale, or the first failure that applies, in this order:
// bad_size for a size outside 16..4096; bad_point when a triangle's index is past mesh.points or a
// point a triangle uses has a non-finite coordinate; flat when fit.scale is not finite and greater
// than zero, or fit.cu or fit.cv is not finite. A mesh with no triangles is not an error: the result
// is the white image with every depth +infinity.
//
// Cost: O(points + triangles + pixels covered). Thread safety: reads the mesh and the fit and builds a
// new image, so two calls over the same mesh may run at the same time.
inline RenderResult render_mesh_fit(const TriMesh& mesh, View view, std::uint32_t size,
                                    const ViewFit& fit) {
  RenderResult result;
  if (size < 16 || size > 4096) {
    result.error = RenderError::bad_size;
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

  if (!std::isfinite(fit.scale) || !(fit.scale > 0.0) || !std::isfinite(fit.cu) || !std::isfinite(fit.cv)) {
    result.error = RenderError::flat;
    return result;
  }

  // The view coordinates of every point a triangle uses, projected at the given fit.
  const ViewFrame f = view_frame(view);
  const double scale = fit.scale;
  const double cu = fit.cu;
  const double cv = fit.cv;
  const double half = static_cast<double>(size) / 2.0;
  std::vector<RasterPoint> proj(np);
  for (std::size_t k = 0; k < np; ++k) {
    if (!used[k]) continue;
    const cad::math::Vec3 d = mesh.points[k] - cad::math::Point3{0.0, 0.0, 0.0};
    const double u = dot(d, f.right);
    const double v = dot(d, f.up);
    const double w = dot(d, f.toward);
    proj[k] = {half + (u - cu) * scale, half - (v - cv) * scale, -w};
  }

  result.scale = scale;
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

// Draws a mesh into a new size x size grey-shaded orthographic view of it: fit_view of the one mesh
// and then render_mesh_fit with that fit.
//
// Inputs: the mesh to draw; the view; the image side in pixels, valid from 16 to 4096 inclusive.
//
// Returns the image, or the error of the fit if it failed — bad_size for a size outside 16..4096,
// empty when the mesh has no triangles, bad_point when a triangle's index is past mesh.points or a
// point a triangle uses has a non-finite coordinate, flat when the projected points have no extent,
// i.e. max(umax - umin, vmax - vmin) is not greater than zero, which a NaN extent also gives — with an
// empty image and scale 0. The steps are in that order, so a mesh that is both empty and badly sized
// reports bad_size.
//
// On success the result's scale is the pixels per mm the fit used, 0.9 * size / extent; a refusal leaves
// it 0. `cad render` divides a width in pixels by it to get the outline step in mm (D-059 point 2).
inline RenderResult render_mesh(const TriMesh& mesh, View view, std::uint32_t size) {
  const FitResult fitted = fit_view(std::span<const TriMesh>(&mesh, 1), view, size);
  if (fitted.error != RenderError::none) {
    RenderResult result;
    result.error = fitted.error;
    return result;
  }
  return render_mesh_fit(mesh, view, size, fitted.fit);
}

}  // namespace cad::mesh
