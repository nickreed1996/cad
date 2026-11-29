// render_test.cpp — acceptance tests for T-410: view_frame and render_mesh draw a triangle mesh as a
// flat-shaded orthographic image (cad/mesh/render.hpp; D-058 points 2 to 4).
//
// - the four frames: exact, unit, right x up == toward;
// - a box 10 x 6 x 4 seen from the top and the front: the fitted rectangle's pixels exactly, the grey
//   of a face seen straight on; from iso: three faces, three greys, as the light formula gives;
// - the nearer of two triangles shows, in either order; a triangle with no area is skipped;
// - the same bytes twice; errors: bad_size, empty, bad_point, flat.
#include "cad/mesh/render.hpp"
#include "cad_test.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <set>
#include <vector>

#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/mesh/body_mesh.hpp"
#include "cad/mesh/raster.hpp"

namespace m = cad::mesh;
using cad::math::Point3;
using cad::math::Vec3;

namespace {

// A box from (0, 0, 0) to (x, y, z) in 12 triangles, wound either way at random-ish.
m::TriMesh box(double x, double y, double z) {
  m::TriMesh t;
  t.points = {{0, 0, 0}, {x, 0, 0}, {x, y, 0}, {0, y, 0}, {0, 0, z}, {x, 0, z}, {x, y, z}, {0, y, z}};
  t.tris = {{0, 2, 1}, {0, 3, 2}, {4, 5, 6}, {6, 7, 4}, {0, 1, 5}, {5, 4, 0},
            {1, 2, 6}, {1, 6, 5}, {2, 3, 7}, {7, 6, 2}, {3, 0, 4}, {4, 7, 3}};
  return t;
}

std::size_t count_not(const m::Image& im, std::uint8_t grey) {
  std::size_t n = 0;
  for (std::size_t k = 0; k < im.rgb.size(); k += 3)
    if (im.rgb[k] != grey) ++n;
  return n;
}

std::uint8_t grey_at(const m::Image& im, std::uint32_t i, std::uint32_t j) { return im.rgb[3u * (std::size_t{j} * im.width + i)]; }

// The grey of a face whose unit normal (turned to the viewer) is n, in frame f.
int grey_of(Vec3 n, const m::ViewFrame& f) {
  Vec3 l = f.right * (-0.4) + f.up * 0.6 + f.toward * 0.7;
  l = l / cad::math::length(l);
  return 60 + static_cast<int>(std::floor(170.0 * std::max(0.0, cad::math::dot(n, l)) + 0.5));
}

bool same(Vec3 a, Vec3 b) { return cad::math::length(a - b) < 1e-15; }

}  // namespace

CAD_TEST(frames) {
  const double s2 = std::sqrt(2.0), s3 = std::sqrt(3.0), s6 = std::sqrt(6.0);
  const m::ViewFrame iso = m::view_frame(m::View::iso);
  CAD_CHECK(same(iso.right, Vec3{1 / s2, 1 / s2, 0}) && same(iso.up, Vec3{-1 / s6, 1 / s6, 2 / s6}) &&
            same(iso.toward, Vec3{1 / s3, -1 / s3, 1 / s3}));
  const m::ViewFrame top = m::view_frame(m::View::top);
  CAD_CHECK(same(top.right, Vec3{1, 0, 0}) && same(top.up, Vec3{0, 1, 0}) && same(top.toward, Vec3{0, 0, 1}));
  const m::ViewFrame front = m::view_frame(m::View::front);
  CAD_CHECK(same(front.right, Vec3{1, 0, 0}) && same(front.up, Vec3{0, 0, 1}) && same(front.toward, Vec3{0, -1, 0}));
  const m::ViewFrame right = m::view_frame(m::View::right);
  CAD_CHECK(same(right.right, Vec3{0, 1, 0}) && same(right.up, Vec3{0, 0, 1}) && same(right.toward, Vec3{1, 0, 0}));
  for (const m::View v : {m::View::iso, m::View::top, m::View::front, m::View::right}) {
    const m::ViewFrame f = m::view_frame(v);
    CAD_CHECK(cad::math::length(cad::math::cross(f.right, f.up) - f.toward) < 1e-15);
  }
}

CAD_TEST(box_views) {
  const m::TriMesh b = box(10, 6, 4);
  // Top, 100 px: scale 9, x from 5 to 95, y from 23 (y = 6) to 77 (y = 0): 90 x 54 pixels.
  {
    const m::RenderResult r = m::render_mesh(b, m::View::top, 100);
    CAD_REQUIRE(r.error == m::RenderError::none && r.image.width == 100u && r.image.height == 100u);
    CAD_CHECK(r.image.rgb.size() == 30000u);
    const int g = grey_of(Vec3{0, 0, 1}, m::view_frame(m::View::top));
    CAD_CHECK(g == 178);
    CAD_CHECK(count_not(r.image, 255) == 90u * 54u);
    CAD_CHECK(grey_at(r.image, 5, 23) == g && grey_at(r.image, 94, 76) == g && grey_at(r.image, 50, 50) == g);
    CAD_CHECK(grey_at(r.image, 4, 50) == 255 && grey_at(r.image, 95, 50) == 255 && grey_at(r.image, 50, 22) == 255 &&
              grey_at(r.image, 50, 77) == 255);
  }
  // Front, 100 px: x from 5 to 95, z from 0 (y = 68) to 4 (y = 32): 90 x 36, the face y = 0 straight on.
  {
    const m::RenderResult r = m::render_mesh(b, m::View::front, 100);
    CAD_REQUIRE(r.error == m::RenderError::none);
    CAD_CHECK(count_not(r.image, 255) == 90u * 36u);
    CAD_CHECK(grey_at(r.image, 50, 50) == grey_of(Vec3{0, -1, 0}, m::view_frame(m::View::front)));
  }
  // Right, 64 px: y across (extent 6), z up; the face x = 10.
  {
    const m::RenderResult r = m::render_mesh(b, m::View::right, 64);
    CAD_REQUIRE(r.error == m::RenderError::none && r.image.width == 64u);
    CAD_CHECK(grey_at(r.image, 32, 32) == grey_of(Vec3{1, 0, 0}, m::view_frame(m::View::right)));
  }
  // Iso: the top, the front (y = 0) and the right (x = 10) are seen, in three greys.
  {
    const m::RenderResult r = m::render_mesh(b, m::View::iso, 200);
    CAD_REQUIRE(r.error == m::RenderError::none);
    const m::ViewFrame f = m::view_frame(m::View::iso);
    const std::set<int> want = {255, grey_of(Vec3{0, 0, 1}, f), grey_of(Vec3{0, -1, 0}, f), grey_of(Vec3{1, 0, 0}, f)};
    CAD_CHECK(want.size() == 4u);
    std::set<int> got;
    bool grey_pixels = true;
    for (std::size_t k = 0; k < r.image.rgb.size(); k += 3) {
      got.insert(r.image.rgb[k]);
      grey_pixels = grey_pixels && r.image.rgb[k] == r.image.rgb[k + 1] && r.image.rgb[k] == r.image.rgb[k + 2];
    }
    CAD_CHECK(got == want && grey_pixels);
    // The same bytes again; and the same with every triangle wound the other way (the normal is turned
    // toward the viewer, so the winding does not matter).
    CAD_CHECK(m::render_mesh(b, m::View::iso, 200).image.rgb == r.image.rgb);
    m::TriMesh rev = b;
    for (auto& t : rev.tris) std::swap(t[1], t[2]);
    CAD_CHECK(m::render_mesh(rev, m::View::iso, 200).image.rgb == r.image.rgb);
  }
  // Up is up: a triangle in the lower left of the XY plane, seen from the top, is in the image's lower
  // left (rows grow downward).
  {
    m::TriMesh t;
    t.points = {{0, 0, 0}, {10, 0, 0}, {0, 10, 0}};
    t.tris = {{0, 1, 2}};
    const m::RenderResult r = m::render_mesh(t, m::View::top, 100);
    CAD_REQUIRE(r.error == m::RenderError::none);
    CAD_CHECK(grey_at(r.image, 10, 90) != 255 && grey_at(r.image, 90, 10) == 255 && grey_at(r.image, 10, 10) != 255 &&
              grey_at(r.image, 80, 90) != 255);
  }
}

CAD_TEST(depth_and_skips) {
  // A square at z = 0 over [0, 10]^2 and a tilted triangle above it (z 1 to 3): from the top, the middle
  // shows the triangle's grey in either order.
  const std::vector<Point3> pts = {{0, 0, 0}, {10, 0, 0}, {10, 10, 0}, {0, 10, 0}, {2, 2, 1}, {8, 2, 1}, {5, 8, 3}};
  const Vec3 n = cad::math::cross(Vec3{6, 0, 0}, Vec3{3, 6, 2});
  const int tilted = grey_of(n / cad::math::length(n), m::view_frame(m::View::top));
  const int flat = grey_of(Vec3{0, 0, 1}, m::view_frame(m::View::top));
  CAD_REQUIRE(tilted != flat);
  for (int order = 0; order < 2; ++order) {
    m::TriMesh t;
    t.points = pts;
    if (order == 0) t.tris = {{0, 1, 2}, {0, 2, 3}, {4, 5, 6}};
    else t.tris = {{4, 5, 6}, {0, 1, 2}, {0, 2, 3}};
    const m::RenderResult r = m::render_mesh(t, m::View::top, 100);
    CAD_REQUIRE(r.error == m::RenderError::none);
    CAD_CHECK(grey_at(r.image, 50, 50) == tilted && grey_at(r.image, 10, 10) == flat);
  }
  // A triangle with no area beside a real one: skipped, no harm.
  m::TriMesh t;
  t.points = {{0, 0, 0}, {10, 0, 0}, {0, 10, 0}, {5, 5, 0}};
  t.tris = {{0, 1, 2}, {0, 3, 3}};
  const m::RenderResult r = m::render_mesh(t, m::View::top, 32);
  CAD_CHECK(r.error == m::RenderError::none && count_not(r.image, 255) > 0u);
}

CAD_TEST(errors) {
  const m::TriMesh b = box(1, 1, 1);
  CAD_CHECK(m::render_mesh(b, m::View::top, 15).error == m::RenderError::bad_size);
  CAD_CHECK(m::render_mesh(b, m::View::top, 4097).error == m::RenderError::bad_size);
  CAD_CHECK(m::render_mesh(b, m::View::top, 16).error == m::RenderError::none);
  CAD_CHECK(m::render_mesh(b, m::View::top, 4096).image.width == 4096u);
  const m::RenderResult e = m::render_mesh(m::TriMesh{}, m::View::top, 64);
  CAD_CHECK(e.error == m::RenderError::empty && e.image.rgb.empty());
  CAD_CHECK(m::render_mesh(m::TriMesh{}, m::View::top, 8).error == m::RenderError::bad_size);  // size first
  m::TriMesh bad = b;
  bad.tris.push_back({0, 1, 8});
  CAD_CHECK(m::render_mesh(bad, m::View::top, 64).error == m::RenderError::bad_point);
  m::TriMesh nan = b;
  nan.points[6].z = std::numeric_limits<double>::quiet_NaN();
  CAD_CHECK(m::render_mesh(nan, m::View::top, 64).error == m::RenderError::bad_point);
  m::TriMesh unused = b;
  unused.points.push_back({std::numeric_limits<double>::infinity(), 0, 0});  // no triangle uses it
  CAD_CHECK(m::render_mesh(unused, m::View::top, 64).error == m::RenderError::none);
  m::TriMesh one;
  one.points = {{1, 2, 3}, {1, 2, 3}, {1, 2, 3}};
  one.tris = {{0, 1, 2}};
  CAD_CHECK(m::render_mesh(one, m::View::iso, 64).error == m::RenderError::flat);
  // A vertical square seen from the top has extent in u, so it is not flat: it renders and draws nothing,
  // its triangles having no area in the image.
  m::TriMesh wall;
  wall.points = {{0, 0, 0}, {10, 0, 0}, {10, 0, 5}, {0, 0, 5}};
  wall.tris = {{0, 1, 2}, {0, 2, 3}};
  const m::RenderResult w = m::render_mesh(wall, m::View::top, 32);
  CAD_CHECK(w.error == m::RenderError::none && count_not(w.image, 255) == 0u);
}
