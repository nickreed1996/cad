// render_fit_test.cpp — acceptance tests for T-425: fit_view and render_mesh_fit, render_mesh's fit and
// draw as two steps, so several meshes can be drawn in one view (cad/mesh/render.hpp; D-064 point 2).
//
// - render_mesh is fit_view of the mesh alone then render_mesh_fit: the same image, depth and scale;
// - the fit of two meshes is the box of both: its scale and centre; each mesh drawn with it lands where
//   the other would put it (a mesh and a copy moved along X fill the two halves);
// - an empty mesh drawn with a fit is the background; errors in their order, and a bad fit.
#include "cad/mesh/render.hpp"
#include "cad_test.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <vector>

namespace mm = cad::mesh;
using cad::math::Point3;

namespace {

// A box [x0, x0 + a] x [0, b] x [0, c], twelve triangles.
mm::TriMesh box(double x0, double a, double b, double c) {
  mm::TriMesh m;
  for (int k = 0; k < 8; ++k)
    m.points.push_back(Point3{x0 + ((k & 1) ? a : 0.0), (k & 2) ? b : 0.0, (k & 4) ? c : 0.0});
  const std::uint32_t q[6][4] = {{0, 2, 3, 1}, {4, 5, 7, 6}, {0, 1, 5, 4}, {2, 6, 7, 3}, {0, 4, 6, 2}, {1, 3, 7, 5}};
  for (const auto& f : q) {
    m.tris.push_back({f[0], f[1], f[2]});
    m.tris.push_back({f[0], f[2], f[3]});
  }
  return m;
}

bool same(double a, double b) { return !(a < b) && !(a > b); }

std::size_t drawn(const mm::Image& im, std::uint32_t i0, std::uint32_t i1) {
  std::size_t n = 0;
  for (std::uint32_t j = 0; j < im.height; ++j)
    for (std::uint32_t i = i0; i < i1; ++i)
      if (im.depth[std::size_t{j} * im.width + i] < std::numeric_limits<double>::infinity()) ++n;
  return n;
}

}  // namespace

CAD_TEST(render_mesh_is_fit_then_draw) {
  const mm::TriMesh m = box(3.0, 40.0, 25.0, 10.0);
  for (const mm::View v : {mm::View::iso, mm::View::top, mm::View::front, mm::View::right}) {
    const mm::RenderResult a = mm::render_mesh(m, v, 97);
    const mm::FitResult f = mm::fit_view(std::span<const mm::TriMesh>(&m, 1), v, 97);
    CAD_REQUIRE(a.error == mm::RenderError::none && f.error == mm::RenderError::none);
    const mm::RenderResult b = mm::render_mesh_fit(m, v, 97, f.fit);
    CAD_REQUIRE(b.error == mm::RenderError::none);
    CAD_CHECK(a.image.rgb == b.image.rgb && a.image.depth == b.image.depth && same(a.scale, b.scale));
    CAD_CHECK(same(f.fit.scale, a.scale));
  }
  // From the top: the box spans u 3..43, v 0..25; the larger side 40.
  const mm::FitResult t = mm::fit_view(std::span<const mm::TriMesh>(&m, 1), mm::View::top, 200);
  CAD_CHECK(same(t.fit.scale, 0.9 * 200.0 / 40.0) && same(t.fit.cu, 23.0) && same(t.fit.cv, 12.5));
}

CAD_TEST(two_meshes_one_fit) {
  const std::vector<mm::TriMesh> two = {box(0.0, 50.0, 20.0, 10.0), box(50.0, 50.0, 20.0, 10.0)};
  const mm::FitResult f = mm::fit_view(std::span<const mm::TriMesh>(two.data(), two.size()), mm::View::top, 200);
  CAD_REQUIRE(f.error == mm::RenderError::none);
  // The box of both: u 0..100, v 0..20.
  CAD_CHECK(same(f.fit.scale, 0.9 * 200.0 / 100.0) && same(f.fit.cu, 50.0) && same(f.fit.cv, 10.0));
  const mm::RenderResult left = mm::render_mesh_fit(two[0], mm::View::top, 200, f.fit);
  const mm::RenderResult right = mm::render_mesh_fit(two[1], mm::View::top, 200, f.fit);
  CAD_REQUIRE(left.error == mm::RenderError::none && right.error == mm::RenderError::none);
  CAD_CHECK(same(left.scale, f.fit.scale));
  // Each fills its own half (columns 10..100 and 100..190), nothing of the other half.
  CAD_CHECK(drawn(left.image, 0, 100) > 0u && drawn(left.image, 100, 200) == 0u);
  CAD_CHECK(drawn(right.image, 100, 200) > 0u && drawn(right.image, 0, 100) == 0u);
  CAD_CHECK(drawn(left.image, 0, 100) == drawn(right.image, 100, 200));
  // Alone, each would fill the whole width: a different image.
  CAD_CHECK(mm::render_mesh(two[0], mm::View::top, 200).image.rgb != left.image.rgb);
  // A mesh with no triangles drawn with the fit: background, no depth, the fit's scale.
  const mm::RenderResult none = mm::render_mesh_fit(mm::TriMesh{}, mm::View::top, 200, f.fit);
  CAD_REQUIRE(none.error == mm::RenderError::none);
  CAD_CHECK(drawn(none.image, 0, 200) == 0u && none.image.rgb == std::vector<std::uint8_t>(3u * 200u * 200u, 255) &&
            same(none.scale, f.fit.scale));
  // A point no triangle uses does not count: the fit is the triangles' box.
  mm::TriMesh stray = two[0];
  stray.points.push_back(Point3{500.0, 300.0, 0.0});
  const mm::FitResult sf = mm::fit_view(std::span<const mm::TriMesh>(&stray, 1), mm::View::top, 200);
  const mm::FitResult pf = mm::fit_view(std::span<const mm::TriMesh>(&two[0], 1), mm::View::top, 200);
  CAD_CHECK(sf.error == mm::RenderError::none && same(sf.fit.scale, pf.fit.scale) && same(sf.fit.cu, pf.fit.cu) &&
            same(sf.fit.cv, pf.fit.cv));
  // An empty mesh next to a full one does not change the fit.
  const std::vector<mm::TriMesh> with_empty = {mm::TriMesh{}, two[0]};
  const mm::FitResult g = mm::fit_view(std::span<const mm::TriMesh>(with_empty.data(), 2), mm::View::top, 200);
  const mm::FitResult h = mm::fit_view(std::span<const mm::TriMesh>(&two[0], 1), mm::View::top, 200);
  CAD_CHECK(g.error == mm::RenderError::none && same(g.fit.scale, h.fit.scale) && same(g.fit.cu, h.fit.cu) &&
            same(g.fit.cv, h.fit.cv));
}

CAD_TEST(errors) {
  const mm::TriMesh m = box(0.0, 10.0, 10.0, 10.0);
  mm::TriMesh bad = m;
  bad.points[3].x = std::numeric_limits<double>::quiet_NaN();
  mm::TriMesh past = m;
  past.tris.push_back({0u, 1u, 99u});
  const std::vector<mm::TriMesh> empties = {mm::TriMesh{}, mm::TriMesh{}};
  const std::vector<mm::TriMesh> with_bad = {m, bad};
  const auto fit = [](const std::vector<mm::TriMesh>& v, std::uint32_t size) {
    return mm::fit_view(std::span<const mm::TriMesh>(v.data(), v.size()), mm::View::iso, size).error;
  };
  CAD_CHECK(fit({m}, 15) == mm::RenderError::bad_size && fit({m}, 4097) == mm::RenderError::bad_size);
  CAD_CHECK(fit(empties, 8) == mm::RenderError::bad_size);  // size first
  CAD_CHECK(fit(empties, 64) == mm::RenderError::empty && fit({}, 64) == mm::RenderError::empty);
  mm::TriMesh points_only;  // points but no triangle: nothing to draw
  points_only.points = {Point3{0.0, 0.0, 0.0}, Point3{5.0, 0.0, 0.0}};
  CAD_CHECK(fit({points_only}, 64) == mm::RenderError::empty);
  CAD_CHECK(fit(with_bad, 64) == mm::RenderError::bad_point && fit({past}, 64) == mm::RenderError::bad_point);
  mm::TriMesh flat;  // three points on the view's line of sight from the top
  flat.points = {Point3{1.0, 1.0, 0.0}, Point3{1.0, 1.0, 1.0}, Point3{1.0, 1.0, 2.0}};
  flat.tris = {{0u, 1u, 2u}};
  CAD_CHECK(mm::fit_view(std::span<const mm::TriMesh>(&flat, 1), mm::View::top, 64).error == mm::RenderError::flat);
  // render_mesh_fit: size, points, then the fit.
  const mm::FitResult f = mm::fit_view(std::span<const mm::TriMesh>(&m, 1), mm::View::iso, 64);
  CAD_CHECK(mm::render_mesh_fit(m, mm::View::iso, 8, f.fit).error == mm::RenderError::bad_size);
  CAD_CHECK(mm::render_mesh_fit(bad, mm::View::iso, 64, f.fit).error == mm::RenderError::bad_point);
  CAD_CHECK(mm::render_mesh_fit(past, mm::View::iso, 64, f.fit).error == mm::RenderError::bad_point);
  for (const double s : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {
    mm::ViewFit vf = f.fit;
    vf.scale = s;
    const mm::RenderResult r = mm::render_mesh_fit(m, mm::View::iso, 64, vf);
    CAD_CHECK(r.error == mm::RenderError::flat && r.image.rgb.empty() && !(r.scale > 0.0));
  }
  mm::ViewFit nan_centre = f.fit;
  nan_centre.cu = std::numeric_limits<double>::quiet_NaN();
  CAD_CHECK(mm::render_mesh_fit(m, mm::View::iso, 64, nan_centre).error == mm::RenderError::flat);
}
