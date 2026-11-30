// render_diff_test.cpp — acceptance tests for T-426: diff_image, the per-pixel comparison of an old and a
// new depth image drawn with one fit (cad/mesh/render_diff.hpp; D-064 point 3).
//
// - each class: background, unchanged (the new pixel), added (green from the new grey), removed (red
//   from the old grey); the depth is the nearer one; the tolerance boundary; the integer colour rule;
// - two boxes drawn with one fit: a deeper pocket seen from the top is red, a raised block green;
// - refusals: different sizes, bad arrays, a bad tolerance.
#include "cad/mesh/render_diff.hpp"
#include "cad_test.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <vector>

#include "cad/mesh/raster.hpp"
#include "cad/mesh/render.hpp"

namespace mm = cad::mesh;
using C = std::array<std::uint8_t, 3>;
using cad::math::Point3;

namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();

// One row of pixels: depth d[i] (kInf = not drawn) in grey g[i].
mm::Image row(const std::vector<double>& d, const std::vector<std::uint8_t>& g) {
  mm::Image im = mm::make_image(static_cast<std::uint32_t>(d.size()), 1, C{255, 255, 255});
  for (std::size_t i = 0; i < d.size(); ++i) {
    if (!(d[i] < kInf)) continue;
    im.depth[i] = d[i];
    im.rgb[3 * i] = im.rgb[3 * i + 1] = im.rgb[3 * i + 2] = g[i];
  }
  return im;
}

C at(const mm::Image& im, std::size_t i) { return C{im.rgb[3 * i], im.rgb[3 * i + 1], im.rgb[3 * i + 2]}; }

bool same(double a, double b) { return !(a < b) && !(a > b); }

// A box [x0, x1] x [y0, y1] x [z0, z1].
void add_box(mm::TriMesh& m, double x0, double x1, double y0, double y1, double z0, double z1) {
  const auto base = static_cast<std::uint32_t>(m.points.size());
  for (int k = 0; k < 8; ++k)
    m.points.push_back(Point3{(k & 1) ? x1 : x0, (k & 2) ? y1 : y0, (k & 4) ? z1 : z0});
  const std::uint32_t q[6][4] = {{0, 2, 3, 1}, {4, 5, 7, 6}, {0, 1, 5, 4}, {2, 6, 7, 3}, {0, 4, 6, 2}, {1, 3, 7, 5}};
  for (const auto& f : q) {
    m.tris.push_back({base + f[0], base + f[1], base + f[2]});
    m.tris.push_back({base + f[0], base + f[2], base + f[3]});
  }
}

}  // namespace

CAD_TEST(classes) {
  // pixel: 0 none/none, 1 same depth, 2 new nearer, 3 old nearer, 4 only new, 5 only old,
  //        6 within tol (new farther by tol), 7 just past tol.
  const mm::Image o = row({kInf, 5.0, 5.0, 1.0, kInf, 2.0, 3.0, 3.0}, {0, 100, 100, 200, 0, 150, 90, 90});
  const mm::Image n = row({kInf, 5.0, 1.0, 5.0, 4.0, kInf, 3.5, 3.5000001}, {0, 120, 200, 100, 180, 0, 80, 80});
  const std::optional<mm::Image> d = mm::diff_image(o, n, 0.5);
  CAD_REQUIRE(d.has_value() && d->width == 8u && d->height == 1u && d->rgb.size() == 24u && d->depth.size() == 8u);
  CAD_CHECK(at(*d, 0) == (C{255, 255, 255}) && !(d->depth[0] < kInf));
  CAD_CHECK(at(*d, 1) == (C{120, 120, 120}) && same(d->depth[1], 5.0));          // unchanged: the new pixel
  CAD_CHECK(at(*d, 2) == (C{90, 200, 90}) && same(d->depth[2], 1.0));            // added: 200 * 9 / 20 = 90
  CAD_CHECK(at(*d, 3) == (C{200, 90, 90}) && same(d->depth[3], 1.0));            // removed: the old grey 200
  CAD_CHECK(at(*d, 4) == (C{81, 180, 81}) && same(d->depth[4], 4.0));            // 180 * 9 / 20 = 81
  CAD_CHECK(at(*d, 5) == (C{150, 67, 67}) && same(d->depth[5], 2.0));            // 150 * 9 / 20 = 67 (67.5 down)
  CAD_CHECK(at(*d, 6) == (C{80, 80, 80}) && same(d->depth[6], 3.0));             // |0.5| <= tol; the nearer depth
  CAD_CHECK(at(*d, 7) == (C{90, 40, 40}) && same(d->depth[7], 3.0));             // past tol: old nearer, removed
  // tol 0: only exact equality is unchanged.
  const std::optional<mm::Image> z = mm::diff_image(o, n, 0.0);
  CAD_REQUIRE(z.has_value());
  CAD_CHECK(at(*z, 1) == (C{120, 120, 120}) && at(*z, 6) == (C{90, 40, 40}));
  // An image against itself: every drawn pixel unchanged.
  const std::optional<mm::Image> s = mm::diff_image(n, n, 0.0);
  CAD_CHECK(s.has_value() && s->rgb == n.rgb && s->depth == n.depth);
}

CAD_TEST(parts_from_the_top) {
  // Old: a plate 100 x 60 x 20. New: the same plate with a 20 mm square pocket 5 deep at (40..60, 20..40)
  // (built from boxes) and a block 10 high on top at (75..95, 5..15).
  mm::TriMesh old_m, new_m;
  add_box(old_m, 0, 100, 0, 60, 0, 20);
  add_box(new_m, 0, 100, 0, 20, 0, 20);
  add_box(new_m, 0, 100, 40, 60, 0, 20);
  add_box(new_m, 0, 40, 20, 40, 0, 20);
  add_box(new_m, 60, 100, 20, 40, 0, 20);
  add_box(new_m, 40, 60, 20, 40, 0, 15);
  add_box(new_m, 75, 95, 5, 15, 20, 30);
  const std::vector<mm::TriMesh> both = {old_m, new_m};
  const mm::FitResult f = mm::fit_view(std::span<const mm::TriMesh>(both.data(), 2), mm::View::top, 200);
  CAD_REQUIRE(f.error == mm::RenderError::none);
  const mm::RenderResult ro = mm::render_mesh_fit(old_m, mm::View::top, 200, f.fit);
  const mm::RenderResult rn = mm::render_mesh_fit(new_m, mm::View::top, 200, f.fit);
  const std::optional<mm::Image> d = mm::diff_image(ro.image, rn.image, 1.0 / f.fit.scale);
  CAD_REQUIRE(d.has_value());
  // scale 1.8 px/mm, the box centred at (50, 30): pixel column i = 100 + (x - 50) * 1.8, row j = 100 - (y - 30) * 1.8.
  const auto px = [&](double x, double y) {
    const auto i = static_cast<std::size_t>(100.0 + (x - 50.0) * 1.8);
    const auto j = static_cast<std::size_t>(100.0 - (y - 30.0) * 1.8);
    return at(*d, j * 200 + i);
  };
  const C top = at(rn.image, 100 * 200 + 20);  // a pixel of the plate's top in the new image
  CAD_CHECK(px(20.0, 30.0) == top);                         // unchanged top
  CAD_CHECK(px(50.0, 30.0)[0] > px(50.0, 30.0)[1]);         // the pocket: red
  CAD_CHECK(px(85.0, 10.0)[1] > px(85.0, 10.0)[0]);         // the block: green
  CAD_CHECK(px(-3.0, 30.0) == (C{255, 255, 255}));          // the margin left of the plate: background
}

CAD_TEST(refusals) {
  const mm::Image a = row({1.0, 2.0}, {100, 100});
  const mm::Image b = row({1.0, 2.0, 3.0}, {100, 100, 100});
  CAD_CHECK(!mm::diff_image(a, b, 0.5).has_value());
  // The same number of pixels in another shape: 2 x 1 against 1 x 2.
  mm::Image column = mm::make_image(1, 2, C{255, 255, 255});
  column.depth = {1.0, 2.0};
  CAD_CHECK(!mm::diff_image(a, column, 0.5).has_value() && !mm::diff_image(column, a, 0.5).has_value());
  for (const double t : {-0.1, std::numeric_limits<double>::quiet_NaN(), kInf})
    CAD_CHECK(!mm::diff_image(a, a, t).has_value());
  mm::Image short_depth = a;
  short_depth.depth.pop_back();
  CAD_CHECK(!mm::diff_image(short_depth, a, 0.5).has_value() && !mm::diff_image(a, short_depth, 0.5).has_value());
  mm::Image short_rgb = a;
  short_rgb.rgb.pop_back();
  CAD_CHECK(!mm::diff_image(short_rgb, a, 0.5).has_value() && !mm::diff_image(a, short_rgb, 0.5).has_value());
  const mm::Image empty = mm::make_image(0, 0, C{255, 255, 255});
  const std::optional<mm::Image> e = mm::diff_image(empty, empty, 0.5);
  CAD_CHECK(e.has_value() && e->rgb.empty() && e->depth.empty());
}
