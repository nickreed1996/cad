// render_outline_test.cpp — acceptance tests for T-414: render_mesh reports its scale, and `cad render`
// outlines its image with draw_outlines(image, 4 / scale, (40, 40, 40)) before writing the PNG (D-059).
//
// - RenderResult::scale: 0.9 * size / extent on success, the larger side of the view's box; 0 on a refusal;
// - run_render's bytes: exactly png_rgb of render_mesh's image outlined with step 4 / scale, for the
//   iso and top views; the outline changes the image (the top view's pocket is now visible) and every
//   line pixel is (40, 40, 40).
#include "cad/cli/render_cmd.hpp"
#include "cad_test.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "cad/cli/build_run.hpp"
#include "cad/io/png.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/mesh/outline.hpp"
#include "cad/mesh/render.hpp"
#include "cad/model/build.hpp"

namespace c = cad::cli;
namespace mm = cad::mesh;

namespace {

const char* const kPart =
    "part \"plate\" {\n"
    "  units mm\n"
    "  process mill_3axis { stock block(100, 60, 20) }\n"
    "  setup top { access +Z }\n"
    "  op pocket \"win\" {\n    setup top\n    profile rect(center: (50, 30), size: (40, 20))\n    depth 5\n  }\n"
    "}\n";

bool zero(double x) { return !(x < 0.0) && !(x > 0.0); }
bool same(double a, double b) { return !(a < b) && !(a > b); }

c::RenderOptions opts(mm::View v, std::uint32_t size) {
  c::RenderOptions o;
  o.file = "p.part";
  o.out = "p.png";
  o.view = v;
  o.size = size;
  return o;
}

mm::TriMesh plate_mesh() {
  cad::lang::SyntaxTree tree;
  std::vector<cad::lang::Diagnostic> d;
  if (!cad::lang::parse_file(cad::lang::tokenize(kPart), tree, d)) return {};
  const cad::model::BuildResult b = cad::model::build_part(tree, tree.root, c::kBuildTolerance);
  if (b.error != cad::model::BuildError::none) return {};
  const c::PartMesh pm = c::part_mesh(b.state.body);
  return pm.ok ? pm.mesh : mm::TriMesh{};
}

std::size_t count_rgb(const std::vector<std::uint8_t>& rgb, std::array<std::uint8_t, 3> col) {
  std::size_t n = 0;
  for (std::size_t k = 0; k + 2 < rgb.size(); k += 3)
    if (rgb[k] == col[0] && rgb[k + 1] == col[1] && rgb[k + 2] == col[2]) ++n;
  return n;
}

}  // namespace

CAD_TEST(scale) {
  // One triangle 10 x 5 in the XY plane: from the top the box is 10 x 5, so scale = 0.9 * size / 10.
  mm::TriMesh t;
  t.points = {{0.0, 0.0, 0.0}, {10.0, 0.0, 0.0}, {0.0, 5.0, 0.0}};
  t.tris = {{0u, 1u, 2u}};
  {
    const mm::RenderResult r = mm::render_mesh(t, mm::View::top, 100);
    CAD_REQUIRE(r.error == mm::RenderError::none);
    CAD_CHECK(same(r.scale, 0.9 * 100.0 / 10.0));
  }
  // From the front (right = +X, up = +Z) a triangle 4 wide and 20 tall: the larger side is 20.
  mm::TriMesh f;
  f.points = {{0.0, 0.0, 0.0}, {4.0, 0.0, 0.0}, {0.0, 0.0, 20.0}};
  f.tris = {{0u, 1u, 2u}};
  {
    const mm::RenderResult r = mm::render_mesh(f, mm::View::front, 333);
    CAD_REQUIRE(r.error == mm::RenderError::none);
    CAD_CHECK(same(r.scale, 0.9 * 333.0 / 20.0));
  }
  // The plate, 100 x 60 x 20: top 100 wide, right 60 wide and 20 tall.
  const mm::TriMesh p = plate_mesh();
  CAD_REQUIRE(!p.tris.empty());
  CAD_CHECK(same(mm::render_mesh(p, mm::View::top, 400).scale, 0.9 * 400.0 / 100.0));
  CAD_CHECK(same(mm::render_mesh(p, mm::View::right, 400).scale, 0.9 * 400.0 / 60.0));
  // Refusals leave it 0.
  CAD_CHECK(zero(mm::render_mesh(t, mm::View::top, 8).scale));
  CAD_CHECK(zero(mm::render_mesh(mm::TriMesh{}, mm::View::top, 100).scale));
}

CAD_TEST(outlined_bytes) {
  const mm::TriMesh p = plate_mesh();
  CAD_REQUIRE(!p.tris.empty());
  constexpr std::array<std::uint8_t, 3> kLine{40, 40, 40};
  for (const mm::View v : {mm::View::top, mm::View::iso}) {
    for (const std::uint32_t size : {std::uint32_t{400}, std::uint32_t{97}}) {
      mm::RenderResult img = mm::render_mesh(p, v, size);
      CAD_REQUIRE(img.error == mm::RenderError::none);
      const std::vector<std::uint8_t> plain = img.image.rgb;
      const std::size_t lines = mm::draw_outlines(img.image, 4.0 / img.scale, kLine);
      CAD_CHECK(lines > 0u);
      CAD_CHECK(count_rgb(img.image.rgb, kLine) == lines + count_rgb(plain, kLine));
      const c::RenderRun r = c::run_render(kPart, opts(v, size));
      CAD_REQUIRE(r.status == 0);
      CAD_CHECK(r.bytes == cad::io::png_rgb(size, size, img.image.rgb));
      CAD_CHECK(r.bytes != cad::io::png_rgb(size, size, plain));
    }
  }
  // From the top at 400 pixels (scale 3.6, step 1.11 mm) the pocket's 5 mm step is outlined: its
  // 40 x 20 mm edge is 144 x 72 pixels, so the lines are more than the plate's own silhouette.
  mm::RenderResult top = mm::render_mesh(p, mm::View::top, 400);
  CAD_REQUIRE(top.error == mm::RenderError::none);
  const std::size_t n = mm::draw_outlines(top.image, 4.0 / top.scale, kLine);
  CAD_CHECK(n > 2u * (360u + 216u));
}
