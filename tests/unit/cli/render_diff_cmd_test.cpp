// render_diff_cmd_test.cpp — acceptance tests for T-428: run_render_diff, `cad render --diff OLD FILE`
// without the file system (cad/cli/render_diff_cmd.hpp; D-064).
//
// - the bytes: both parts meshed, one fit, each drawn with it, diff_image with tol 1 / scale, outlines
//   with step 4 / scale, png_rgb — exactly; the line names FILE's part;
// - a part against itself is run_render's image; a deeper pocket is red (removed), a shallower one green
//   (added), nothing else changes colour;
// - refusals with the lines `cad render` prints, FILE's before OLD's, OLD's naming OLD.
#include "cad/cli/render_diff_cmd.hpp"
#include "cad_test.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "cad/cli/build_run.hpp"
#include "cad/io/png.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/mesh/outline.hpp"
#include "cad/mesh/render.hpp"
#include "cad/mesh/render_diff.hpp"
#include "cad/model/build.hpp"

namespace c = cad::cli;
namespace mm = cad::mesh;

namespace {

std::string plate(const char* name, const char* depth, const char* length = "100") {
  return std::string("part \"") + name + "\" {\n  units mm\n  process mill_3axis { stock block(" + length + ", 60, 20) }\n"
         "  setup top { access +Z }\n  op pocket \"win\" {\n    setup top\n"
         "    profile rect(center: (50, 30), size: (40, 20))\n    depth " + depth + "\n  }\n}\n";
}

c::RenderOptions opts(mm::View v, std::uint32_t size) {
  c::RenderOptions o;
  o.file = "new.part";
  o.diff = "old.part";
  o.out = "d.png";
  o.view = v;
  o.size = size;
  return o;
}

mm::TriMesh mesh_of(const std::string& src) {
  cad::lang::SyntaxTree tree;
  std::vector<cad::lang::Diagnostic> d;
  if (!cad::lang::parse_file(cad::lang::tokenize(src), tree, d)) return {};
  const cad::model::BuildResult b = cad::model::build_part(tree, tree.root, c::kBuildTolerance);
  if (b.error != cad::model::BuildError::none) return {};
  const mm::PartMesh pm = mm::part_mesh(b.state.body);
  return pm.ok ? pm.mesh : mm::TriMesh{};
}

// The diff image the rule makes, outlined, for old and new sources.
std::optional<mm::Image> expected(const std::string& old_src, const std::string& new_src, mm::View v, std::uint32_t size) {
  const std::vector<mm::TriMesh> m = {mesh_of(old_src), mesh_of(new_src)};
  const mm::FitResult f = mm::fit_view(std::span<const mm::TriMesh>(m.data(), 2), v, size);
  if (f.error != mm::RenderError::none) return std::nullopt;
  const mm::RenderResult ro = mm::render_mesh_fit(m[0], v, size, f.fit);
  const mm::RenderResult rn = mm::render_mesh_fit(m[1], v, size, f.fit);
  std::optional<mm::Image> d = mm::diff_image(ro.image, rn.image, 1.0 / f.fit.scale);
  if (d) mm::draw_outlines(*d, 4.0 / f.fit.scale, {40, 40, 40});
  return d;
}

std::size_t reds(const mm::Image& im) {
  std::size_t n = 0;
  for (std::size_t k = 0; k + 2 < im.rgb.size(); k += 3)
    if (im.rgb[k] > im.rgb[k + 1] && im.rgb[k + 1] == im.rgb[k + 2]) ++n;
  return n;
}
std::size_t greens(const mm::Image& im) {
  std::size_t n = 0;
  for (std::size_t k = 0; k + 2 < im.rgb.size(); k += 3)
    if (im.rgb[k + 1] > im.rgb[k] && im.rgb[k] == im.rgb[k + 2]) ++n;
  return n;
}

}  // namespace

CAD_TEST(the_bytes) {
  const std::string old_src = plate("plate", "5");
  for (const char* depth : {"8", "3"}) {
    const std::string new_src = plate("plate2", depth);
    for (const mm::View v : {mm::View::top, mm::View::iso}) {
      const c::RenderRun r = c::run_render_diff(old_src, new_src, opts(v, 120));
      CAD_REQUIRE(r.status == 0 && r.err.empty());
      CAD_CHECK(r.out == "plate2: wrote d.png\n");
      const std::optional<mm::Image> d = expected(old_src, new_src, v, 120);
      CAD_REQUIRE(d.has_value());
      CAD_CHECK(r.bytes == cad::io::png_rgb(120, 120, d->rgb));
    }
  }
}

CAD_TEST(one_fit_for_both) {
  // The new stock is longer: the fit is the box of both, so the old plate is drawn smaller than alone.
  const std::string old_src = plate("plate", "5");
  const std::string new_src = plate("plate", "5", "130");
  const c::RenderRun r = c::run_render_diff(old_src, new_src, opts(mm::View::top, 120));
  CAD_REQUIRE(r.status == 0);
  const std::optional<mm::Image> d = expected(old_src, new_src, mm::View::top, 120);
  CAD_REQUIRE(d.has_value());
  CAD_CHECK(r.bytes == cad::io::png_rgb(120, 120, d->rgb));
  CAD_CHECK(greens(*d) > 100u);  // the added 30 mm
}

CAD_TEST(what_it_shows) {
  const std::string old_src = plate("plate", "5");
  // Against itself: run_render's image.
  const c::RenderRun same = c::run_render_diff(old_src, old_src, opts(mm::View::iso, 120));
  c::RenderOptions plain = opts(mm::View::iso, 120);
  plain.diff.clear();
  CAD_CHECK(same.status == 0 && same.bytes == c::run_render(old_src, plain).bytes);
  // Deeper: the pocket's floor is red from the top, nothing green.
  const std::optional<mm::Image> deeper = expected(old_src, plate("plate", "8"), mm::View::top, 200);
  CAD_REQUIRE(deeper.has_value());
  CAD_CHECK(reds(*deeper) > 1000u && greens(*deeper) == 0u);
  // Shallower: green, nothing red.
  const std::optional<mm::Image> shallower = expected(old_src, plate("plate", "3"), mm::View::top, 200);
  CAD_REQUIRE(shallower.has_value());
  CAD_CHECK(greens(*shallower) > 1000u && reds(*shallower) == 0u);
  // The file names do not reach the bytes.
  c::RenderOptions other = opts(mm::View::top, 120);
  other.file = "x/y.part";
  other.diff = "z.part";
  other.out = "w.png";
  const c::RenderRun a = c::run_render_diff(old_src, plate("p", "8"), opts(mm::View::top, 120));
  const c::RenderRun b = c::run_render_diff(old_src, plate("p", "8"), other);
  CAD_CHECK(a.status == 0 && b.status == 0 && a.bytes == b.bytes && b.out == "p: wrote w.png\n");
}

CAD_TEST(refusals) {
  const std::string good = plate("plate", "5");
  const std::string bad_parse = "part \"p\" {\n  units mm\n  process {\n}\n";
  const std::string not_part = "assembly \"a\" {\n}\n";
  const std::string bad_build =
      "part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n"
      "  setup top { access +Z }\n  op face_mill \"f\" {\n    setup top\n    depth 30\n  }\n}\n";
  const auto refused = [](const c::RenderRun& r, const std::string& line) {
    return r.status == 1 && r.out.empty() && r.bytes.empty() && r.err == line;
  };
  const c::RenderOptions o = opts(mm::View::iso, 64);
  CAD_CHECK(refused(c::run_render_diff(good, bad_parse, o), "new.part:5:1: error: expected '}'\n"));
  CAD_CHECK(refused(c::run_render_diff(bad_parse, good, o), "old.part:5:1: error: expected '}'\n"));
  CAD_CHECK(refused(c::run_render_diff(good, not_part, o), "new.part:1:1: error: not a part: cad render renders `part` files\n"));
  CAD_CHECK(refused(c::run_render_diff(not_part, good, o), "old.part:1:1: error: not a part: cad render renders `part` files\n"));
  CAD_CHECK(refused(c::run_render_diff(good, bad_build, o), "new.part:5:3: error: op \"f\": op: too_deep\n"));
  CAD_CHECK(refused(c::run_render_diff(bad_build, good, o), "old.part:5:3: error: op \"f\": op: too_deep\n"));
  // Both bad: FILE's line.
  CAD_CHECK(refused(c::run_render_diff(bad_build, bad_parse, o), "new.part:5:1: error: expected '}'\n"));
  // render's own refusal, naming FILE.
  CAD_CHECK(refused(c::run_render_diff(good, good, opts(mm::View::iso, 8)), "new.part: error: cannot render: bad size\n"));
}
