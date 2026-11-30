// render_png_test.cpp — acceptance tests for T-415: render_png, the image steps `cad render` takes for a
// part and (D-060) for an assembly: render_mesh, draw_outlines, png_rgb (cad/cli/render_cmd.hpp).
//
// - a mesh: true, the bytes exactly png_rgb of the outlined image, status and lines untouched; run_render
//   gives the same bytes for the part the mesh came from;
// - each refusal: false, status 1, the one err line naming opt.file, no bytes; a run that already had
//   bytes or text in out keeps out and loses the bytes.
#include "cad/cli/render_cmd.hpp"
#include "cad_test.hpp"

#include <array>
#include <cstdint>
#include <limits>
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

c::RenderOptions opts(std::string file, mm::View v, std::uint32_t size) {
  c::RenderOptions o;
  o.file = std::move(file);
  o.out = "o.png";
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
  const mm::PartMesh pm = mm::part_mesh(b.state.body);
  return pm.ok ? pm.mesh : mm::TriMesh{};
}

}  // namespace

CAD_TEST(a_mesh) {
  const mm::TriMesh p = plate_mesh();
  CAD_REQUIRE(!p.tris.empty());
  for (const mm::View v : {mm::View::iso, mm::View::top}) {
    c::RenderRun run;
    run.out = "kept";
    CAD_CHECK(c::render_png(p, opts("p.part", v, 120), run));
    CAD_CHECK(run.status == 0 && run.err.empty() && run.out == "kept");
    mm::RenderResult img = mm::render_mesh(p, v, 120);
    CAD_REQUIRE(img.error == mm::RenderError::none);
    mm::draw_outlines(img.image, 4.0 / img.scale, {40, 40, 40});
    CAD_CHECK(run.bytes == cad::io::png_rgb(120, 120, img.image.rgb));
    // run_render draws the part the same way.
    CAD_CHECK(c::run_render(kPart, opts("p.part", v, 120)).bytes == run.bytes);
  }
}

CAD_TEST(refusals) {
  const mm::TriMesh p = plate_mesh();
  CAD_REQUIRE(!p.tris.empty());
  {
    c::RenderRun run;
    run.bytes = {1, 2, 3};
    run.out = "kept";
    CAD_CHECK(!c::render_png(p, opts("a.asm", mm::View::iso, 8), run));
    CAD_CHECK(run.status == 1 && run.bytes.empty() && run.out == "kept" &&
              run.err == "a.asm: error: cannot render: bad size\n");
  }
  {
    c::RenderRun run;
    CAD_CHECK(!c::render_png(mm::TriMesh{}, opts("e.part", mm::View::top, 64), run));
    CAD_CHECK(run.status == 1 && run.bytes.empty() && run.err == "e.part: error: cannot render: the part has no triangles\n");
  }
  {
    mm::TriMesh bad;
    bad.points = {{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, std::numeric_limits<double>::quiet_NaN(), 0.0}};
    bad.tris = {{0u, 1u, 2u}};
    c::RenderRun run;
    CAD_CHECK(!c::render_png(bad, opts("n.part", mm::View::top, 64), run));
    CAD_CHECK(run.status == 1 && run.err == "n.part: error: cannot render: the mesh has a bad point\n");
  }
  {
    // A triangle seen edge-on along its own normal axis, all three points on one line through the
    // view: from the top, points that differ only in z project to one place.
    mm::TriMesh flat;
    flat.points = {{5.0, 5.0, 0.0}, {5.0, 5.0, 1.0}, {5.0, 5.0, 2.0}};
    flat.tris = {{0u, 1u, 2u}};
    c::RenderRun run;
    CAD_CHECK(!c::render_png(flat, opts("f.part", mm::View::top, 64), run));
    CAD_CHECK(run.status == 1 && run.err == "f.part: error: cannot render: the part has no extent in this view\n");
  }
}
