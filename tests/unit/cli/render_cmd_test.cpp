// render_cmd_test.cpp — acceptance tests for T-411: default_render_path, parse_render_args and run_render
// in cad/cli/render_cmd.hpp, `cad render` without the file system (D-058 point 1).
//
// - the default output path; every argument rule and its message, the first refusal winning;
// - a part: status 0, the one out line, the bytes exactly png_rgb(render_mesh(part_mesh(build))), a PNG
//   of the asked size; the same bytes twice and under other file names; views give different images;
// - refusals with the cad build lines: not parsing, not a part, not building (a part with no body).
#include "cad/cli/render_cmd.hpp"
#include "cad_test.hpp"

#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/cli/build_run.hpp"
#include "cad/io/png.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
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

std::optional<c::RenderOptions> parse(std::vector<std::string_view> args, std::string& err) {
  return c::parse_render_args(std::span<const std::string_view>(args.data(), args.size()), err);
}

// The refusal text for args, or "OK" when accepted.
std::string refusal(std::vector<std::string_view> args) {
  std::string err = "untouched";
  const std::optional<c::RenderOptions> o = parse(std::move(args), err);
  if (o) return err == "untouched" ? "OK" : "OK but error set";
  return err;
}

c::RenderOptions opts(std::string file, std::string out, mm::View v, std::uint32_t size) {
  c::RenderOptions o;
  o.file = std::move(file);
  o.out = std::move(out);
  o.view = v;
  o.size = size;
  return o;
}

std::uint32_t be32(const std::vector<std::uint8_t>& b, std::size_t i) {
  return (std::uint32_t{b[i]} << 24) | (std::uint32_t{b[i + 1]} << 16) | (std::uint32_t{b[i + 2]} << 8) | std::uint32_t{b[i + 3]};
}

}  // namespace

CAD_TEST(default_path) {
  CAD_CHECK(c::default_render_path("p.part") == "p.png");
  CAD_CHECK(c::default_render_path("dir/p") == "dir/p.png");
  CAD_CHECK(c::default_render_path("dir.v2/p") == "dir.v2/p.png");
  CAD_CHECK(c::default_render_path(".part") == ".part.png");
}

CAD_TEST(arguments) {
  std::string err;
  {
    const auto o = parse({"p.part"}, err);
    CAD_REQUIRE(o.has_value());
    CAD_CHECK(o->file == "p.part" && o->out == "p.png" && o->view == mm::View::iso && o->size == 800u);
  }
  {
    const auto o = parse({"--view", "top", "-o", "img/A.PNG", "--size", "0064", "--", "-p.part"}, err);
    CAD_REQUIRE(o.has_value());
    CAD_CHECK(o->file == "-p.part" && o->out == "img/A.PNG" && o->view == mm::View::top && o->size == 64u);
  }
  CAD_CHECK(parse({"--view", "front", "p"}, err)->view == mm::View::front);
  CAD_CHECK(parse({"--view", "right", "p"}, err)->view == mm::View::right);
  CAD_CHECK(parse({"--view", "iso", "p"}, err)->view == mm::View::iso);
  CAD_CHECK(parse({"--size", "16", "p"}, err)->size == 16u);
  CAD_CHECK(parse({"--size", "4096", "p"}, err)->size == 4096u);
  CAD_CHECK(parse({"-o", "-x.png", "p"}, err)->out == "-x.png");  // -o takes the next argument verbatim
  CAD_CHECK(refusal({"p.part"}) == "OK");

  CAD_CHECK(refusal({"-o"}) == "option '-o' needs a file name");
  CAD_CHECK(refusal({"-o", "a.png", "-o", "b.png", "p"}) == "option '-o' given twice");
  CAD_CHECK(refusal({"--view"}) == "option '--view' needs a view name");
  CAD_CHECK(refusal({"--view", "top", "--view", "top", "p"}) == "option '--view' given twice");
  CAD_CHECK(refusal({"--view", "Top", "p"}) == "unknown view 'Top': use iso, top, front or right");
  CAD_CHECK(refusal({"--view", "side", "p"}) == "unknown view 'side': use iso, top, front or right");
  CAD_CHECK(refusal({"--size"}) == "option '--size' needs a number");
  CAD_CHECK(refusal({"--size", "64", "--size", "64", "p"}) == "option '--size' given twice");
  for (const char* bad : {"15", "4097", "0", "", "+64", "-64", "64.0", "6e2", "12345", "00016", "00016x", " 64", "x"}) {
    CAD_CHECK(refusal({"--size", bad, "p"}) == "bad size '" + std::string(bad) + "': use a whole number from 16 to 4096");
  }
  CAD_CHECK(refusal({"-v", "p"}) == "unknown option '-v'");
  CAD_CHECK(refusal({"-", "p"}) == "unknown option '-'");
  CAD_CHECK(refusal({"--face", "x", "p"}) == "unknown option '--face'");
  CAD_CHECK(refusal({"a.part", "b.part"}) == "more than one input file");
  CAD_CHECK(refusal({}) == "no input file");
  CAD_CHECK(refusal({"-o", "x.png"}) == "no input file");
  CAD_CHECK(refusal({"-o", "x.stl", "p"}) == "cad render writes PNG: 'x.stl' does not end in .png");
  CAD_CHECK(refusal({"-o", "x", "p"}) == "cad render writes PNG: 'x' does not end in .png");
  CAD_CHECK(refusal({"-o", ".png", "p"}) == "cad render writes PNG: '.png' does not end in .png");
  // The first refusal in argument order: the view before the missing file, the file before the extension.
  CAD_CHECK(refusal({"--view", "x"}) == "unknown view 'x': use iso, top, front or right");
  CAD_CHECK(refusal({"-o", "x.stl"}) == "no input file");
  CAD_CHECK(refusal({"--size", "9", "--view", "x", "p"}) == "bad size '9': use a whole number from 16 to 4096");
}

CAD_TEST(a_part) {
  const c::RenderRun r = c::run_render(kPart, opts("p.part", "out/p.png", mm::View::iso, 64));
  CAD_CHECK(r.status == 0 && r.err.empty() && r.out == "plate: wrote out/p.png\n");
  // The bytes: the PNG of render_mesh of the part's mesh.
  cad::lang::SyntaxTree tree;
  std::vector<cad::lang::Diagnostic> d;
  CAD_REQUIRE(cad::lang::parse_file(cad::lang::tokenize(kPart), tree, d));
  const cad::model::BuildResult b = cad::model::build_part(tree, tree.root, c::kBuildTolerance);
  CAD_REQUIRE(b.error == cad::model::BuildError::none);
  const c::PartMesh pm = c::part_mesh(b.state.body);
  CAD_REQUIRE(pm.ok);
  const mm::RenderResult img = mm::render_mesh(pm.mesh, mm::View::iso, 64);
  CAD_REQUIRE(img.error == mm::RenderError::none);
  CAD_CHECK(r.bytes == cad::io::png_rgb(64, 64, img.image.rgb));
  CAD_REQUIRE(r.bytes.size() > 24u);
  CAD_CHECK(r.bytes[0] == 137 && r.bytes[1] == 80 && be32(r.bytes, 16) == 64u && be32(r.bytes, 20) == 64u);
  // The same bytes again and under other names; another view, another image.
  CAD_CHECK(c::run_render(kPart, opts("q.part", "z.png", mm::View::iso, 64)).bytes == r.bytes);
  const c::RenderRun top = c::run_render(kPart, opts("p.part", "t.png", mm::View::top, 64));
  CAD_CHECK(top.status == 0 && top.bytes != r.bytes && top.bytes.size() == r.bytes.size());
  CAD_CHECK(c::run_render(kPart, opts("p.part", "t.png", mm::View::top, 32)).bytes.size() < top.bytes.size());
}

CAD_TEST(refusals) {
  const char* parse_bad = "part \"p\" {\n  units mm\n  process {\n}\n";
  c::RenderRun r = c::run_render(parse_bad, opts("x.part", "x.png", mm::View::iso, 64));
  CAD_CHECK(r.status == 1 && r.out.empty() && r.bytes.empty() && r.err == "x.part:5:1: error: expected '}'\n");
  r = c::run_render("assembly \"a\" {\n}\n", opts("a.asm", "a.png", mm::View::iso, 64));
  CAD_CHECK(r.status == 1 && r.out.empty() && r.bytes.empty() &&
            r.err == "a.asm:1:1: error: not a part: cad render renders `part` files\n");
  const char* builds_bad =
      "part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n"
      "  setup top { access +Z }\n  op face_mill \"f\" {\n    setup top\n    depth 30\n  }\n}\n";
  r = c::run_render(builds_bad, opts("p.part", "p.png", mm::View::iso, 64));
  CAD_CHECK(r.status == 1 && r.out.empty() && r.bytes.empty() && r.err == "p.part:5:3: error: op \"f\": op: too_deep\n");
  // A part with no process and no op is refused by the build, with cad build's line (render_mesh's own
  // refusals cannot be reached from a part that builds).
  r = c::run_render("part \"e\" {\n  units mm\n}\n", opts("e.part", "e.png", mm::View::iso, 64));
  CAD_CHECK(r.status == 1 && r.out.empty() && r.bytes.empty() && r.err.rfind("e.part:1:1: error: no process: ", 0) == 0);
}
