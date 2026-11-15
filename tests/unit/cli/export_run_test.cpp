// export_run_test.cpp — acceptance tests for T-171: run_export and step_refusal_text in
// cad/cli/export_run.hpp, the whole of `cad export` on a source text without any file.
//
// - SPEC §0's bracket in each format: status 0, the one out line, err empty, and the bytes exactly
//   those of the writer — step_part_text with the 23 names and the library version, stl_binary with
//   header "cad export", threemf, obj_text with the part name — of the body build_part gives and its
//   part_mesh; the same bytes on a second run and under another file name;
// - a file that does not parse, is not a part, or does not build: status 1, one error line on err
//   (the parse and build lines are those cad build prints), nothing on out, no bytes;
// - step_refusal_text for each StepBrepError.
#include "cad/cli/export_run.hpp"
#include "cad_test.hpp"

#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/cli/build_cmd.hpp"
#include "cad/cli/build_run.hpp"
#include "cad/core/version.hpp"
#include "cad/io/obj.hpp"
#include "cad/io/step_part.hpp"
#include "cad/io/stl.hpp"
#include "cad/io/threemf.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/build.hpp"

namespace c = cad::cli;
namespace io = cad::io;

namespace {

const char* kSpec =
    "part \"bracket\" {\n"
    "  units mm\n"
    "  material \"6061-T6\"\n"
    "  process mill_3axis { stock block(100, 60, 20) }\n"
    "\n"
    "  setup top { access +Z }\n"
    "\n"
    "  op face_mill \"top_face\" {\n"
    "    setup top\n"
    "    depth 1\n"
    "  }\n"
    "  op pocket    \"cable_slot\" {\n"
    "    setup top\n"
    "    profile rect(center: (50, 30), size: (40, 12))\n"
    "    depth 8\n"
    "    corner_radius 3        # >= 6mm endmill radius; checked by mill_3axis rules\n"
    "  }\n"
    "  op hole \"mount[1..4]\" {\n"
    "    setup top\n"
    "    type tapped \"M5x0.8\"\n"
    "    depth 10\n"
    "    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))\n"
    "  }\n"
    "}\n";

c::ExportOptions options(std::string out, c::ExportFormat format) {
  c::ExportOptions o;
  o.file = "bracket.part";
  o.out = std::move(out);
  o.format = format;
  return o;
}

// The bracket's built state, independently of run_export.
cad::model::PartState bracket_state() {
  const std::vector<cad::lang::Token> tokens = cad::lang::tokenize(kSpec);
  cad::lang::SyntaxTree tree;
  std::vector<cad::lang::Diagnostic> diags;
  CAD_CHECK(cad::lang::parse_file(tokens, tree, diags));
  const cad::model::BuildResult r = cad::model::build_part(tree, tree.root, c::kBuildTolerance);
  CAD_CHECK(r.error == cad::model::BuildError::none);
  return r.state;
}

std::string text_of(const std::vector<std::uint8_t>& b) { return std::string(b.begin(), b.end()); }

std::vector<std::uint8_t> bytes_of(std::string_view s) { return std::vector<std::uint8_t>(s.begin(), s.end()); }

}  // namespace

CAD_TEST(bracket_step) {
  const cad::model::PartState st = bracket_state();
  const io::StepPart p = io::step_part_text(st.body, std::span<const std::string>(st.names), "bracket",
                                            cad::core::version());
  CAD_REQUIRE(p.check.error == io::StepBrepError::none);
  const c::ExportRun r = c::run_export(kSpec, options("out/bracket.step", c::ExportFormat::step));
  CAD_CHECK(r.status == 0);
  CAD_CHECK(r.out == "bracket: wrote out/bracket.step\n");
  CAD_CHECK(r.err.empty());
  CAD_CHECK(r.bytes == bytes_of(p.text));
  const std::string text = text_of(r.bytes);
  CAD_CHECK(text.rfind("ISO-10303-21;\n", 0) == 0);
  CAD_CHECK(text.find("ADVANCED_FACE('cable_slot.corner[+X+Y]',") != std::string::npos);
  CAD_CHECK(text.find("ADVANCED_FACE('mount[4].bore',") != std::string::npos);
  std::size_t faces = 0;
  for (std::size_t i = text.find("=ADVANCED_FACE("); i != std::string::npos; i = text.find("=ADVANCED_FACE(", i + 1)) ++faces;
  CAD_CHECK(faces == 23);
  c::ExportOptions other = options("x.stp", c::ExportFormat::step);
  other.file = "other name.part";
  CAD_CHECK(c::run_export(kSpec, other).bytes == r.bytes);  // the same bytes (D-004)
}

CAD_TEST(bracket_meshes) {
  const cad::model::PartState st = bracket_state();
  const c::PartMesh pm = c::part_mesh(st.body);
  CAD_REQUIRE(pm.ok);
  const c::ExportRun s = c::run_export(kSpec, options("b.stl", c::ExportFormat::stl));
  CAD_CHECK(s.status == 0 && s.out == "bracket: wrote b.stl\n" && s.err.empty());
  CAD_CHECK(s.bytes == io::stl_binary(pm.mesh, "cad export"));
  CAD_CHECK(s.bytes.size() > 84u);
  const c::ExportRun t = c::run_export(kSpec, options("b.3mf", c::ExportFormat::threemf));
  const std::optional<std::vector<std::uint8_t>> tm = io::threemf(pm.mesh);
  CAD_REQUIRE(tm.has_value());
  CAD_CHECK(t.status == 0 && t.out == "bracket: wrote b.3mf\n" && t.err.empty());
  CAD_CHECK(t.bytes == *tm);
  const c::ExportRun o = c::run_export(kSpec, options("dir/b.obj", c::ExportFormat::obj));
  CAD_CHECK(o.status == 0 && o.out == "bracket: wrote dir/b.obj\n" && o.err.empty());
  CAD_CHECK(o.bytes == bytes_of(io::obj_text(pm.mesh, "bracket")));
  CAD_CHECK(c::run_export(kSpec, options("b.stl", c::ExportFormat::stl)).bytes == s.bytes);
}

CAD_TEST(failures) {
  const char* parse_bad = "part \"p\" {\n  units mm\n  process {\n}\n";
  const char* builds_bad =
      "part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n"
      "  setup top { access +Z }\n  op face_mill \"f\" {\n    setup top\n    depth 30\n  }\n}\n";
  for (const c::ExportFormat f : {c::ExportFormat::step, c::ExportFormat::stl}) {
    c::ExportOptions o = options("o.step", f);
    o.file = "x.part";
    c::ExportRun r = c::run_export(parse_bad, o);
    CAD_CHECK(r.status == 1 && r.out.empty() && r.bytes.empty());
    CAD_CHECK(r.err == "x.part:5:1: error: expected '}'\n");
    CAD_CHECK(r.err == c::run_build(parse_bad, "x.part", c::BuildOptions{}).err);
    o.file = "a.asm";
    r = c::run_export("assembly \"a\" {\n}\n", o);
    CAD_CHECK(r.status == 1 && r.out.empty() && r.bytes.empty());
    CAD_CHECK(r.err == "a.asm:1:1: error: not a part: cad export exports `part` files\n");
    o.file = "p.part";
    r = c::run_export(builds_bad, o);
    CAD_CHECK(r.status == 1 && r.out.empty() && r.bytes.empty());
    CAD_CHECK(r.err == "p.part:5:3: error: op \"f\": op: too_deep\n");
    r = c::run_export("part \"p\" {\n}\n", o);
    CAD_CHECK(r.status == 1 && r.err == "p.part:1:1: error: units: missing\n");
  }
}

CAD_TEST(refusal_text) {
  const std::vector<std::string> names = {"stock.bottom", "dome.top"};
  io::StepBrepCheck k;
  k.error = io::StepBrepError::surface;
  k.index = 1;
  CAD_CHECK(c::step_refusal_text(k, names) == "cannot write STEP: face dome.top is not on a plane or cylinder");
  k.error = io::StepBrepError::curve;
  k.index = 17;
  CAD_CHECK(c::step_refusal_text(k, names) == "cannot write STEP: edge 17 is not on a line or circle");
  k.error = io::StepBrepError::shells;
  k.index = 2;
  CAD_CHECK(c::step_refusal_text(k, names) == "cannot write STEP: the body has 2 shells, not 1");
  k.index = 0;
  CAD_CHECK(c::step_refusal_text(k, names) == "cannot write STEP: the body has 0 shells, not 1");
  k.error = io::StepBrepError::surface;
  k.index = 5;  // past the names: the face number instead
  CAD_CHECK(c::step_refusal_text(k, names) == "cannot write STEP: face 5 is not on a plane or cylinder");
  k.error = io::StepBrepError::none;
  CAD_CHECK(c::step_refusal_text(k, names).empty());
}
