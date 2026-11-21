// export_dxf_args_test.cpp — acceptance tests for T-194: `cad export --face NAME` to a .dxf file in
// cad/cli/export_cmd.hpp (export_format, parse_export_args) and cad/cli/export_run.hpp (run_export)
// (docs/algorithms/dxf.md, "cad export").
//
// - export_format: .dxf in any ASCII case;
// - parse_export_args: --face takes the next argument verbatim (a name starting with '-' included);
//   the default output is FILE with .dxf when --face is given; the errors (no name, an empty name,
//   twice, .dxf without --face, --face with another format, the new format list), each in argument
//   order or after the file and format checks as the rules say; "--" makes --face a file;
// - run_export: the bytes are dxf_export's text and the line names the output; the refusals of
//   dxf_export as "FILE: error: ..." lines with no bytes.
#include "cad/cli/export_cmd.hpp"
#include "cad/cli/export_run.hpp"
#include "cad_test.hpp"

#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "cad/cli/export_dxf.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/build.hpp"

namespace cli = cad::cli;
using cli::ExportFormat;

namespace {

const char* kBracket =
    "part \"bracket\" {\n  units mm\n  material \"6061-T6\"\n  process mill_3axis { stock block(100, 60, 20) }\n"
    "  setup top { access +Z }\n  op face_mill \"top_face\" {\n    setup top\n    depth 1\n  }\n"
    "  op pocket \"cable_slot\" {\n    setup top\n    profile rect(center: (50, 30), size: (40, 12))\n"
    "    depth 8\n    corner_radius 3\n  }\n"
    "  op hole \"mount[1..4]\" {\n    setup top\n    type tapped \"M5x0.8\"\n    depth 10\n"
    "    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))\n  }\n}\n";

std::string error_of(const std::vector<std::string_view>& args) {
  std::string error = "unset";
  const std::optional<cli::ExportOptions> o = cli::parse_export_args(args, error);
  return o ? "ok" : error;
}

cli::ExportOptions dxf_options(const std::string& face) {
  cli::ExportOptions o;
  o.file = "dir/bracket.part";
  o.out = "slot.dxf";
  o.format = ExportFormat::dxf;
  o.face = face;
  return o;
}

}  // namespace

CAD_TEST(dxf_format) {
  CAD_CHECK(cli::export_format("a.dxf") == ExportFormat::dxf);
  CAD_CHECK(cli::export_format("out/A.DXF") == ExportFormat::dxf);
  CAD_CHECK(cli::export_format("a.Dxf") == ExportFormat::dxf);
  CAD_CHECK(!cli::export_format("a.dwg").has_value());
  CAD_CHECK(!cli::export_format("a.dxfx").has_value());
  CAD_CHECK(!cli::export_format(".dxf").has_value());
}

CAD_TEST(parse_face) {
  std::string error = "untouched";
  std::optional<cli::ExportOptions> o = cli::parse_export_args(
      std::vector<std::string_view>{"--face", "cable_slot.floor", "examples/bracket.part"}, error);
  CAD_CHECK(o.has_value());
  if (o) {
    CAD_CHECK(o->file == "examples/bracket.part");
    CAD_CHECK(o->out == "examples/bracket.dxf");
    CAD_CHECK(o->format == ExportFormat::dxf);
    CAD_CHECK(o->face == "cable_slot.floor");
  }
  o = cli::parse_export_args(std::vector<std::string_view>{"-o", "out/slot.DXF", "--face", "x", "p.part"}, error);
  CAD_CHECK(o.has_value() && o->out == "out/slot.DXF" && o->format == ExportFormat::dxf && o->face == "x");
  o = cli::parse_export_args(std::vector<std::string_view>{"p", "--face", "-odd"}, error);
  CAD_CHECK(o.has_value() && o->face == "-odd" && o->out == "p.dxf" && o->file == "p");
  o = cli::parse_export_args(std::vector<std::string_view>{"--face", "f", "dir.v2/a.b.part"}, error);
  CAD_CHECK(o.has_value() && o->out == "dir.v2/a.b.dxf");
  o = cli::parse_export_args(std::vector<std::string_view>{"--face", "--", "p.part"}, error);
  CAD_CHECK(o.has_value() && o->face == "--" && o->file == "p.part");
  o = cli::parse_export_args(std::vector<std::string_view>{"--", "--face"}, error);  // a file
  CAD_CHECK(o.has_value() && o->file == "--face" && o->out == "--face.step" && o->face.empty() &&
            o->format == ExportFormat::step);
  o = cli::parse_export_args(std::vector<std::string_view>{"-o", "a.stl", "p.part"}, error);
  CAD_CHECK(o.has_value() && o->face.empty());
  CAD_CHECK(error == "untouched");
}

CAD_TEST(parse_face_errors) {
  CAD_CHECK(error_of({"p.part", "--face"}) == "option '--face' needs a face name");
  CAD_CHECK(error_of({"--face", "", "p.part"}) == "option '--face' needs a face name");
  CAD_CHECK(error_of({"--face", "a", "--face", "b", "p.part"}) == "option '--face' given twice");
  CAD_CHECK(error_of({"-o", "a.dxf", "p.part"}) == "a DXF export needs --face NAME");
  CAD_CHECK(error_of({"--face", "f", "-o", "a.stl", "p.part"}) == "--face is only for .dxf");
  CAD_CHECK(error_of({"--face", "f", "-o", "a.STEP", "p.part"}) == "--face is only for .dxf");
  CAD_CHECK(error_of({"-o", "a.dwg", "p.part"}) ==
            "cannot tell the format of 'a.dwg': use .step, .stp, .stl, .3mf, .obj or .dxf");
  CAD_CHECK(error_of({"--face", "f", "-o", "a.dwg", "p.part"}) ==
            "cannot tell the format of 'a.dwg': use .step, .stp, .stl, .3mf, .obj or .dxf");
  CAD_CHECK(error_of({"--face", "f"}) == "no input file");
  CAD_CHECK(error_of({"--face"}) == "option '--face' needs a face name");  // argument order first
  CAD_CHECK(error_of({"--face", "f", "a.part", "b.part"}) == "more than one input file");
  CAD_CHECK(error_of({"--face", "a", "-x", "--face", "b", "p.part"}) == "unknown option '-x'");
}

CAD_TEST(run_dxf) {
  const std::vector<cad::lang::Token> tokens = cad::lang::tokenize(kBracket);
  cad::lang::SyntaxTree tree;
  std::vector<cad::lang::Diagnostic> diags;
  CAD_REQUIRE(cad::lang::parse_file(tokens, tree, diags));
  const cad::model::BuildResult b = cad::model::build_part(tree, tree.root, 1e-6);
  CAD_REQUIRE(b.error == cad::model::BuildError::none);
  const cli::DxfExport want = cli::dxf_export(b.state.body, b.state.names, "cable_slot.floor", "bracket");
  CAD_REQUIRE(want.ok);

  const cli::ExportRun r = cli::run_export(kBracket, dxf_options("cable_slot.floor"));
  CAD_CHECK(r.status == 0 && r.err.empty());
  CAD_CHECK(r.out == "bracket: wrote slot.dxf\n");
  CAD_CHECK(std::string(r.bytes.begin(), r.bytes.end()) == want.text);

  const cli::ExportRun none = cli::run_export(kBracket, dxf_options("nope"));
  CAD_CHECK(none.status == 1 && none.out.empty() && none.bytes.empty());
  CAD_CHECK(none.err == "dir/bracket.part: error: no face named 'nope'\n");
  const cli::ExportRun bore = cli::run_export(kBracket, dxf_options("mount[1].bore"));
  CAD_CHECK(bore.status == 1 && bore.out.empty() && bore.bytes.empty());
  CAD_CHECK(bore.err ==
            "dir/bracket.part: error: face mount[1].bore is not a plane perpendicular to X, Y or Z\n");

  // The other formats ignore face (parse_export_args never sets it for them).
  cli::ExportOptions stl = dxf_options("");
  stl.format = ExportFormat::stl;
  stl.out = "a.stl";
  const cli::ExportRun s = cli::run_export(kBracket, stl);
  CAD_CHECK(s.status == 0 && s.bytes.size() > 84);
}
