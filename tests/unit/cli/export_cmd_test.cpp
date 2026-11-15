// export_cmd_test.cpp — acceptance tests for T-170: export_format, default_export_path and
// parse_export_args in cad/cli/export_cmd.hpp, the argument decisions of `cad export [-o OUT] FILE`
// (SPEC §10, docs/algorithms/step.md "Phase 1 tasks" item 6).
//
// - export_format: .step/.stp/.stl/.3mf/.obj in any ASCII case; anything else (no extension, an
//   unknown one, a dot only in a directory name, a bare ".step" base name) refused;
// - default_export_path: the extension of the base name replaced by .step, or .step appended when
//   the base name has none (a dot in a directory or a leading dot does not count);
// - parse_export_args: the rules of parse_build_args for "--", "-o" and files, each error text, the
//   first error in argument order, error untouched on success; out from -o or the default; the format
//   from out, with its error text.
#include "cad/cli/export_cmd.hpp"
#include "cad_test.hpp"

#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace cli = cad::cli;
using cli::ExportFormat;

namespace {

std::optional<cli::ExportOptions> parse(const std::vector<std::string_view>& args, std::string& error) {
  return cli::parse_export_args(args, error);
}

std::string error_of(const std::vector<std::string_view>& args) {
  std::string error = "unset";
  const std::optional<cli::ExportOptions> o = parse(args, error);
  return o ? "ok" : error;
}

}  // namespace

CAD_TEST(format_from_extension) {
  CAD_CHECK(cli::export_format("a.step") == ExportFormat::step);
  CAD_CHECK(cli::export_format("a.stp") == ExportFormat::step);
  CAD_CHECK(cli::export_format("out/a.STEP") == ExportFormat::step);
  CAD_CHECK(cli::export_format("a.StP") == ExportFormat::step);
  CAD_CHECK(cli::export_format("a.stl") == ExportFormat::stl);
  CAD_CHECK(cli::export_format("A.STL") == ExportFormat::stl);
  CAD_CHECK(cli::export_format("a.3mf") == ExportFormat::threemf);
  CAD_CHECK(cli::export_format("a.3MF") == ExportFormat::threemf);
  CAD_CHECK(cli::export_format("a.obj") == ExportFormat::obj);
  CAD_CHECK(cli::export_format("x.y.Obj") == ExportFormat::obj);
  CAD_CHECK(!cli::export_format("a.dwg").has_value());
  CAD_CHECK(!cli::export_format("a").has_value());
  CAD_CHECK(!cli::export_format("").has_value());
  CAD_CHECK(!cli::export_format("a.step.bak").has_value());
  CAD_CHECK(!cli::export_format("dir.step/a").has_value());
  CAD_CHECK(!cli::export_format("a.").has_value());
  CAD_CHECK(!cli::export_format("a.steps").has_value());
  CAD_CHECK(!cli::export_format(".step").has_value());
  CAD_CHECK(!cli::export_format("dir/.stl").has_value());
}

CAD_TEST(default_path) {
  CAD_CHECK(cli::default_export_path("bracket.part") == "bracket.step");
  CAD_CHECK(cli::default_export_path("examples/bracket.part") == "examples/bracket.step");
  CAD_CHECK(cli::default_export_path("a.b.part") == "a.b.step");
  CAD_CHECK(cli::default_export_path("bracket") == "bracket.step");
  CAD_CHECK(cli::default_export_path("dir.v2/bracket") == "dir.v2/bracket.step");
  CAD_CHECK(cli::default_export_path("dir/.part") == "dir/.part.step");
  CAD_CHECK(cli::default_export_path(".part") == ".part.step");
  CAD_CHECK(cli::default_export_path("a.") == "a.step");
}

CAD_TEST(parse_ok) {
  std::string error = "untouched";
  std::optional<cli::ExportOptions> o = parse({"examples/bracket.part"}, error);
  CAD_CHECK(o.has_value());
  if (o) {
    CAD_CHECK(o->file == "examples/bracket.part");
    CAD_CHECK(o->out == "examples/bracket.step");
    CAD_CHECK(o->format == ExportFormat::step);
  }
  CAD_CHECK(error == "untouched");
  o = parse({"-o", "out.stl", "p.part"}, error);
  CAD_CHECK(o.has_value() && o->file == "p.part" && o->out == "out.stl" && o->format == ExportFormat::stl);
  o = parse({"p.part", "-o", "m.3mf"}, error);
  CAD_CHECK(o.has_value() && o->out == "m.3mf" && o->format == ExportFormat::threemf);
  o = parse({"-o", "-weird.obj", "p.part"}, error);  // -o takes the next argument verbatim
  CAD_CHECK(o.has_value() && o->out == "-weird.obj" && o->format == ExportFormat::obj);
  o = parse({"--", "-p.part"}, error);
  CAD_CHECK(o.has_value() && o->file == "-p.part" && o->out == "-p.step");
  o = parse({"-o", "x.stp", "--", "--"}, error);
  CAD_CHECK(o.has_value() && o->file == "--" && o->out == "x.stp" && o->format == ExportFormat::step);
  CAD_CHECK(error == "untouched");
}

CAD_TEST(parse_errors) {
  CAD_CHECK(error_of({}) == "no input file");
  CAD_CHECK(error_of({"-o", "a.stl"}) == "no input file");
  CAD_CHECK(error_of({"p.part", "-o"}) == "option '-o' needs a file name");
  CAD_CHECK(error_of({"-o", "a.stl", "-o", "b.stl", "p.part"}) == "option '-o' given twice");
  CAD_CHECK(error_of({"--names", "p.part"}) == "unknown option '--names'");
  CAD_CHECK(error_of({"-", "p.part"}) == "unknown option '-'");
  CAD_CHECK(error_of({"a.part", "b.part"}) == "more than one input file");
  CAD_CHECK(error_of({"a.part", "--", "b.part"}) == "more than one input file");
  CAD_CHECK(error_of({"a.part", "-x", "b.part"}) == "unknown option '-x'");  // first error wins
  // The list of formats grows (T-194 adds .dxf), so only its start is checked here.
  CAD_CHECK(error_of({"-o", "a.dwg", "p.part"}).rfind(
                "cannot tell the format of 'a.dwg': use .step, .stp, .stl, .3mf", 0) == 0);
  CAD_CHECK(error_of({"-o", "noext", "p.part"}).rfind(
                "cannot tell the format of 'noext': use .step, .stp, .stl, .3mf", 0) == 0);
  CAD_CHECK(error_of({"-o", "a.dwg"}) == "no input file");  // the file is checked before the format
}
