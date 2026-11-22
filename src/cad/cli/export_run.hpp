// export_run.hpp — all of `cad export` that does not touch the file system: from the part file's text
// to the bytes of the output file and the two lines to print, so the program (a later task) only reads
// the part file, writes the bytes and prints.
//
// Where each decision lives: the arguments in cad/cli/export_cmd.hpp (T-170), the STEP AP242 file in
// cad/io/step_part.hpp (T-169), the mesh as in cad build (part_mesh, cad/cli/build_cmd.hpp), the three
// mesh formats in cad/io/stl.hpp, cad/io/threemf.hpp and cad/io/obj.hpp, and the DXF of one face in
// cad/cli/export_dxf.hpp (T-193). Parsing and building are `cad build`'s: detail::parse_text, build_part
// at kBuildTolerance, build_error_line.
//
// The exit status: 0 the output was written; 1 the part cannot be exported — it does not parse, is
// not a part, does not build, STEP refuses it, it cannot be meshed, or a DXF export has no profile for
// the face --face names; 2 bad usage, which is the program's decision, not this file's.
//
// Why STEP is written from the B-rep, the DXF from the B-rep face and the other three from the mesh:
// STEP keeps the exact planes and cylinders and the face names (SPEC §11.3), a DXF is one face's profile,
// while STL, 3MF and OBJ are triangle formats anyway.
//
// The STL header is "cad export"; the OBJ object name is the part's name; the STEP header carries
// cad::core::version().
//
// Why parse and build errors are the same lines cad build prints: one rule for the place and the
// message of an error in a part file, so one format is what a person always reads.
//
// Determinism (D-004): the same source gives the same bytes whatever the part file is called —
// opt.file and opt.out appear only in the printed lines, never in the bytes.
//
// Cost: the build dominates the parse and the writes. Thread safety: run_export is a pure function of
// its arguments and reads source and opt only, so concurrent calls are safe.
//
// Only <cstdint>, <optional>, <span>, <string>, <string_view>, <vector> and the cad headers below.
#pragma once

#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/cli/build_cmd.hpp"
#include "cad/cli/build_errors.hpp"
#include "cad/cli/build_run.hpp"
#include "cad/cli/check_cmd.hpp"
#include "cad/cli/export_cmd.hpp"
#include "cad/cli/export_dxf.hpp"
#include "cad/core/version.hpp"
#include "cad/io/obj.hpp"
#include "cad/io/step_part.hpp"
#include "cad/io/stl.hpp"
#include "cad/io/threemf.hpp"
#include "cad/model/build.hpp"

namespace cad::cli {

// What `cad export` writes and prints: status 0 with the bytes of the output file and one line in out,
// or status 1 with one line in err, out empty and no bytes.
struct ExportRun {
  int status = 0;
  std::string out;
  std::string err;
  std::vector<std::uint8_t> bytes;
};

// Why STEP refused the body, as text (no newline):
//   none    → "" (empty);
//   surface → "cannot write STEP: face " + names[check.index] + " is not on a plane or cylinder",
//             with std::to_string(check.index) instead of the name when check.index >= names.size();
//   curve   → "cannot write STEP: edge " + std::to_string(check.index) + " is not on a line or circle";
//   shells  → "cannot write STEP: the body has " + std::to_string(check.index) + " shells, not 1".
// Reads check and names only, so concurrent calls are safe.
inline std::string step_refusal_text(const cad::io::StepBrepCheck& check,
                                     std::span<const std::string> names) {
  switch (check.error) {
  case cad::io::StepBrepError::none:
    return {};
  case cad::io::StepBrepError::surface: {
    const std::string name = (check.index < names.size())
                                 ? names[check.index]
                                 : std::to_string(check.index);
    return "cannot write STEP: face " + name + " is not on a plane or cylinder";
  }
  case cad::io::StepBrepError::curve:
    return "cannot write STEP: edge " + std::to_string(check.index) +
           " is not on a line or circle";
  case cad::io::StepBrepError::shells:
    return "cannot write STEP: the body has " + std::to_string(check.index) + " shells, not 1";
  }
  return {};
}

// The whole of `cad export` on one part file's text, without the file system.
// In: source, the part file's text; opt, the options (opt.file names the part file in messages,
// opt.out is the output path printed on success, opt.format the format to write).
// Steps; each failure sets status 1 and err, and leaves out and bytes empty:
//   1. detail::parse_text(source, opt.file, tree, err) fails → status 1 (err is already set).
//   2. The root statement's keyword is not "part": err = opt.file + ":" + line + ":" + column +
//      ": error: not a part: cad export exports `part` files\n" (the root's line and column).
//   3. b = build_part(tree, tree.root, kBuildTolerance); failure: err = build_error_line(tree, b,
//      opt.file).
//   4. part = the text of argument 0 of the root statement (the part's name); names = b.state.names.
//      - step: p = step_part_text(b.state.body, names, part, cad::core::version()); when
//        p.check.error != none: err = opt.file + ": error: " + step_refusal_text(p.check, names) +
//        "\n"; else bytes = the characters of p.text.
//      - stl, threemf, obj: pm = part_mesh(b.state.body); when !pm.ok: err = opt.file + ": error: " +
//        pm.error + "\n". Else stl: bytes = stl_binary(pm.mesh, "cad export"); threemf: t =
//        threemf(pm.mesh), when std::nullopt err = opt.file + ": error: cannot write 3MF\n", else
//        bytes = *t; obj: bytes = the characters of obj_text(pm.mesh, part).
//      - dxf: d = dxf_export(b.state.body, names, opt.face, part); when !d.ok: err = opt.file +
//        ": error: " + d.error + "\n"; else bytes = the characters of d.text.
//   5. out = part + ": wrote " + opt.out + "\n"; status 0.
// Cost: the build dominates. Reads source and opt only, so concurrent calls are safe.
inline ExportRun run_export(std::string_view source, const ExportOptions& opt) {
  ExportRun run;
  cad::lang::SyntaxTree tree;
  if (!detail::parse_text(source, opt.file, tree, run.err)) {
    run.status = 1;
    return run;
  }
  const cad::lang::Statement& root = tree.statements[static_cast<std::size_t>(tree.root)];
  if (root.keyword != "part") {
    run.status = 1;
    run.err = opt.file + ":" + std::to_string(root.line) + ":" + std::to_string(root.column) +
              ": error: not a part: cad export exports `part` files\n";
    return run;
  }
  const cad::model::BuildResult b = cad::model::build_part(tree, tree.root, kBuildTolerance);
  if (b.error != cad::model::BuildError::none) {
    run.status = 1;
    run.err = build_error_line(tree, b, opt.file);
    return run;
  }
  const std::string part{detail::stmt_arg_text(tree, tree.root, 0)};
  const std::vector<std::string>& names = b.state.names;
  switch (opt.format) {
  case ExportFormat::step: {
    const cad::io::StepPart p =
        cad::io::step_part_text(b.state.body, names, part, cad::core::version());
    if (p.check.error != cad::io::StepBrepError::none) {
      run.status = 1;
      run.err = opt.file + ": error: " + step_refusal_text(p.check, names) + "\n";
      return run;
    }
    run.bytes.reserve(p.text.size());
    for (const char c : p.text)
      run.bytes.push_back(static_cast<std::uint8_t>(static_cast<unsigned char>(c)));
    break;
  }
  case ExportFormat::stl:
  case ExportFormat::threemf:
  case ExportFormat::obj: {
    const PartMesh pm = part_mesh(b.state.body);
    if (!pm.ok) {
      run.status = 1;
      run.err = opt.file + ": error: " + pm.error + "\n";
      return run;
    }
    if (opt.format == ExportFormat::stl) {
      run.bytes = cad::io::stl_binary(pm.mesh, "cad export");
    } else if (opt.format == ExportFormat::threemf) {
      const std::optional<std::vector<std::uint8_t>> t = cad::io::threemf(pm.mesh);
      if (!t) {
        run.status = 1;
        run.err = opt.file + ": error: cannot write 3MF\n";
        return run;
      }
      run.bytes = *t;
    } else {
      const std::string text = cad::io::obj_text(pm.mesh, part);
      run.bytes.reserve(text.size());
      for (const char c : text)
        run.bytes.push_back(static_cast<std::uint8_t>(static_cast<unsigned char>(c)));
    }
    break;
  }
  case ExportFormat::dxf: {
    const DxfExport d = dxf_export(b.state.body, names, opt.face, part);
    if (!d.ok) {
      run.status = 1;
      run.err = opt.file + ": error: " + d.error + "\n";
      return run;
    }
    run.bytes.reserve(d.text.size());
    for (const char c : d.text)
      run.bytes.push_back(static_cast<std::uint8_t>(static_cast<unsigned char>(c)));
    break;
  }
  }
  run.out = part + ": wrote " + opt.out + "\n";
  return run;
}

}  // namespace cad::cli
