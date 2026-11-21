// build_run.hpp — run_build(): everything `cad build` decides for one file, from the file's text to what
// goes to stdout, to stderr and into the STL file (SPEC §10). The program (app/cad.cpp, a later task)
// only reads the file, writes what this returns and exits with the status: the parse, the build, the mesh
// and every message are decided here or in build_cmd.hpp (T-145) and build_errors.hpp (T-144), so all of
// it is unit-testable without a file system.
//
// The steps, and what the first failure of each prints to stderr with status 1 (out and stl stay empty):
//   1. tokenize + parse_file: name:line:column: error: message\n from the first Diagnostic, the same line
//      `cad fmt` prints for a parse error (cad/cli/fmt.cpp);
//   2. the file's one top-level statement must be a `part`, else
//      name:line:column: error: not a part: cad build builds `part` files;
//   3. build_part at kBuildTolerance, else build_error_line (the place and message build_errors.hpp
//      gives for the failing step);
//   4. part_mesh, else name: error: <cannot mesh face ...>\n — the face index and reason part_mesh
//      built, with no line and column because a mesh failure has no place in the file to blame;
//   5. success: status 0 and out = the summary line, then the --names lines when asked for, then stl =
//      the STL bytes when -o was given.
//
// Why the summary line comes first and the names after it: line 1 always holds the totals, so a script
// reading `cad build --names` can take the volume from the first line instead of skipping over the names.
//
// Why the STL header is the fixed text "cad build" and not the file's name: the header is part of the
// file's bytes, so a name in it would make two STL files of the same part differ whenever one of them was
// read from another directory (D-004). The name is still what error messages refer to, via `name`.
//
// Why only a `part`: `cad build` builds one solid. An assembly file has no single body to mesh and no
// volume to summarise; assemblies are M7 (SPEC §0).
//
// The tolerance is kBuildTolerance, passed straight to build_part as the body tolerance. It is a fixed
// constant because the command offers no flag for it: the same file gives the same body in every build.
//
// Cost: tokenize and parse_file over the file, then build_part (dominant for a many-op part) and
// part_mesh (mesh_body over the built body); the STL bytes add one pass over the triangles.
//
// Thread safety: run_build keeps no state outside its arguments and returns everything it computes, so
// separate calls — on separate options and trees — may run on separate threads.
//
// Only <cstdint>, <span>, <string>, <string_view>, <vector>, cad/cli/build_cmd.hpp,
// cad/cli/build_errors.hpp, cad/io/stl.hpp, cad/lang/expr_parser.hpp, cad/lang/lexer.hpp,
// cad/lang/parser.hpp, cad/mesh/mesh_props.hpp and cad/model/build.hpp.
#pragma once

#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/cli/build_cmd.hpp"
#include "cad/cli/build_errors.hpp"
#include "cad/io/stl.hpp"
#include "cad/lang/expr_parser.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/model/build.hpp"

namespace cad::cli {

// The body tolerance of `cad build`, in mm (D-002): cad::model::kBuildTolerance.
inline constexpr double kBuildTolerance = cad::model::kBuildTolerance;

// What `cad build` does with one file: the exit status, the text for stdout and for stderr, and the
// bytes of the STL file (empty when no file is to be written).
struct BuildRun {
  int status = 0;
  std::string out;
  std::string err;
  std::vector<std::uint8_t> stl;
};

// Runs `cad build` on one file: the steps the file header lists, from the file's text to the status, the
// stdout text, the stderr text and the STL bytes.
// In: source, the file's text; name, how the messages refer to it (the path as the user typed it, or
//   "<stdin>"), copied into the messages verbatim; opt, the options of parse_build_args — only opt.names
//   and whether opt.stl is empty are looked at, since this writes no file.
// Out: status 0 with out = summary_line(the part's name, the face count, the mesh volume) and, after it,
//   names_text when opt.names; stl = cad::io::stl_binary(mesh, "cad build") when opt.stl is not empty,
//   empty otherwise. Status 1 with err set to the one line of the first step that failed and out and stl
//   empty. The volume is the mesh's, not the solid's — see build_cmd.hpp.
// Cost: build_part's plus part_mesh's. Reads source, name and opt only, so concurrent calls are safe.
inline BuildRun run_build(std::string_view source, std::string_view name, const BuildOptions& opt) {
  BuildRun run;

  // 1. lex and parse; a parse error is the one line cad fmt prints for it.
  const std::vector<cad::lang::Token> tokens = cad::lang::tokenize(source);
  cad::lang::SyntaxTree tree;
  std::vector<cad::lang::Diagnostic> diags;
  if (!cad::lang::parse_file(tokens, tree, diags)) {
    const cad::lang::Diagnostic& d = diags.front();
    run.status = 1;
    run.err = std::string(name) + ":" + std::to_string(d.line) + ":" + std::to_string(d.column) +
              ": error: " + d.message + "\n";
    return run;
  }

  // 2. the file must describe a part.
  const cad::lang::Statement& root = tree.statements[static_cast<std::size_t>(tree.root)];
  if (root.keyword != "part") {
    run.status = 1;
    run.err = std::string(name) + ":" + std::to_string(root.line) + ":" +
                      std::to_string(root.column) +
                      ": error: not a part: cad build builds `part` files\n";
    return run;
  }

  // 3. build.
  const cad::model::BuildResult r = cad::model::build_part(tree, tree.root, kBuildTolerance);
  if (r.error != cad::model::BuildError::none) {
    run.status = 1;
    run.err = build_error_line(tree, r, name);
    return run;
  }

  // 4. mesh.
  const PartMesh pm = part_mesh(r.state.body);
  if (!pm.ok) {
    run.status = 1;
    run.err = std::string(name) + ": error: " + pm.error + "\n";
    return run;
  }

  // 5. the summary line, then the names, then the STL bytes.
  run.out = summary_line(detail::stmt_arg_text(tree, tree.root, 0), r.state.names.size(),
                         cad::mesh::mesh_volume(pm.mesh));
  if (opt.names) {
    run.out += names_text(std::span<const std::string>(r.state.names));
  }
  if (!opt.stl.empty()) {
    run.stl = cad::io::stl_binary(pm.mesh, "cad build");
  }
  run.status = 0;
  return run;
}

}  // namespace cad::cli
