// What `cad render FILE.asm` will draw: an assembly file's text in, the bytes of one PNG out, so the
// program in app/cad.cpp only reads the file, writes the bytes and prints, and every decision here is
// testable without a process. A later task puts this behind the command line.
//
// run_asm_render does, in this order. The first failure ends the call with status 1, its one line in err
// and nothing else set:
//   1 to 7. exactly what asm_step_text (cad/cli/asm_export.hpp) does for `cad export FILE.asm`, with the
//      same calls and the same error lines: detail::parse_text tokenizes and parses the text; the root
//      statement's keyword must be exactly "assembly", else "not an assembly"; cad::model::collect_uses
//      reads the `use part` statements ("use: " + its spelling); cad::model::collect_instances reads the
//      `instance` statements against those uses ("instance: " + its spelling); the assembly must have at
//      least one instance, else "nothing to render: the assembly has no instance";
//      cad::model::place_instances puts every instance where the assembly puts it
//      (placements_message(pl)); cad::cli::load_used_parts reads, parses and builds one part per use,
//      taking over its status and its own error line unchanged. Only step 7 opens a file.
//   8. one mesh per instance, in the order the instances are written, appended into one mesh: the part the
//      instance's use names, meshed after that instance's transform, its triangle indices moved on by the
//      number of points already in the collection. A part that cannot be meshed ends the call.
//   9. render_png draws the whole mesh, outlines it and encodes the PNG, taking over its status and its
//      line when it returns false.
//  10. success: out = the assembly's name (the root statement's first argument) + ": wrote " + opt.out +
//      "\n", status 0, bytes the PNG.
// Status 1 and not 2: these are `cad render`'s statuses, where 1 means the image could not be made.
//
// Why the assembly is read by the same seven steps as `cad export FILE.asm` (D-060 point 2): a mistake
// gives the same line in every command that reads an assembly, and all of the assembly's own mistakes are
// found before any part file is opened — they are cheaper to find and the message does not depend on what
// is on the disk.
//
// Why one mesh of every instance in instance order (D-060 point 3): the renderer hides what is behind
// what is in front and fits the view to what it is given, so drawing the instances as a single mesh is
// what makes them hide each other correctly and the view fit them all.
//
// Why a mesh failure names the instance (D-060 point 4): the instance is what the reader can find in the
// file; the face the meshing named is inside a part file the reader is not looking at.
//
// The image is render_png's (D-060 point 6), so a part and an assembly are outlined and written the same
// way and report the same lines.
//
// The error line is the compiler-style line every command prints, so an editor can jump to it:
// name + ":" + line + ":" + column + ": error: " + message + "\n", with the line and column of the
// expression at fault when the step names one, else of the statement at fault. Step 8 names no place in
// the file, so its line is name + ": error: instance " + <instance> + ": " + <the meshing's line> + "\n".
// name is opt.file throughout, as asm_step_text uses its `name`.
//
// The bytes depend on source, opt.view and opt.size alone, never on opt.file or opt.out (D-004), which
// appear only in the printed lines; the part files are found from opt.file's folder (D-036).
//
// Cost: one tokenize and parse of the assembly text, one read, parse and build per used part, one mesh
// per instance, then the render; the image is 3 * size * size bytes. Thread safety: every function reads
// its arguments and allocates only what it returns, so concurrent calls on shared read-only inputs are as
// safe as `read`.
//
// Only <array>, <cstddef>, <cstdint>, <string>, <string_view>, cad/cli/asm_parts.hpp, cad/cli/bom_cmd.hpp,
// cad/cli/check_cmd.hpp, cad/cli/render_cmd.hpp, cad/lang/ast.hpp, cad/mesh/part_mesh.hpp,
// cad/model/asm_instances.hpp, cad/model/asm_placements.hpp, cad/model/asm_uses.hpp and
// cad/ops/place_body.hpp.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>

#include "cad/cli/asm_parts.hpp"
#include "cad/cli/bom_cmd.hpp"
#include "cad/cli/check_cmd.hpp"
#include "cad/cli/render_cmd.hpp"
#include "cad/lang/ast.hpp"
#include "cad/mesh/part_mesh.hpp"
#include "cad/model/asm_instances.hpp"
#include "cad/model/asm_placements.hpp"
#include "cad/model/asm_uses.hpp"
#include "cad/ops/place_body.hpp"

namespace cad::cli {

// Renders one assembly file's text as one PNG, without the file system: the steps the file header gives.
// In: source, the assembly file's text; opt, the options (opt.file names the assembly file in the
//   messages and is where the part files are looked for, opt.out is the path printed on success, opt.view
//   and opt.size what to draw); read, the caller's way of opening a part file.
// Out: the first failure of a step ending the call with status 1, its line in err and out and bytes
//   empty; steps 1 to 7 give the lines asm_step_text gives for the same mistake, except a step-5 assembly
//   with no instance, which says "nothing to render: the assembly has no instance"; step 8's line is
//   opt.file + ": error: instance " + <instance name> + ": " + <the meshing's line> + "\n"; step 9's is
//   render_png's. Success gives status 0, bytes the PNG and out the assembly's name + ": wrote " +
//   opt.out + "\n". Cost and thread safety: the file header's.
inline RenderRun run_asm_render(std::string_view source, const RenderOptions& opt,
                                const ReadFile& read) {
  RenderRun run;
  const std::string_view name{opt.file};

  // 1. lex and parse; a parse error is the one line cad build prints for it.
  cad::lang::SyntaxTree tree;
  if (!detail::parse_text(source, name, tree, run.err)) {
    run.status = 1;
    return run;
  }

  // The line an error is reported with: the place of the expression at fault, or of the statement when the
  // step names no expression (0).
  const auto place = [](const auto& node) {
    return std::to_string(node.line) + ":" + std::to_string(node.column);
  };
  const auto fail = [&](cad::lang::StmtId stmt, cad::lang::ExprId expr, std::string_view message) {
    run.status = 1;
    const std::string at =
        (expr != 0) ? place(tree.exprs[static_cast<std::size_t>(expr)])
                    : place(tree.statements[static_cast<std::size_t>(stmt)]);
    run.err = std::string(name) + ":" + at + ": error: " + std::string(message) + "\n";
  };

  // 2. the file must describe an assembly.
  if (tree.statements[static_cast<std::size_t>(tree.root)].keyword != "assembly") {
    fail(tree.root, 0, "not an assembly");
    return run;
  }
  const std::string_view asm_name{detail::stmt_arg_text(tree, tree.root, 0)};

  // 3. the parts the assembly uses.
  const cad::model::UsesResult uses = cad::model::collect_uses(tree, tree.root);
  if (uses.error != cad::model::UsesError::none) {
    fail(uses.stmt, 0, "use: " + std::string(detail::uses_error_name(uses.error)));
    return run;
  }

  // 4. the instances, resolved against those uses.
  const cad::model::InstancesResult inst =
      cad::model::collect_instances(tree, tree.root, uses.uses);
  if (inst.error != cad::model::InstancesError::none) {
    fail(inst.stmt, 0, "instance: " + std::string(detail::instances_error_name(inst.error)));
    return run;
  }

  // 5. an assembly with nothing in it renders nothing, which is an error and not an empty image.
  if (inst.instances.empty()) {
    fail(tree.root, 0, "nothing to render: the assembly has no instance");
    return run;
  }

  // 6. where every instance is.
  const cad::model::AsmPlacements pl =
      cad::model::place_instances(tree, tree.root, inst.instances);
  if (pl.step != cad::model::AsmPlaceStep::none) {
    fail(pl.stmt, pl.expr, cad::model::placements_message(pl));
    return run;
  }

  // 7. the used parts, built. Only now is a file opened.
  const UsedParts parts = load_used_parts(tree, name, uses.uses, read);
  if (parts.status != 0) {
    run.status = 1;
    run.err = parts.err;
    return run;
  }

  // 8. one mesh per instance, in the order the instances are written, into one mesh so the renderer sees
  //    the assembly as a single thing (D-060 point 3).
  cad::mesh::TriMesh all;
  for (std::size_t i = 0; i < inst.instances.size(); ++i) {
    const UsedPart& part = parts.parts[inst.instances[i].use];
    const cad::mesh::PartMesh pm =
        cad::mesh::part_mesh(cad::ops::placed_body(part.state.body, pl.at[i]));
    if (!pm.ok) {
      run.status = 1;
      run.err =
          std::string(name) + ": error: instance " + inst.instances[i].name + ": " + pm.error + "\n";
      return run;
    }
    const std::uint32_t base = static_cast<std::uint32_t>(all.points.size());
    all.points.insert(all.points.end(), pm.mesh.points.begin(), pm.mesh.points.end());
    for (const std::array<std::uint32_t, 3>& t : pm.mesh.tris) {
      all.tris.push_back({t[0] + base, t[1] + base, t[2] + base});
    }
  }

  // 9. the image: drawn, outlined and encoded the way a part's is (D-060 point 6).
  if (!render_png(all, opt, run))
    return run;

  // 10. the line the caller prints.
  run.out = std::string(asm_name) + ": wrote " + opt.out + "\n";
  return run;
}

}  // namespace cad::cli
