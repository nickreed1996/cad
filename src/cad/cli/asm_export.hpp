// What `cad export FILE.asm` will print: an assembly file's text in, the text of one STEP file holding
// one solid per instance where the assembly puts it, so the program in app/cad.cpp only reads the file and
// writes, and every decision here is testable without a process. A later task puts this behind the command
// line.
//
// asm_step_text does, in this order:
//   1. detail::parse_text (cad/cli/check_cmd.hpp) tokenizes and parses the text; its parse error line ends
//      the call.
//   2. the root statement's keyword must be exactly "assembly", else "not an assembly".
//   3. cad::model::collect_uses reads the `use part` statements; its error is "use: " + its spelling.
//   4. cad::model::collect_instances reads the `instance` statements against those uses; its error is
//      "instance: " + its spelling.
//   5. the assembly must have at least one instance, else "nothing to export: the assembly has no
//      instance".
//   6. cad::model::place_instances puts every instance where the assembly puts it; a step that failed
//      gives placements_message(pl).
//   7. cad::cli::load_used_parts reads, parses and builds one part per use; its status is taken over
//      unchanged with its own error line. Only now is a file opened.
//   8. one moved body and one cad::io::StepSolid per instance, in the order the instances are written: the
//      part the instance's use names, moved by that instance's transform, named by the instance.
//   9. cad::io::step_solids_text writes the whole file; a body it refuses ends the call with the refusal
//      line naming the instance.
// Status 1 and not 2: these are `cad export`'s statuses, where 1 means the file could not be made.
//
// Every instance is one solid under the instance's name, in file order, so the same assembly always gives
// the same bytes (D-046, D-004). An assembly with no instance is an error and not an empty file: a STEP
// file with no solid opens as nothing and looks like a successful export. The assembly's own mistakes are
// all found before any part file is opened: they are cheaper to find and the message does not depend on
// what is on the disk. Mates and fasteners are not read here — `cad check FILE.asm` is the command that
// checks whether things fit, and a failing mate is exactly when one wants to look at the export.
//
// The error line is the compiler-style line every command prints, so an editor can jump to it:
// name + ":" + line + ":" + column + ": error: " + message + "\n", with the line and column of the
// expression at fault when the step names one, else of the statement at fault. Step 9 names no place in
// the file, so its line is name + ": error: instance " + <instance> + ": " + <refusal> + "\n".
//
// Cost: one tokenize and parse of the assembly text, then one read, parse and build per used part (the
// dominant part), then one body copy per instance, then the writer. Thread safety: every function reads its
// arguments and allocates only what it returns, so concurrent calls on shared read-only inputs are as safe
// as `read`.
//
// Only <cstddef>, <span>, <string>, <string_view>, <vector>, cad/cli/asm_parts.hpp, cad/cli/bom_cmd.hpp,
// cad/cli/check_cmd.hpp, cad/cli/export_run.hpp, cad/core/version.hpp, cad/io/step_brep_edges.hpp,
// cad/io/step_solids.hpp, cad/lang/ast.hpp, cad/model/asm_instances.hpp,
// cad/model/asm_placements.hpp, cad/model/asm_uses.hpp and cad/ops/place_body.hpp.
#pragma once

#include <cstddef>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/cli/asm_parts.hpp"
#include "cad/cli/bom_cmd.hpp"
#include "cad/cli/check_cmd.hpp"
#include "cad/cli/export_run.hpp"
#include "cad/core/version.hpp"
#include "cad/io/step_brep_edges.hpp"
#include "cad/io/step_solids.hpp"
#include "cad/lang/ast.hpp"
#include "cad/model/asm_instances.hpp"
#include "cad/model/asm_placements.hpp"
#include "cad/model/asm_uses.hpp"
#include "cad/ops/place_body.hpp"

namespace cad::cli {

// What `cad export FILE.asm` prints: the STEP text when it was made, the error line when it was not, and
// the exit status.
struct AsmExport {
  int status = 0;      // the exit status: 0 the file text is in `text`, 1 it could not be made
  std::string err;     // for stderr: one line ending in '\n' with status 1; empty otherwise
  std::string text;    // for stdout: the whole STEP file; empty with status 1
  std::string asm_name;  // the assembly's name (its statement's first argument); empty with status 1
};

// Exports one assembly file's text as the text of one STEP file: the steps the file header gives.
// In: source, the assembly file's text; name, how the messages refer to it (the path as the user typed it,
//   or "<stdin>"), copied into the messages verbatim and handed to load_used_parts, which finds the part
//   files from it; read, the caller's way of opening a part file.
// Out, the first failure of each step ending the call with status 1, its text and name empty and its line
//   in err:
//   1. detail::parse_text fails on source: that parse error line;
//   2. the root statement's keyword is not "assembly": ...: error: not an assembly (the root's place);
//   3. collect_uses reports an error: ...: error: use: <spelling>, at the statement it names;
//   4. collect_instances reports an error: the same line with "instance: " + its spelling;
//   5. no instance: ...: error: nothing to export: the assembly has no instance (the root's place);
//   6. place_instances reports a failed step: the same line with its message, at its expression;
//   7. load_used_parts fails: its error line unchanged;
//   8. (nothing to fail: every body is a copy);
//   9. step_solids_text refuses a body: <name>: error: instance <instance>: <refusal>.
// Success: status 0 with text the whole file and asm_name the assembly's name. Cost and thread safety: the
// file header's.
inline AsmExport asm_step_text(std::string_view source, std::string_view name, const ReadFile& read) {
  AsmExport res;

  // 1. lex and parse; a parse error is the one line cad build prints for it.
  cad::lang::SyntaxTree tree;
  if (!detail::parse_text(source, name, tree, res.err)) {
    res.status = 1;
    return res;
  }

  // The line an error is reported with: the place of the expression at fault, or of the statement when the
  // step names no expression (0).
  const auto place = [](const auto& node) {
    return std::to_string(node.line) + ":" + std::to_string(node.column);
  };
  const auto fail = [&](cad::lang::StmtId stmt, cad::lang::ExprId expr, std::string_view message) {
    res.status = 1;
    const std::string at =
        (expr != 0) ? place(tree.exprs[static_cast<std::size_t>(expr)])
                    : place(tree.statements[static_cast<std::size_t>(stmt)]);
    res.err = std::string(name) + ":" + at + ": error: " + std::string(message) + "\n";
  };

  // 2. the file must describe an assembly.
  if (tree.statements[static_cast<std::size_t>(tree.root)].keyword != "assembly") {
    fail(tree.root, 0, "not an assembly");
    return res;
  }
  const std::string_view asm_name{detail::stmt_arg_text(tree, tree.root, 0)};

  // 3. the parts the assembly uses.
  const cad::model::UsesResult uses = cad::model::collect_uses(tree, tree.root);
  if (uses.error != cad::model::UsesError::none) {
    fail(uses.stmt, 0, "use: " + std::string(detail::uses_error_name(uses.error)));
    return res;
  }

  // 4. the instances, resolved against those uses.
  const cad::model::InstancesResult inst =
      cad::model::collect_instances(tree, tree.root, uses.uses);
  if (inst.error != cad::model::InstancesError::none) {
    fail(inst.stmt, 0, "instance: " + std::string(detail::instances_error_name(inst.error)));
    return res;
  }

  // 5. an assembly with nothing in it exports nothing, which is an error and not an empty file.
  if (inst.instances.empty()) {
    fail(tree.root, 0, "nothing to export: the assembly has no instance");
    return res;
  }

  // 6. where every instance is.
  const cad::model::AsmPlacements pl =
      cad::model::place_instances(tree, tree.root, inst.instances);
  if (pl.step != cad::model::AsmPlaceStep::none) {
    fail(pl.stmt, pl.expr, cad::model::placements_message(pl));
    return res;
  }

  // 7. the used parts, built. Only now is a file opened.
  const UsedParts parts = load_used_parts(tree, name, uses.uses, read);
  if (parts.status != 0) {
    res.status = 1;
    res.err = parts.err;
    return res;
  }

  // 8. one moved body and one solid per instance, in the order the instances are written. Both vectors are
  //    reserved before the loop: each solid points into `bodies`, and a reallocation would move what it
  //    points at.
  std::vector<cad::topo::Body> bodies;
  bodies.reserve(inst.instances.size());
  std::vector<cad::io::StepSolid> solids;
  solids.reserve(inst.instances.size());
  for (std::size_t i = 0; i < inst.instances.size(); ++i) {
    const UsedPart& part = parts.parts[inst.instances[i].use];
    bodies.push_back(cad::ops::placed_body(part.state.body, pl.at[i]));
    solids.push_back(cad::io::StepSolid{&bodies.back(), part.state.names, inst.instances[i].name});
  }

  // 9. the whole file.
  const cad::io::StepSolids s =
      cad::io::step_solids_text(solids, asm_name, cad::core::version());
  if (s.check.error != cad::io::StepBrepError::none) {
    const UsedPart& part = parts.parts[inst.instances[s.solid].use];
    res.status = 1;
    res.err = std::string(name) + ": error: instance " + inst.instances[s.solid].name + ": " +
              step_refusal_text(s.check, part.state.names) + "\n";
    return res;
  }
  res.status = 0;
  res.text = s.text;
  res.asm_name = std::string(asm_name);
  return res;
}

}  // namespace cad::cli
