// The mates of one assembly that a change to a used part file breaks, from the assembly's text.
//
// mate_impact(asm_source, asm_name, part_path, before, after) reads an assembly file's text and reports
// one line per mate that the part change breaks, in the shape
//
//     breaks mate a<->b in FILE
//
// The seven steps:
//   1. detail::parse_text; false: its line is the error, status 2;
//   2. the root statement's keyword is not "assembly": "not an assembly" at the root statement;
//   3. collect_uses reports an error: "use: " + uses_error_name, at its statement;
//   4. collect_instances reports an error: "instance: " + instances_error_name, at its statement;
//   5. collect_mates reports an error: "mate: " + mates_error_name, at its expression when it names one,
//      else at its statement;
//   the error line of steps 2 to 5 is asm_name + ":" + line + ":" + column + ": error: " + message +
//   "\n", with status 2 and out empty.
//   6. a bool per mate, all false. For each use index u, in order, whose
//      same_path(use_file_path(asm_name, uses.uses[u].path), part_path) is true, every index that
//      broken_mates(mates.mates, inst.instances, u, before, after) returns is marked;
//   7. out is the marked mates in the order of the mates, each impact_line(...) + "\n". Status 0 and err
//      empty, also when out is empty.
//
// Why:
//   - The use's path is written relative to the assembly file (D-036), so it is first joined to the
//     assembly's folder by use_file_path and only then compared, both sides normalised by same_path
//     (D-042): the caller passes the part's path exactly as it has it.
//   - A file may be used under two names; every use that names it is looked at, and the bool per mate
//     makes a mate between two such instances appear once, in the mates' order rather than the uses'.
//   - An assembly that does not use the part, or whose mates all survive, is status 0 with no output: for
//     a diff that is the normal case, not an error.
//   - An assembly that cannot be read is status 2 with the usual error line: the caller decides whether a
//     broken assembly should stop a part's diff.
//   - asm_name is copied into the lines as given (not normalised): it is what the user typed.
//
// Cost: one tokenize and parse of the assembly, then per matching use one broken_mates: O(mates * faces).
// Thread safety: reads its arguments, allocates only what it returns.
//
// Includes: cad/cli/asm_check.hpp, cad/cli/asm_parts.hpp, cad/cli/bom_cmd.hpp, cad/cli/check_cmd.hpp,
// cad/cli/path_text.hpp, cad/model/asm_instances.hpp, cad/model/asm_mate_impact.hpp,
// cad/model/asm_mates.hpp, cad/model/asm_uses.hpp.
//
// SPEC section 6.4; D-036, D-041, D-042. Steps 1 to 5 mirror run_asm_check in cad/cli/asm_check.hpp.
#pragma once

#include <cstddef>
#include <string>
#include <string_view>
#include <vector>

#include "cad/cli/asm_check.hpp"
#include "cad/cli/asm_parts.hpp"
#include "cad/cli/bom_cmd.hpp"
#include "cad/cli/check_cmd.hpp"
#include "cad/cli/path_text.hpp"
#include "cad/model/asm_instances.hpp"
#include "cad/model/asm_mate_impact.hpp"
#include "cad/model/asm_mates.hpp"
#include "cad/model/asm_uses.hpp"

namespace cad::cli {

// What mate_impact returns: a status, the lines it would print and the error line.
struct MateImpact {
  int status = 0;   // 0 the assembly was read (out may be empty); 2 it could not be
  std::string out;  // one line per broken mate, each ending in '\n'; empty with status 2
  std::string err;  // one error line ending in '\n' with status 2; empty otherwise
};

// The mates of the assembly written in asm_source that the change of the part file at part_path breaks.
// asm_source is the assembly file's text and asm_name its path as the user typed it; part_path is the
// part file's path as the caller has it; before and after are that part's state before and after the
// change. Reads no file and places nothing geometrically.
// Returns status 0 with one impact_line per broken mate in the order the mates are written, and no output
// when the assembly does not use the part or every mate survives; status 2 with one error line and no
// output when the assembly cannot be parsed, is not an assembly, or its uses, instances or mates are
// bad. See the file header for the steps, cost and thread safety.
inline MateImpact mate_impact(std::string_view asm_source, std::string_view asm_name,
                              std::string_view part_path, const cad::model::PartState& before,
                              const cad::model::PartState& after) {
  MateImpact run;

  // 1. lex and parse; a parse error is the one line cad build prints for it.
  cad::lang::SyntaxTree tree;
  if (!detail::parse_text(asm_source, asm_name, tree, run.err)) {
    run.status = 2;
    return run;
  }

  // The line an error is reported with: the place of the expression at fault, or of the statement when the
  // step names no expression (0).
  const auto place = [](const auto& node) {
    return std::to_string(node.line) + ":" + std::to_string(node.column);
  };
  const auto fail = [&](cad::lang::StmtId stmt, cad::lang::ExprId expr, std::string_view message) {
    run.status = 2;
    run.out.clear();
    const std::string at =
        (expr != 0) ? place(tree.exprs[static_cast<std::size_t>(expr)])
                    : place(tree.statements[static_cast<std::size_t>(stmt)]);
    run.err = std::string(asm_name) + ":" + at + ": error: " + std::string(message) + "\n";
  };

  // 2. the file must describe an assembly.
  if (tree.statements[static_cast<std::size_t>(tree.root)].keyword != "assembly") {
    fail(tree.root, 0, "not an assembly");
    return run;
  }

  // 3. the parts the assembly uses.
  const cad::model::UsesResult uses = cad::model::collect_uses(tree, tree.root);
  if (uses.error != cad::model::UsesError::none) {
    fail(uses.stmt, 0, "use: " + std::string(detail::uses_error_name(uses.error)));
    return run;
  }

  // 4. the placements, resolved against those uses.
  const cad::model::InstancesResult inst =
      cad::model::collect_instances(tree, tree.root, uses.uses);
  if (inst.error != cad::model::InstancesError::none) {
    fail(inst.stmt, 0, "instance: " + std::string(detail::instances_error_name(inst.error)));
    return run;
  }

  // 5. the mates, resolved against those instances.
  const cad::model::MatesResult mates = cad::model::collect_mates(tree, tree.root, inst.instances);
  if (mates.error != cad::model::MatesError::none) {
    fail(mates.stmt, mates.expr, "mate: " + std::string(detail::mates_error_name(mates.error)));
    return run;
  }

  // 6. every mate that a use naming the changed part breaks.
  std::vector<bool> marked(mates.mates.size(), false);
  for (std::size_t u = 0; u < uses.uses.size(); ++u) {
    if (!same_path(use_file_path(asm_name, uses.uses[u].path), part_path))
      continue;
    for (const std::size_t i :
         cad::model::broken_mates(mates.mates, inst.instances, u, before, after))
      marked[i] = true;
  }

  // 7. the broken mates in the order the assembly writes them.
  for (std::size_t i = 0; i < mates.mates.size(); ++i) {
    if (marked[i])
      run.out += cad::model::impact_line(mates.mates[i], inst.instances, asm_name) + "\n";
  }
  return run;
}

}  // namespace cad::cli
