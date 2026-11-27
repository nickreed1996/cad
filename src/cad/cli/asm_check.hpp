// What `cad check FILE.asm` decides: an assembly file's text in, the exit status and the two texts the
// command prints, so the program in app/cad.cpp only reads the file and prints, and every decision here is
// testable without a process. A later task puts this behind the command line.
//
// The report is what mates_report (cad/cli/asm_mate_report.hpp) formats from the assembly's mate
// statements and the check of each one, followed by what fasteners_report
// (cad/cli/asm_fastener_report.hpp) formats from the `fastener` statements and the check of each one;
// `all` asks for the lines of the mates and fasteners that hold too. An assembly with no `fastener`
// statement gets no fastener line and no fastener count line, so its report is what it was before
// fasteners existed:
//
//     ok   w/e.asm:8:3: coincident(base.stock.top, lid.stock.bottom)
//     FAIL w/e.asm:9:3: concentric(base.m.bore, dowel.pin.side[1]): 0.3 mm apart
//     2 mates checked, 1 failed
//     FAIL w/e.asm:10:3: fastener "ISO 4762 M5x12" "s2" into lid.m.bore: lid has no face m.bore
//     3 fasteners checked, 1 failed
//
// run_asm_check does, in this order:
//   1. detail::parse_text (cad/cli/check_cmd.hpp) tokenizes and parses the text; its parse error line ends
//      the call.
//   2. the root statement's keyword must be exactly "assembly", else "not an assembly".
//   3. cad::model::collect_uses reads the `use part` statements; its error is "use: " + its spelling.
//   4. cad::model::collect_instances reads the `instance` statements against those uses; its error is
//      "instance: " + its spelling.
//   5. cad::model::collect_mates reads the `mate` statements against those instances; its error is
//      "mate: " + its spelling.
//   6. cad::model::collect_fasteners reads the `fastener` statements against those instances; its error is
//      "fastener: " + its spelling.
//   7. cad::model::place_instances puts every instance where the assembly puts it; a step that failed
//      gives placements_message(pl) — e.g. "instance: not_angle".
//   8. cad::cli::load_used_parts reads, parses and builds one part per use; its status is taken over
//      unchanged with its own error line.
//   9. one cad::model::PlacedPart per instance, its part state and its placement together.
//  10. cad::model::check_mate on every mate and cad::model::check_fastener on every fastener, both against
//      those placed parts, then mates_report formats the lines and the count line and fasteners_report the
//      fastener lines and their count line after them.
// The assembly's own mistakes are all found before any part file is opened: they are cheaper to find and
// the message does not depend on what is on the disk.
//
// The error line is the compiler-style line every command prints, so an editor can jump to it:
// name + ":" + line + ":" + column + ": error: " + message + "\n", with the line and column of the
// expression at fault when the step names one, else of the statement at fault.
//
// Status 0 means every mate and every fastener holds and the report is in out; 1 means some mate or
// fastener fails, and that finding is in out too; 2 means the check could not run and the one error line is
// in err with out empty. The three statuses are `cad check`'s, so a script treats a part and an assembly
// alike. A failing mate is a finding (status 1, in out); a file that cannot be read or understood is an
// error (status 2, in err). A mate that names a face its part does not have is a finding like a failing
// mate: it is what a part change breaks, and the other mates are still worth checking. A fastener into a
// face its part no longer has, or into a face that is not round, is a finding the same way.
//
// The tolerance is the build tolerance, cad::model::kBuildTolerance: the parts were built with it, and a
// mate is a statement about exact written positions, not about a fit. No part file is opened here: `read`
// is the caller's.
//
// Cost: one tokenize and parse of the assembly text, then one read, parse and build per used part (the
// dominant part) and then one mate check per mate and one fastener check per fastener. Thread safety:
// every function reads its arguments and allocates only what it returns, so concurrent calls on shared
// read-only inputs are as safe as `read`.
//
// Only <cstddef>, <cstdint>, <iterator>, <string>, <string_view>, <vector>,
// cad/cli/asm_fastener_report.hpp, cad/cli/asm_mate_report.hpp, cad/cli/asm_parts.hpp,
// cad/cli/bom_cmd.hpp, cad/cli/check_cmd.hpp, cad/lang/ast.hpp, cad/model/asm_fastener_check.hpp,
// cad/model/asm_fasteners.hpp, cad/model/asm_instances.hpp, cad/model/asm_mate_check.hpp,
// cad/model/asm_mates.hpp, cad/model/asm_placements.hpp, cad/model/asm_uses.hpp and
// cad/model/build_report.hpp.
#pragma once

#include <cstddef>
#include <cstdint>
#include <iterator>
#include <string>
#include <string_view>
#include <vector>

#include "cad/cli/asm_fastener_report.hpp"
#include "cad/cli/asm_mate_report.hpp"
#include "cad/cli/asm_parts.hpp"
#include "cad/cli/bom_cmd.hpp"
#include "cad/cli/check_cmd.hpp"
#include "cad/lang/ast.hpp"
#include "cad/model/asm_fastener_check.hpp"
#include "cad/model/asm_fasteners.hpp"
#include "cad/model/asm_instances.hpp"
#include "cad/model/asm_mate_check.hpp"
#include "cad/model/asm_mates.hpp"
#include "cad/model/asm_placements.hpp"
#include "cad/model/asm_uses.hpp"
#include "cad/model/build_report.hpp"

namespace cad::cli {

namespace detail {

// The spelling of e's enumerator exactly as declared in cad/model/asm_mates.hpp ("none" for none,
// "bad_form", "unknown_kind", "bad_ref", "unknown_instance", "same_instance"); "unknown" for a value past
// the last. The array is correct only while the enumerators stay 0, 1, ..., 5 in that order, so a new
// enumerator goes into this array in the same place. O(1), reads constexpr data only.
inline std::string_view mates_error_name(cad::model::MatesError e) noexcept {
  constexpr std::string_view k[] = {"none",    "bad_form",     "unknown_kind",
                                    "bad_ref", "unknown_instance", "same_instance"};
  const std::size_t i = static_cast<std::size_t>(e);
  return i < std::size(k) ? k[i] : "unknown";
}

}  // namespace detail

// What `cad check FILE.asm` prints: the report for stdout when the check ran, the error line for stderr
// when it did not, and the exit status.
struct AsmCheckRun {
  int status = 0;   // the exit status: 0 every mate holds, 1 some mate fails, 2 the check could not run
  std::string out;  // for stdout: the report; empty with status 2
  std::string err;  // for stderr: one line ending in '\n' with status 2; empty otherwise
};

// Checks every mate and every fastener of one assembly file's text: the steps the file header gives.
// In: source, the assembly file's text; name, how the messages refer to it (the path as the user typed it,
//   or "<stdin>"), copied into the messages verbatim and handed to load_used_parts, which finds the part
//   files from it; read, the caller's way of opening a part file; all, whether the mates and fasteners that
//   holds get a line too.
// Out, in order, the first failure of each step ending the call with status 2, its line in err and out
//   empty:
//   1. detail::parse_text fails on source: that parse error line;
//   2. the root statement's keyword is not "assembly": ...: error: not an assembly (the root's place);
//   3. collect_uses reports an error: ...: error: use: <spelling>, at the statement it names;
//   4. collect_instances reports an error: the same line with "instance: " + its spelling;
//   5. collect_mates reports an error: the same line with "mate: " + its spelling, at the expression it
//      names when it names one;
//   6. collect_fasteners reports an error: the same line with "fastener: " + its spelling;
//   7. place_instances reports a failed step: the same line with its message, at its expression;
//   8. load_used_parts fails: its error line unchanged.
// Success: status 0 or 1 with out = mates_report(...) + fasteners_report(...) and err empty; 1 when any
// mate's check failed or any fastener's check is not none. Cost and thread safety: the file header's.
inline AsmCheckRun run_asm_check(std::string_view source, std::string_view name, const ReadFile& read,
                                 bool all) {
  AsmCheckRun run;

  // 1. lex and parse; a parse error is the one line cad build prints for it.
  cad::lang::SyntaxTree tree;
  if (!detail::parse_text(source, name, tree, run.err)) {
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
    run.err = std::string(name) + ":" + at + ": error: " + std::string(message) + "\n";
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

  // 6. the fasteners, resolved against those instances.
  const cad::model::FastenersResult fasteners =
      cad::model::collect_fasteners(tree, tree.root, inst.instances);
  if (fasteners.error != cad::model::FastenersError::none) {
    fail(fasteners.stmt, 0,
         "fastener: " + std::string(detail::fasteners_error_name(fasteners.error)));
    return run;
  }

  // 7. where every instance is.
  const cad::model::AsmPlacements pl =
      cad::model::place_instances(tree, tree.root, inst.instances);
  if (pl.step != cad::model::AsmPlaceStep::none) {
    fail(pl.stmt, pl.expr, cad::model::placements_message(pl));
    return run;
  }

  // 8. the used parts, built. Only now is a file opened.
  const UsedParts parts = load_used_parts(tree, name, uses.uses, read);
  if (parts.status != 0) {
    run.status = 2;
    run.out.clear();
    run.err = parts.err;
    return run;
  }

  // 9. one placed part per instance: its part state and where the assembly puts it. `parts` outlives the
  //    checks below, which point into it.
  std::vector<cad::model::PlacedPart> placed;
  placed.reserve(inst.instances.size());
  for (std::size_t i = 0; i < inst.instances.size(); ++i) {
    const UsedPart& part = parts.parts[inst.instances[i].use];
    placed.push_back(cad::model::PlacedPart{&part.state.body, part.state.names, pl.at[i]});
  }

  // 10. every mate and every fastener, in the order each is written, and the report.
  std::vector<cad::model::MateCheck> checks;
  checks.reserve(mates.mates.size());
  for (const cad::model::MateRecord& mate : mates.mates) {
    checks.push_back(cad::model::check_mate(mate, placed, cad::model::kBuildTolerance));
  }
  std::vector<cad::model::FastenerCheckError> errors;
  errors.reserve(fasteners.fasteners.size());
  for (const cad::model::FastenerRecord& fastener : fasteners.fasteners) {
    errors.push_back(cad::model::check_fastener(fastener, placed));
  }
  run.out = mates_report(tree, name, mates.mates, inst.instances, checks, all) +
            fasteners_report(tree, name, fasteners.fasteners, inst.instances, errors, all);
  run.status = 0;
  for (const cad::model::MateCheck& check : checks) {
    if (check.error != cad::model::MateCheckError::none) {
      run.status = 1;
      break;
    }
  }
  if (run.status == 0) {
    for (const cad::model::FastenerCheckError error : errors) {
      if (error != cad::model::FastenerCheckError::none) {
        run.status = 1;
        break;
      }
    }
  }
  return run;
}

}  // namespace cad::cli
