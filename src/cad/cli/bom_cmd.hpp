// What `cad bom` decides: an assembly file's text in, the bill of materials for stdout, the error line for
// stderr and the exit status out, so the program in app/cad.cpp only reads the file and prints and every
// decision here is testable without a process.
//
// The bill is what bom_text (cad/model/asm_bom.hpp) formats from the assembly's use, instance and
// fastener statements: one row per used part, with how many times it is placed, the path as written,
// its rev or "-", and the names of the instances that place it; then one row per fastener designation,
// with how many of them are written, the designation, "-" and "-" for the file and the rev a purchased
// part does not have, and their names; then the count line and, when there is at least one fastener,
// the fastener count line:
//
//     qty  part            file                rev   instances
//     2    bracket         parts/bracket.part  v1.2  left, right
//     1    lid             lid.part            -     top
//     3    ISO 4762 M5x12  -                   -     screw_1, screw_2, screw_3
//     1    ISO 7089 5      -                   -     washer_1
//     3 instances of 2 parts
//     4 fasteners of 2 kinds
//
// Usage: cad bom FILE.asm
//
// run_bom does, in this order:
//   1. detail::parse_text (cad/cli/check_cmd.hpp) tokenizes and parses the text; its parse error line ends
//      the call.
//   2. the root statement's keyword must be exactly "assembly".
//   3. cad::model::collect_uses reads the `use part` statements.
//   4. cad::model::collect_instances reads the `instance` statements against those uses.
//   5. cad::model::collect_fasteners reads the `fastener` statements against those instances.
//   6. cad::model::bom_text formats the bill.
// The uses are read before the instances because an instance refers to a use, so a bad `use` is reported
// even when an `instance` above it is also wrong. The instances are read before the fasteners for the
// same reason: a fastener names an instance.
//
// The error line is the compiler-style line every command prints, so an editor can jump to it:
// name + ":" + line + ":" + column + ": error: " + message + "\n", with the line and column of the
// statement at fault. A failure leaves out empty; success gives status 0, the bill in out and an empty err.
//
// Not done here: the used part files are not opened — the bill needs only the assembly's own text so far —
// and the positions of the instances do not matter to it.
//
// Cost: one tokenize and parse of the text (dominant), then collect_uses, collect_instances,
// collect_fasteners and bom_text over its statements. Thread safety: every function reads its arguments
// and allocates only what it returns, so concurrent calls on shared read-only inputs are safe.
//
// Only <cstddef>, <iterator>, <string>, <string_view>, cad/cli/check_cmd.hpp, cad/lang/ast.hpp,
// cad/lang/parser.hpp, cad/model/asm_bom.hpp, cad/model/asm_fasteners.hpp,
// cad/model/asm_instances.hpp and cad/model/asm_uses.hpp.
#pragma once

#include <cstddef>
#include <iterator>
#include <string>
#include <string_view>

#include "cad/cli/check_cmd.hpp"
#include "cad/lang/ast.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/asm_bom.hpp"
#include "cad/model/asm_fasteners.hpp"
#include "cad/model/asm_instances.hpp"
#include "cad/model/asm_uses.hpp"

namespace cad::cli {

namespace detail {

// The spelling of e's enumerator exactly as declared in cad/model/asm_uses.hpp ("none" for none, "bad_form",
// "bad_name", "duplicate", "bad_path", "bad_rev"); "unknown" for a value past the last. The array is
// correct only while the enumerators stay 0, 1, ..., 5 in that order, so a new enumerator goes into this
// array in the same place. O(1), reads constexpr data only.
inline std::string_view uses_error_name(cad::model::UsesError e) noexcept {
  constexpr std::string_view k[] = {"none", "bad_form", "bad_name", "duplicate", "bad_path", "bad_rev"};
  const std::size_t i = static_cast<std::size_t>(e);
  return i < std::size(k) ? k[i] : "unknown";
}

// The spelling of e's enumerator exactly as declared in cad/model/asm_instances.hpp ("none" for none,
// "bad_form", "unknown_part", "bad_name", "duplicate", "bad_at", "bad_rotate"); "unknown" for a value past
// the last. The array is correct only while the enumerators stay 0, 1, ..., 6 in that order, so a new
// enumerator goes into this array in the same place. O(1), reads constexpr data only.
inline std::string_view instances_error_name(cad::model::InstancesError e) noexcept {
  constexpr std::string_view k[] = {"none",       "bad_form", "unknown_part", "bad_name",
                                    "duplicate", "bad_at",   "bad_rotate"};
  const std::size_t i = static_cast<std::size_t>(e);
  return i < std::size(k) ? k[i] : "unknown";
}

// The spelling of e's enumerator exactly as declared in cad/model/asm_fasteners.hpp ("none" for none,
// "bad_form", "bad_designation", "bad_name", "duplicate", "bad_ref", "unknown_instance"); "unknown"
// for a value past the last. The array is correct only while the enumerators stay 0, 1, ..., 6 in that
// order, so a new enumerator goes into this array in the same place. O(1), reads constexpr data only.
inline std::string_view fasteners_error_name(cad::model::FastenersError e) noexcept {
  constexpr std::string_view k[] = {"none",    "bad_form",         "bad_designation", "bad_name",
                                    "duplicate", "bad_ref",        "unknown_instance"};
  const std::size_t i = static_cast<std::size_t>(e);
  return i < std::size(k) ? k[i] : "unknown";
}

}  // namespace detail

// What `cad bom` prints: status 0 with the bill in out, or status 1 with one line in err.
struct BomRun {
  int status = 0;   // the exit status: 0 the bill was produced, 1 it was not
  std::string out;  // for stdout: the bill; empty on failure
  std::string err;  // for stderr: one line ending in '\n' on failure; empty on success
};

// Runs `cad bom` on one assembly file's text: the steps the file header gives.
// In: source, the assembly file's text; name, how the messages refer to it (the path as the user typed it,
//   or "<stdin>"), copied into the messages verbatim.
// Out, in order, the first failure of each step ending the call with status 1, its line in err and out
//   empty:
//   1. detail::parse_text fails on source: that parse error line;
//   2. the root statement's keyword is not "assembly": name:line:column: error: not an assembly: cad bom
//      lists the parts of `assembly` files (the root's own line and column);
//   3. collect_uses reports an error: name:line:column: error: use: <spelling>, at the statement it names;
//   4. collect_instances reports an error: the same line with "instance: " + its spelling;
//   5. collect_fasteners reports an error: the same line with "fastener: " + its spelling.
// Success: status 0 with out = bom_text(uses, instances, fasteners) and err empty. Cost: the file
// header's. Reads source and name only, so concurrent calls are safe.
inline BomRun run_bom(std::string_view source, std::string_view name) {
  BomRun run;

  // 1. lex and parse; a parse error is the one line cad build prints for it.
  cad::lang::SyntaxTree tree;
  if (!detail::parse_text(source, name, tree, run.err)) {
    run.status = 1;
    return run;
  }

  // The line an error is reported with: the statement's own place in the file.
  const auto fail = [&](cad::lang::StmtId stmt, std::string_view message) {
    run.status = 1;
    run.out.clear();
    const cad::lang::Statement& s = tree.statements[static_cast<std::size_t>(stmt)];
    run.err = std::string(name) + ":" + std::to_string(s.line) + ":" + std::to_string(s.column) +
              ": error: " + std::string(message) + "\n";
  };

  // 2. the file must describe an assembly.
  if (tree.statements[static_cast<std::size_t>(tree.root)].keyword != "assembly") {
    fail(tree.root, "not an assembly: cad bom lists the parts of `assembly` files");
    return run;
  }

  // 3. the parts the assembly uses.
  const cad::model::UsesResult u = cad::model::collect_uses(tree, tree.root);
  if (u.error != cad::model::UsesError::none) {
    fail(u.stmt, "use: " + std::string(detail::uses_error_name(u.error)));
    return run;
  }

  // 4. the placements, resolved against those uses.
  const cad::model::InstancesResult placed = cad::model::collect_instances(tree, tree.root, u.uses);
  if (placed.error != cad::model::InstancesError::none) {
    fail(placed.stmt, "instance: " + std::string(detail::instances_error_name(placed.error)));
    return run;
  }

  // 5. the purchased parts, resolved against those placements.
  const cad::model::FastenersResult fs =
      cad::model::collect_fasteners(tree, tree.root, placed.instances);
  if (fs.error != cad::model::FastenersError::none) {
    fail(fs.stmt, "fastener: " + std::string(detail::fasteners_error_name(fs.error)));
    return run;
  }

  // 6. the bill.
  run.out = cad::model::bom_text(u.uses, placed.instances, fs.fasteners);
  run.status = 0;
  return run;
}

}  // namespace cad::cli
