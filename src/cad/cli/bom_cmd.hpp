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
// When a reader is given, load_used_parts (cad/cli/asm_parts.hpp) first loads every used part file with
// it, and bom_mass_text (cad/cli/bom_mass.hpp) formats the same rows with two more columns: the part's
// material and the mass of one of them. The form without a reader opens no file and gives the plain bill
// above:
//
//     qty  part   file        rev  material    mass     instances
//     2    steel  steel.part  v2   1018 steel  157.4 g  left, right
//     1    bare   bare.part   -    -           -        shim
//     3 instances of 2 parts
//     mass 157.4 g, 1 row without a mass
//
// A part with no material, or one the density table does not know, still loads; its row has "-" for the
// mass and the total line counts it.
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
//   6. with a reader, load_used_parts loads every used part file with it; its one error line ends the call.
//   7. cad::model::bom_text formats the plain bill, bom_mass_text the bill with material and mass.
// The uses are read before the instances because an instance refers to a use, so a bad `use` is reported
// even when an `instance` above it is also wrong. The instances are read before the fasteners for the
// same reason: a fastener names an instance.
//
// The error line is the compiler-style line every command prints, so an editor can jump to it:
// name + ":" + line + ":" + column + ": error: " + message + "\n", with the line and column of the
// statement at fault. A failure leaves out empty; success gives status 0, the bill in out and an empty err.
//
// The assembly's own errors come before any file is read: they are cheaper to find and the message then
// does not depend on what is on the disk. With a reader every use is loaded, also one with no instance
// (it gets no row): a `use` of a file that cannot be read or built is a mistake in the assembly either
// way, and load_used_parts keeps parts[i] with uses[i] only when it loads them all. A part that cannot be
// loaded gives status 1, like every other failure of `cad bom`. The positions of the instances do not
// matter to the bill.
//
// Cost: one tokenize and parse of the text, then collect_uses, collect_instances, collect_fasteners and
// bom_text over its statements. With a reader, one read, parse, build and mesh per used part, which
// dominates. Thread safety: every function reads its arguments and allocates only what it returns, so
// concurrent calls on shared read-only inputs are safe.
//
// Only <cstddef>, <iterator>, <string>, <string_view>, <vector>, cad/cli/asm_parts.hpp,
// cad/cli/bom_mass.hpp, cad/cli/check_cmd.hpp, cad/lang/ast.hpp, cad/lang/parser.hpp,
// cad/model/asm_bom.hpp, cad/model/asm_fasteners.hpp, cad/model/asm_instances.hpp and
// cad/model/asm_uses.hpp.
#pragma once

#include <cstddef>
#include <iterator>
#include <string>
#include <string_view>
#include <vector>

#include "cad/cli/asm_parts.hpp"
#include "cad/cli/bom_mass.hpp"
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
//   or "<stdin>"), copied into the messages verbatim; read, null for the plain bill, which opens no file,
//   or a reader to load the used part files with and get the bill with material and mass.
// Out, in order, the first failure of each step ending the call with status 1, its line in err and out
//   empty:
//   1. detail::parse_text fails on source: that parse error line;
//   2. the root statement's keyword is not "assembly": name:line:column: error: not an assembly: cad bom
//      lists the parts of `assembly` files (the root's own line and column);
//   3. collect_uses reports an error: name:line:column: error: use: <spelling>, at the statement it names;
//   4. collect_instances reports an error: the same line with "instance: " + its spelling;
//   5. collect_fasteners reports an error: the same line with "fastener: " + its spelling;
//   6. read is not null and load_used_parts cannot load or build one used part: its one error line, which
//      names that file.
// Success: status 0 with out = bom_text(uses, instances, fasteners), or
//   bom_mass_text(uses, instances, fasteners, masses) when read is not null, and err empty. Cost: the file
//   header's. With a null read it touches source and name only, so concurrent calls are safe; with a
//   reader it calls that reader once per used part, and the safety of doing that is the reader's.
inline BomRun run_bom(std::string_view source, std::string_view name, const ReadFile* read) {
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

  // 6. the bill. With a reader, the used parts are loaded and each row carries its material and mass.
  if (read == nullptr) {
    run.out = cad::model::bom_text(u.uses, placed.instances, fs.fasteners);
    run.status = 0;
    return run;
  }
  const UsedParts parts = load_used_parts(tree, name, u.uses, *read);
  if (parts.status != 0) {
    run.status = 1;
    run.out.clear();
    run.err = parts.err;
    return run;
  }
  std::vector<PartMass> masses;
  masses.reserve(parts.parts.size());
  for (const UsedPart& p : parts.parts) {
    masses.push_back(PartMass{p.material, part_mass_grams(p)});
  }
  run.out = bom_mass_text(u.uses, placed.instances, fs.fasteners, masses);
  run.status = 0;
  return run;
}

// Runs `cad bom` without opening any file: the plain bill, same as run_bom(source, name, nullptr).
inline BomRun run_bom(std::string_view source, std::string_view name) {
  return run_bom(source, name, nullptr);
}

}  // namespace cad::cli
