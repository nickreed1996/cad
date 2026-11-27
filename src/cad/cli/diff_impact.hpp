// The step above mate_impact: from the texts of the old and the new part file and of every assembly
// named with --asm on the `cad diff` command line, build both sides once and collect every
// assembly's `breaks mate a<->b in FILE` lines (SPEC §6.4, D-041, D-043).
//
// The steps:
//   1. With no assemblies: status 0 with nothing. Neither part text is parsed.
//   2. The OLD side is built, then the NEW side, each the same way by detail::build_side: parse,
//      check the root statement's keyword is "part", build at cad::model::kBuildTolerance. A side
//      that fails gives status 2, an empty out and that one error line; the old side is tried first
//      and its failure reported even when the new side is wrong too.
//   3. For each assembly, in the order given: mate_impact on the assembly's text, the new side's
//      name as the part path and the two built states. An assembly that returns a nonzero status
//      gives status 2, an empty out (lines of earlier assemblies are dropped) and its err.
//   4. Otherwise status 0 with an empty err and the concatenation of the assemblies' lines.
//
// Why:
//   - The part is matched in each assembly by the NEW side's name: that is the file's place in the
//     project; the old side is often a temporary copy somewhere else.
//   - Both sides are built once, not once per assembly: building is the expensive part.
//   - A side that cannot be built stops with status 2: without both bodies nothing can be said about
//     which names were lost, and a silent empty answer would read as "nothing breaks".
//   - An assembly that cannot be read stops everything and earlier lines are dropped: the user named
//     it, so a partial report would hide that one of the named assemblies was not checked.
//   - The lines of several assemblies follow the order of --asm on the command line (D-004).
//   - With no assemblies nothing is parsed at all: a diff without --asm must cost nothing and must
//     not fail on a part that does not build.
//
// Cost: two part builds when there is an assembly, plus one mate_impact per assembly.
// Thread safety: reads its arguments and allocates only what it returns.
//
// Only <span>, <string>, <string_view>, <utility>, cad/cli/check_cmd.hpp, cad/cli/mate_impact.hpp,
// cad/lang/ast.hpp, cad/model/build.hpp, cad/model/build_report.hpp and cad/model/run_ops.hpp.
#pragma once

#include <span>
#include <string>
#include <string_view>
#include <utility>

#include "cad/cli/check_cmd.hpp"
#include "cad/cli/mate_impact.hpp"
#include "cad/lang/ast.hpp"
#include "cad/model/build.hpp"
#include "cad/model/build_report.hpp"
#include "cad/model/run_ops.hpp"

namespace cad::cli {

// One assembly file, read by the caller.
struct AsmText {
  std::string name;  // how messages refer to it: the path as the user typed it
  std::string text;  // its contents
};

namespace detail {

// Builds one side of the diff. Parses `text` — `name` is only what an error line calls the file —
// then needs the root statement's keyword to be "part", then builds it at cad::model::kBuildTolerance
// and moves the built state into `state`. Returns false with the one error line in `err`: the parse
// error, `name:line:column: error: not a part\n` at the root statement's own line and column, or
// cad::model::build_error_line for a failed build. `state` keeps its previous value on failure.
inline bool build_side(std::string_view text, std::string_view name,
                       cad::model::PartState& state, std::string& err) {
  cad::lang::SyntaxTree tree;
  if (!parse_text(text, name, tree, err))
    return false;
  const cad::lang::Statement& root = tree.statements[static_cast<std::size_t>(tree.root)];
  if (root.keyword != "part") {
    err =
        std::string(name) + ":" + std::to_string(root.line) + ":" + std::to_string(root.column) +
        ": error: not a part\n";
    return false;
  }
  cad::model::BuildResult built =
      cad::model::build_part(tree, tree.root, cad::model::kBuildTolerance);
  if (built.error != cad::model::BuildError::none) {
    err = cad::model::build_error_line(tree, built, name);
    return false;
  }
  state = std::move(built.state);
  return true;
}

}  // namespace detail

// All the mate lines one part change breaks across the named assemblies. `old_text`/`old_name` and
// `new_text`/`new_name` are the part file built before and after the change, each named as the
// caller refers to it; `asms` are the assembly files, in the order the command line names them.
// The part is matched in an assembly by `new_name`.
// Returns status 0 with every assembly's lines concatenated in the order of `asms` in out (maybe
// none) and an empty err; with no assemblies, status 0 and nothing. Returns status 2, an empty out
// and one error line when a side does not parse, is not a `part` file, does not build (the old side
// is tried first) or when a mate_impact call fails, in which case that call's err is returned.
// Cost: two part builds when there is an assembly, plus one mate_impact per assembly.
inline MateImpact diff_impact(std::string_view old_text, std::string_view old_name,
                              std::string_view new_text, std::string_view new_name,
                              std::span<const AsmText> asms) {
  MateImpact out;
  if (asms.empty())
    return out;
  cad::model::PartState before;
  if (!detail::build_side(old_text, old_name, before, out.err)) {
    out.status = 2;
    return out;
  }
  cad::model::PartState after;
  if (!detail::build_side(new_text, new_name, after, out.err)) {
    out.status = 2;
    return out;
  }
  for (const AsmText& a : asms) {
    MateImpact one = mate_impact(a.text, a.name, new_name, before, after);
    if (one.status != 0) {
      out.status = 2;
      out.out.clear();
      out.err = one.err;
      return out;
    }
    out.out += one.out;
  }
  return out;
}

}  // namespace cad::cli
