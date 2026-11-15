// diff_cmd.hpp — the two pure decisions of `cad diff` (SPEC §7.1 source-level diff, SPEC §7.4.1 the
// git diff driver): read the arguments that follow `diff`, and decide what one diff prints and what
// exit status it returns.
//
// Two forms, for two callers.
//
// `cad diff OLD NEW` is for people and scripts. It prints the diff as text (diff_text, T-151) and
// uses diff(1)'s exit statuses: 0 the two files mean the same, 1 there are changes, 2 trouble (here:
// a file that does not parse). A script branches on the status without reading the text.
//
// `cad diff --faces OLD NEW` asks that plain form for the other level of the diff (SPEC §7.1 "which
// named entities appeared, disappeared, moved"; docs/algorithms/diff.md "Identity level"): it builds
// both part files and prints what happened to the named faces (identity_diff and identity_text, T-173)
// instead of the source diff:
//   $ cad diff --faces bracket.part deeper.part
//   > cable_slot.floor moved -2 Z
// Its statuses are 0 the two builds have the same faces, 1 face changes, 2 trouble (here: a file that
// does not parse, is not a `part` or does not build; a build failure is reported with the same line
// `cad build` prints, build_error_line).
//
// Why --faces is a separate option rather than a section of the usual output: SPEC §7.1 requires that
// each level of the diff be reportable on its own, and the source diff stays exactly what scripts and
// git read. The identity level is the expensive one — it builds both parts, two build_part runs — so
// it is only done when asked for.
//
// `cad diff --checks OLD NEW` asks the same plain form for the checks level (SPEC §7.1 "which rule
// results changed"): it builds both part files, runs the checks on each (run_checks, T-159, with that
// part's own rules only) and prints which rule results changed (check_diff and check_diff_text, T-176)
// instead of the source diff:
//   $ cad diff --checks bracket.part deeper.part
//   ~ cable_slot.corner[+X-Y]: corner_depth_ratio 2.667 → 3.333 ok
//   ~ cable_slot.floor: floor_thickness 11 → 9 ok
// Its statuses are 0 the two runs give the same results, 1 rule result changes, 2 trouble (here: a
// file that does not parse, is not a `part`, does not build, or whose rules do not apply). A side whose
// rules do not apply gets a line pointing at `cad check NAME`: that command prints the place in the
// file and the reason, which the one line here has no room for.
//
// One level per run: --faces and --checks together are refused, so one call does one build-and-compare
// and the output never mixes two levels.
//
// `cad diff --git PATH OLD-FILE OLD-HEX OLD-MODE NEW-FILE NEW-HEX NEW-MODE` is for git, which runs it
// when a repository turns on an external driver for these files:
//   git config diff.cad.command "cad diff --git"
//   *.part diff=cad            (in .gitattributes)
// git appends the seven arguments and reads the driver's standard output as the patch. This form
// always exits 0 and reports its problems in that output instead: a non-zero exit makes git stop
// `git diff` altogether, which would hide every other file's diff. The hex and mode arguments are
// git's own bookkeeping and are not used here.
//
// git passes /dev/null for a side that does not exist in that comparison — a file added on one side
// of a commit, deleted on the other — so present is false for exactly the added and deleted cases,
// and the output says "new file" or "deleted file" rather than diffing against an empty file.
//
// A file that does not parse is reported, not hidden: the reader needs to know the diff is missing
// (a line silently absent from a patch is indistinguishable from a file that did not change). The
// line is the compiler format that format_source uses, `name:line:column: error: message`, built from
// the one Diagnostic parse_file appends.
//
// Layering: the program (app/cad.cpp, a later task) only reads the files git or the user named and
// prints what comes back; every decision — which arguments mean what, the statuses, the lines — is
// here, where it is unit-testable without a file system.
//
// Cost: two tokenizes and two parses (linear in the two file sizes), then one pass over the tree diff.
// With --faces or --checks, both parses are followed instead by two build_part runs and a comparison of
// the two built bodies; --checks runs the checks on each built body (two run_checks runs) and compares
// the two result lists.
// Thread safety: every function here only reads what it is given and writes state local to the call,
// so they may run concurrently on any number of threads; the strings a call returns may not.
#pragma once

#include <cstddef>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/check/run_checks.hpp"
#include "cad/cli/build_errors.hpp"
#include "cad/cli/build_run.hpp"
#include "cad/cli/check_diff.hpp"
#include "cad/diff/diff_text.hpp"
#include "cad/diff/identity_diff.hpp"
#include "cad/diff/identity_text.hpp"
#include "cad/diff/tree_diff.hpp"
#include "cad/lang/expr_parser.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/build.hpp"

namespace cad::cli {

// The options of `cad diff`. git is true for the driver form; path is the path git names and is
// empty in the plain form; faces is true when the plain form was asked for the identity level and
// checks for the checks level (the git form never sets either, and the plain form refuses both
// together); old_file and new_file are the two files to compare.
struct DiffOptions {
  bool git = false;     // the driver form
  bool faces = false;   // --faces: the identity level
  bool checks = false;  // --checks: the checks level
  std::string path;     // the path git names (git form only)
  std::string old_file; // the old side
  std::string new_file; // the new side
};

// Parses the arguments that follow `diff` (args[0] is the first one after it).
//   - args[0] == "--git": the git form. It needs exactly 8 arguments in all, else the error
//     "--git takes 7 arguments: path old-file old-hex old-mode new-file new-hex new-mode". Then
//     git = true, path = args[1], old_file = args[2], new_file = args[5]; the hex and mode arguments
//     are not used. faces and checks stay false.
//   - otherwise, for each argument a in order: "--" turns on files-only the first time and is not a
//     file (after it every argument is a file, "--faces" and "--checks" included); before that, an a
//     equal to "--faces" turns on faces and an a equal to "--checks" turns on checks — more than once
//     is the same as once — and neither is a file; any other a starting with '-' is an error
//     "unknown option '" + a + "'" (so "--git" in any other position is
//     one too); anything else is a file. Then, when both faces and checks are set, the error
//     "--faces and --checks cannot be combined"; then exactly two files, else the error
//     "expected two files". old_file and new_file are the two, in order.
// Returns the options, or std::nullopt with error set (no newline); error is left unchanged on
// success.
inline std::optional<DiffOptions> parse_diff_args(std::span<const std::string_view> args,
                                                  std::string& error) {
  DiffOptions opt;
  // The git driver form: --git plus git's seven arguments.
  if (!args.empty() && args[0] == "--git") {
    if (args.size() != 8) {
      error = "--git takes 7 arguments: path old-file old-hex old-mode new-file new-hex new-mode";
      return std::nullopt;
    }
    opt.git = true;
    opt.path = std::string(args[1]);
    opt.old_file = std::string(args[2]);
    opt.new_file = std::string(args[5]);
    return opt;
  }
  std::vector<std::string> files;
  bool files_only = false;
  for (const std::string_view a : args) {
    if (files_only) {
      files.emplace_back(a);
      continue;
    }
    if (a == "--") {
      files_only = true;
      continue;
    }
    if (a == "--faces") {
      opt.faces = true;
      continue;
    }
    if (a == "--checks") {
      opt.checks = true;
      continue;
    }
    if (!a.empty() && a[0] == '-') {
      error = "unknown option '" + std::string(a) + "'";
      return std::nullopt;
    }
    files.emplace_back(a);
  }
  if (opt.faces && opt.checks) {
    error = "--faces and --checks cannot be combined";
    return std::nullopt;
  }
  if (files.size() != 2) {
    error = "expected two files";
    return std::nullopt;
  }
  opt.old_file = files[0];
  opt.new_file = files[1];
  return opt;
}

// One side of the diff. name is how messages refer to it (the path git named, or the one the user
// gave); present is false when git passed /dev/null, i.e. the file is new or deleted; text is the
// file's contents.
struct DiffInput {
  std::string name;     // how messages refer to it
  bool present = true;  // false when git passes /dev/null
  std::string text;     // the file's contents
};

// What `cad diff` prints and its exit status: status the value the program exits with, out its
// standard output, err its standard error.
struct DiffRun {
  int status = 0;
  std::string out;
  std::string err;
};

namespace detail {

// Parses in.text into tree, which must be default-constructed: tokens = tokenize(in.text), then
// parse_file(tokens, tree, diagnostics).
// Success: returns true and leaves error unchanged.
// Failure: returns false and sets error to in.name + ":" + line + ":" + column + ": error: " +
// message + "\n", from the one diagnostic parse_file appended, the numbers in decimal.
inline bool parse_input(const DiffInput& in, cad::lang::SyntaxTree& tree, std::string& error) {
  const std::vector<cad::lang::Token> tokens = cad::lang::tokenize(in.text);
  std::vector<cad::lang::Diagnostic> diags;
  if (cad::lang::parse_file(tokens, tree, diags)) return true;
  const cad::lang::Diagnostic& d = diags.front();
  error = in.name + ":" + std::to_string(d.line) + ":" + std::to_string(d.column) + ": error: " +
          d.message + "\n";
  return false;
}

}  // namespace detail

// Decides what one `cad diff` prints and exits with. Steps:
//   1. Git form only: out = "cad diff " + opt.path + "\n"; then if neither side is present return; if
//      the old side is not present, out += "new file\n" and return; if the new side is not present,
//      out += "deleted file\n" and return.
//   2. Parse the old side, then the new side (detail::parse_input; the old side's error wins). On
//      failure: git form: out += "cannot compare: " + error, status 0; plain form: status 2, err =
//      error, out empty.
//   3. Plain form with opt.faces or opt.checks only: each side must be a part — the root statement's
//      keyword is "part", the old side checked first — else status 2 and err = name + ":" + line +
//      ":" + column + ": error: not a part: cad diff --faces compares `part` files\n", that root's
//      line and column, the same line with "--checks" when opt.checks. Then build_part(tree, tree.root,
//      kBuildTolerance) on the old side, then the new; the first failure gives status 2 and
//      err = build_error_line(tree, result, name) for that side.
//      With opt.checks: oc = run_checks(old tree, old build's state, nullptr) — the part's own rules
//      only; when !oc.rules_ok: status 2 and err = old name + ": error: its rules do not apply (cad
//      check " + old name + " says why)\n". Then nc likewise for the new side, with the new name. Then
//      changes = check_diff(oc.results, nc.results, kBuildTolerance) and out = check_diff_text
//      (changes); status 0 when there are no check changes, else 1.
//      With opt.faces: changes = identity_diff(old body, old names, new body, new names,
//      kBuildTolerance) and out = identity_text(changes, kBuildTolerance); status 0 when there are no
//      face changes, else 1.
//   4. changes = diff_trees(old, new); text = diff_text(changes). Git form: out += text, or
//      "no change in meaning\n" when there are no changes; status 0. Plain form: out = text; status 0
//      when there are no changes, else 1.
// The plain form never looks at present. May throw std::bad_alloc; nothing else.
inline DiffRun run_diff(const DiffOptions& opt, const DiffInput& old_in, const DiffInput& new_in) {
  DiffRun run;
  if (opt.git) {
    run.out = "cad diff " + opt.path + "\n";
    if (!old_in.present && !new_in.present) return run;
    if (!old_in.present) {
      run.out += "new file\n";
      return run;
    }
    if (!new_in.present) {
      run.out += "deleted file\n";
      return run;
    }
  }
  std::string error;
  cad::lang::SyntaxTree old_tree;
  cad::lang::SyntaxTree new_tree;
  bool ok = detail::parse_input(old_in, old_tree, error);
  if (ok) ok = detail::parse_input(new_in, new_tree, error);
  if (!ok) {
    if (opt.git) {
      run.out += "cannot compare: " + error;
      return run;
    }
    run.status = 2;
    run.err = error;
    return run;
  }
  if ((opt.faces || opt.checks) && !opt.git) {
    // The identity and checks levels compare two built bodies, so each side has to be a part. The
    // line a side that is not one gets is the compiler format, as in a parse error; the old side is
    // checked first. The message names the option that was given.
    const std::string_view level = opt.checks ? "--checks" : "--faces";
    const auto not_a_part = [&level](const DiffInput& in, const cad::lang::SyntaxTree& tree) {
      const cad::lang::Statement& root = tree.statements[static_cast<std::size_t>(tree.root)];
      if (root.keyword == "part") return std::string();
      return in.name + ":" + std::to_string(root.line) + ":" + std::to_string(root.column) +
             ": error: not a part: cad diff " + std::string(level) + " compares `part` files\n";
    };
    run.err = not_a_part(old_in, old_tree);
    if (run.err.empty()) run.err = not_a_part(new_in, new_tree);
    if (!run.err.empty()) {
      run.status = 2;
      return run;
    }
    const cad::model::BuildResult old_build =
        cad::model::build_part(old_tree, old_tree.root, kBuildTolerance);
    if (old_build.error != cad::model::BuildError::none) {
      run.status = 2;
      run.err = build_error_line(old_tree, old_build, old_in.name);
      return run;
    }
    const cad::model::BuildResult new_build =
        cad::model::build_part(new_tree, new_tree.root, kBuildTolerance);
    if (new_build.error != cad::model::BuildError::none) {
      run.status = 2;
      run.err = build_error_line(new_tree, new_build, new_in.name);
      return run;
    }
    if (opt.checks) {
      // Each side is checked with the rules of its own part file only: run_checks gets no project
      // rule file.
      const cad::check::ChecksRun oc = cad::check::run_checks(old_tree, old_build.state, nullptr);
      if (!oc.rules_ok) {
        run.status = 2;
        run.err = old_in.name + ": error: its rules do not apply (cad check " + old_in.name +
                  " says why)\n";
        return run;
      }
      const cad::check::ChecksRun nc = cad::check::run_checks(new_tree, new_build.state, nullptr);
      if (!nc.rules_ok) {
        run.status = 2;
        run.err = new_in.name + ": error: its rules do not apply (cad check " + new_in.name +
                  " says why)\n";
        return run;
      }
      const std::vector<CheckChange> changes =
          check_diff(oc.results, nc.results, kBuildTolerance);
      run.out = check_diff_text(changes);
      run.status = changes.empty() ? 0 : 1;
      return run;
    }
    const std::vector<cad::diff::FaceChange> changes =
        cad::diff::identity_diff(old_build.state.body, old_build.state.names, new_build.state.body,
                                 new_build.state.names, kBuildTolerance);
    run.out = cad::diff::identity_text(changes, kBuildTolerance);
    run.status = changes.empty() ? 0 : 1;
    return run;
  }
  const std::vector<cad::diff::Change> changes = cad::diff::diff_trees(old_tree, new_tree);
  const std::string text = cad::diff::diff_text(changes);
  if (opt.git) {
    run.out += changes.empty() ? std::string("no change in meaning\n") : text;
    return run;
  }
  run.out = text;
  run.status = changes.empty() ? 0 : 1;
  return run;
}

}  // namespace cad::cli
