// check_cmd.hpp — the decisions of `cad check` (SPEC §5, §10): from a part file's text and, when one was
// given, a project rule file's text, to what the command prints and the status it exits with. The program
// (app/cad.cpp, a later task) only reads the files and writes what this returns; every decision is here,
// so all of it is unit-testable without a file system.
//
// Usage: cad check [--all] [--rules FILE] [--] FILE
//
// The statuses: 0 every check passed; 1 some check failed; 2 the part could not be checked at all — the
// part file or the rule file does not parse, the file is not a `part`, build_part fails, or a rule is
// wrong. 1 and 2 stay separate because a CI script needs the distinction: both are non-zero, and only 2
// says the part was never measured, so a file that does not build cannot read as a clean run.
//
// Why failures only by default: a part's passing results outnumber its failures and bury them, so the
// report holds the failures plus the "N checks, M failed" count that says how many checks ran; --all
// prints every result, which is the full record a person archives or diffs.
//
// A part with no `process` statement: run_checks runs no manufacturing check on it (T-247, D-016), so out
// leads with "no process: manufacturing checks not run\n" before the report — "0 checks, 0 failed" alone
// would read as a pass when nothing was checked. The notice goes to out, not err; the status stays 0.
//
// The "no process assigned" warning (SPEC §4.1.1, D-049): a process-neutral op (`extrude`, `revolve`,
// `fillet`, `chamfer`, ...) says what shape the part has, not how it is made (D-033, D-048). In a part that
// declares a process such an op is a place where nobody has said how the shape is produced, so out holds
// one warning line per neutral op before the results, with and without --all:
//
//   $ cad check plate.part
//   warn op chamfer "lead": no process assigned
//   14 checks, 0 failed
//
// One line per op with its kind and name, in file order: a person can find it, and the list shrinks op by
// op as intent is added (D-004 for the order). It is not counted in "N checks, M failed" and does not
// change the status: it is not a check that can fail, and CI must stay green on a part that uses a chamfer
// on purpose. A part with no process prints no such line — every op would be listed, and the notice above
// says the same thing once. A sketch op gets no line either: it makes no shape, so nothing about it needs
// a process (D-050 point 6).
//
// The under-constrained warning (SPEC §4.2.3, D-053): a sketch whose constraints leave a degree of freedom
// is still being drawn, so out holds one warning line per such sketch after the lines above and before the
// results, with and without --all:
//
//   $ cad check plate.part
//   warn op chamfer "corner": no process assigned
//   warn op sketch "outline": under-constrained: 1 degree of freedom: d.u
//   14 checks, 0 failed
//
// One line per sketch, in file order. Like the warning above it is not counted in "N checks, M failed" and
// does not change the status: the status stays what the checks give, so CI stays green on a part that is
// still being drawn. It is printed with or without a process (D-053 point 5) — a sketch's freedom has
// nothing to do with how the part is made — and in a part with no process the notice comes first, since it
// is about the whole run. Each sketch is solved here at kBuildTolerance, the tolerance the build used, so it
// is solved exactly as the build solved it (D-052). A sketch the build refuses never gets here: build_part
// fails at step 3 and the run ends with status 2.
//
// Where the rule file comes from: --rules names it and the program reads it (opt.rules). Finding one on
// its own is a later task; until then, with no --rules the checks run on the built-in defaults and the
// part's own `process` block, which is what run_checks applies (T-159).
//
// The error lines are build_errors.hpp's form (T-144) — name:line:column: error: message\n — so an editor
// or CI log links each line to a place in a file. A rejected rule names the project file when the
// rejection came from it and the part file otherwise (ChecksRun::project says which, T-159); the place is
// the expression apply_rules blamed, or the statement it names when it blames no expression.
//
// Cost: one tokenize and parse_file per file, then build_part plus run_checks on the part, plus one sketch
// solve per sketch; those dominate, the rest being string building.
//
// Thread safety: every function is a pure function of its arguments and allocates only what it returns, so
// concurrent calls on shared read-only inputs (one const CheckOptions each) are safe.
//
// Only <cstddef>, <cstdint>, <iterator>, <optional>, <span>, <string>, <string_view>, <vector>,
// cad/check/report.hpp, cad/check/rules.hpp, cad/check/run_checks.hpp, cad/cli/build_errors.hpp,
// cad/cli/build_run.hpp, cad/cli/check_sketch.hpp, cad/lang/expr_parser.hpp, cad/lang/lexer.hpp,
// cad/lang/parser.hpp, cad/model/build.hpp, cad/model/error_names.hpp and cad/model/op_list.hpp.
#pragma once

#include <cstddef>
#include <cstdint>
#include <iterator>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/check/report.hpp"
#include "cad/check/rules.hpp"
#include "cad/check/run_checks.hpp"
#include "cad/cli/build_errors.hpp"
#include "cad/cli/build_run.hpp"
#include "cad/cli/check_sketch.hpp"
#include "cad/lang/expr_parser.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/build.hpp"
#include "cad/model/error_names.hpp"
#include "cad/model/op_list.hpp"

namespace cad::cli {

// The options of `cad check`.
struct CheckOptions {
  std::string file;   // the part file
  std::string rules;  // --rules: a project rule file; empty: none
  bool all = false;   // --all: every result, not only failures
};

// Parses the arguments that follow `check` (args[0] is the first one after it), the rules of
// parse_build_args (cad/cli/build_cmd.hpp). For each argument a, in order, with files_only false at the
// start:
//   - when !files_only:
//       "--": files_only = true, next argument;
//       "--all": all = true, next argument (more than once is the same as once);
//       "--rules": if a is the last argument: error "option '--rules' needs a file name"; if --rules was
//             already given: error "option '--rules' given twice"; else rules = the next argument,
//             whatever it is (even "-x" or "--"), and that argument is skipped;
//       any other a starting with '-' (including "-" alone): error "unknown option '" + a + "'";
//   - otherwise (a file, or anything once files_only): if a file was already given: error "more than one
//     input file"; else file = a.
// After the loop, no file given: error "no input file".
// Returns the options, or std::nullopt on the first refusal with error set to its text (no newline); the
// first error in argument order wins and error is left unchanged on success. Reads args only.
inline std::optional<CheckOptions> parse_check_args(std::span<const std::string_view> args,
                                                    std::string& error) {
  CheckOptions opt;
  bool files_only = false;
  bool rules_given = false;
  bool file_given = false;
  for (std::size_t i = 0; i < args.size(); ++i) {
    const std::string_view a = args[i];
    if (!files_only) {
      if (a == "--") {
        files_only = true;
        continue;
      }
      if (a == "--all") {
        opt.all = true;
        continue;
      }
      if (a == "--rules") {
        if (i + 1 >= args.size()) {
          error = "option '--rules' needs a file name";
          return std::nullopt;
        }
        if (rules_given) {
          error = "option '--rules' given twice";
          return std::nullopt;
        }
        rules_given = true;
        opt.rules = std::string(args[i + 1]);
        ++i;
        continue;
      }
      if (!a.empty() && a[0] == '-') {
        error = "unknown option '" + std::string(a) + "'";
        return std::nullopt;
      }
    }
    if (file_given) {
      error = "more than one input file";
      return std::nullopt;
    }
    file_given = true;
    opt.file = std::string(a);
  }
  if (!file_given) {
    error = "no input file";
    return std::nullopt;
  }
  return opt;
}

// What `cad check` prints and its exit status: status 0 (every check passed, or the part has no `process`
// statement — whose out starts with the notice run_check's step 5 gives) or 1 (some failed) with the report
// in out and err empty, or 2 (the part could not be checked) with the one line in err and out empty.
struct CheckRun {
  int status = 0;
  std::string out;
  std::string err;
};

namespace detail {

// The spelling of e's enumerator exactly as declared in cad/check/rules.hpp ("none" for none, "bad_tool",
// "tool_value", "bad_rule", "unknown_rule", "eval", "not_length", "not_number", "not_positive",
// "bad_drill", "bad_tap", "unknown_thread", "bad_envelope"); "unknown" for a value past the last. The
// array is correct only while the enumerators stay 0, 1, ..., 12 in that order, so a new enumerator goes
// into this array in the same place. O(1), reads constexpr data only.
inline std::string_view rule_error_name(cad::check::RuleError e) noexcept {
  constexpr std::string_view k[] = {"none",         "bad_tool",   "tool_value", "bad_rule",
                                    "unknown_rule", "eval",       "not_length", "not_number",
                                    "not_positive", "bad_drill",  "bad_tap",    "unknown_thread",
                                    "bad_envelope"};
  const std::size_t i = static_cast<std::size_t>(e);
  return i < std::size(k) ? k[i] : "unknown";
}

// tokenize(text) and parse_file into tree, the two steps `cad fmt` runs on a file.
// In: text, the file's text; name, how a failure refers to it (the path as the user typed it), copied into
// the message verbatim; tree, default-constructed on entry, as parse_file requires.
// Out: true on success, and tree holds the tree. false on the first parse error, tree unspecified, and
// err = name + ":" + line + ":" + column + ": error: " + message + "\n" from the one Diagnostic
// parse_file appends — the same line `cad build` prints for a parse error.
inline bool parse_text(std::string_view text, std::string_view name, cad::lang::SyntaxTree& tree,
                       std::string& err) {
  const std::vector<cad::lang::Token> tokens = cad::lang::tokenize(text);
  std::vector<cad::lang::Diagnostic> diags;
  if (cad::lang::parse_file(tokens, tree, diags)) {
    return true;
  }
  const cad::lang::Diagnostic& d = diags.front();
  err = std::string(name) + ":" + std::to_string(d.line) + ":" + std::to_string(d.column) +
        ": error: " + d.message + "\n";
  return false;
}

// The "no process assigned" warnings of a part that declares a process (SPEC §4.1.1, D-049).
// In: ops, the part's op records, in the order collect_ops returns them.
// Out: for each op whose kind is neither process-native (cad::model::is_process_native) nor skipped
// here as not a shape (cad::model::is_shape_op — a sketch makes no shape, so nothing about it needs a
// process, D-050 point 6), one line
//   "warn op " + op_kind_name(kind) + " \"" + name + "\": no process assigned\n"
// where the name is as the file writes it: op.name, followed by "[" + first + ".." + last + "]" when
// op.pattern. Process-native ops and sketches give no line; no ops, or none neutral, gives "". The
// order is ops' own order, and the lines are not counted as checks. Reads ops only, so concurrent calls
// are safe.
inline std::string no_process_lines(std::span<const cad::model::OpRecord> ops) {
  std::string out;
  for (const cad::model::OpRecord& op : ops) {
    if (cad::model::is_process_native(op.kind) || !cad::model::is_shape_op(op.kind)) {
      continue;
    }
    out += "warn op ";
    out += cad::model::op_kind_name(op.kind);
    out += " \"";
    out += op.name;
    if (op.pattern) {
      out += '[';
      out += std::to_string(op.first);
      out += "..";
      out += std::to_string(op.last);
      out += ']';
    }
    out += "\": no process assigned\n";
  }
  return out;
}

}  // namespace detail

// Runs `cad check` on one part file's text: the steps the file header gives, from the text to the status
// and the two texts.
// In: source, the part file's text; opt, the options of parse_check_args — opt.file and opt.rules name the
//   two files in the messages and are otherwise not read, since this opens no file; rules_source, the rule
//   file's text, or nullptr when --rules gave none.
// Out, in order, the first failure of each step ending the call with status 2, its line in err and out
//   empty:
//   1. detail::parse_text of source as opt.file, then of *rules_source as opt.rules when given;
//   2. the root statement's keyword is not "part": opt.file:line:column: error: not a part: cad check
//      checks `part` files (the root's own line and column);
//   3. build_part(tree, tree.root, kBuildTolerance) fails: build_error_line (T-144), the place and message
//      of the step that failed;
//   4. run_checks(tree, b.state, the project tree or nullptr) reports !rules_ok: the tree and file name of
//      the file at fault — project and opt.rules when ChecksRun::project, else tree and opt.file — the
//      place the blamed expression when there is one else the blamed statement, and the message
//      "rule: " + rule_error_name(error), plus ": " + error_name(arg) for tool_value;
//   5. success: out, in order: when c.has_process, detail::no_process_lines(collect_ops(tree,
//      tree.root).ops) (the "no process assigned" warnings), else "no process: manufacturing checks not
//      run\n" (the notice, and no such warning is printed); then detail::under_constrained_lines(tree,
//      tree.root, kBuildTolerance) (the under-constrained warnings, printed with or without a process);
//      then report_text(c.results, !opt.all) — the failures only unless --all. Both warning blocks come
//      first, with and without --all, and change neither the count line nor the status. Status 0 when every
//      check passed, 1 when some failed, with err empty.
// Cost: the file header's. Reads source, opt and rules_source only, so concurrent calls are safe.
inline CheckRun run_check(std::string_view source, const CheckOptions& opt,
                          const std::string* rules_source) {
  CheckRun run;

  // 1. parse the part file, then the rule file.
  cad::lang::SyntaxTree tree;
  if (!detail::parse_text(source, opt.file, tree, run.err)) {
    run.status = 2;
    return run;
  }
  cad::lang::SyntaxTree project;
  if (rules_source != nullptr &&
      !detail::parse_text(*rules_source, opt.rules, project, run.err)) {
    run.status = 2;
    return run;
  }

  // 2. the part file must describe a part.
  const cad::lang::Statement& root = tree.statements[static_cast<std::size_t>(tree.root)];
  if (root.keyword != "part") {
    run.status = 2;
    run.err = opt.file + ":" + std::to_string(root.line) + ":" + std::to_string(root.column) +
              ": error: not a part: cad check checks `part` files\n";
    return run;
  }

  // 3. build.
  const cad::model::BuildResult b = cad::model::build_part(tree, tree.root, kBuildTolerance);
  if (b.error != cad::model::BuildError::none) {
    run.status = 2;
    run.err = build_error_line(tree, b, opt.file);
    return run;
  }

  // 4. the checks; a rejected rule set names the file and place apply_rules blamed.
  const cad::check::ChecksRun c =
      cad::check::run_checks(tree, b.state, rules_source != nullptr ? &project : nullptr);
  if (!c.rules_ok) {
    run.status = 2;
    const cad::lang::SyntaxTree& t = c.project ? project : tree;
    const std::string& name = c.project ? opt.rules : opt.file;
    std::uint32_t line = 1;
    std::uint32_t column = 1;
    if (c.rules_error.expr != 0) {
      const cad::lang::Expr& e = t.exprs[static_cast<std::size_t>(c.rules_error.expr)];
      line = e.line;
      column = e.column;
    } else {
      const cad::lang::Statement& st = t.statements[static_cast<std::size_t>(c.rules_error.stmt)];
      line = st.line;
      column = st.column;
    }
    std::string message = "rule: " + std::string(detail::rule_error_name(c.rules_error.error));
    if (c.rules_error.error == cad::check::RuleError::tool_value) {
      message += ": ";
      message += cad::model::error_name(c.rules_error.arg);
    }
    run.err = name + ":" + std::to_string(line) + ":" + std::to_string(column) + ": error: " +
              message + "\n";
    return run;
  }

  // 5. the report.
  if (!c.has_process) {
    run.out = "no process: manufacturing checks not run\n";
  } else {
    run.out = detail::no_process_lines(cad::model::collect_ops(tree, tree.root).ops);
  }
  run.out += detail::under_constrained_lines(tree, tree.root, kBuildTolerance);
  run.out += cad::check::report_text(c.results, !opt.all);
  run.status = c.ok ? 0 : 1;
  return run;
}

}  // namespace cad::cli
