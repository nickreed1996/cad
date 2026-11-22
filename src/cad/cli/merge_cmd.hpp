// merge_cmd.hpp — the decisions of `cad merge [-o OUT] [-p PATH] [--] BASE OURS THEIRS`
// (SPEC §7.2 and §7.4.1, docs/algorithms/merge.md): what its arguments are, and from the three files' texts
// the merged file's text or the conflict report — the same form git's merge driver calls,
// `cad merge %O %A %B`, so OUT is where the result goes and is OURS when -o is not given, because that is
// where git's driver expects it.
//
// The statuses are diff's and git's: 0 the file merged, its text in text; 1 conflicts, the report in err;
// 2 trouble, one error line in err.
//
// merge_sources, in four steps, the first failure ending the call:
//   1. parse base, then ours, then theirs (detail::merge_parse); a file that does not parse is status 2
//      with its own line and message;
//   2. format ours and theirs and parse each canonical text again, so those trees' positions are positions
//      in the text the lines get cut out of;
//   3. merge_trees: conflicts give status 1, the conflict lines plus the count line, and no text;
//   4. merge_text, then parse and format that: status 0 with the text.
//
// Why the canonical text and the last format: merge_text puts a file together from whole lines, which needs
// every statement to own exactly the lines the formatter writes for it, and line assembly can leave what
// the formatter would change — a block both sides emptied, a doubled blank line. Formatting the merged tree
// settles that, so the text the command writes is what `cad fmt` would write for it. When anything
// conflicts nothing is produced: phase 1 has no conflict markers, the report names each entity, and the
// caller leaves ours as it is.
//
// Not here yet: the build that finds the semantic conflicts — the merged part that does not build, or
// fails a check both parents passed — and the command itself, which reads the three files and writes OUT.
//
// Determinism (D-004): the result depends on the three texts and the names alone; every step is a fixed
// pass over them, so it is identical in every build and on every thread count.
// Cost: the three parses and the two formats dominate. All of it is linear in the files but for the merge's
// small quadratic terms.
// Thread safety: every function here is pure — it reads only its arguments and returns a fresh value — so
// concurrent calls on shared read-only inputs are safe.
//
// Only <cstddef>, <optional>, <span>, <string>, <string_view>, <vector> and cad/diff/merge3.hpp,
// cad/diff/merge_report.hpp, cad/diff/merge_text.hpp, cad/lang/format.hpp, cad/lang/lexer.hpp,
// cad/lang/parser.hpp.
#pragma once

#include <cstddef>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/diff/merge3.hpp"
#include "cad/diff/merge_report.hpp"
#include "cad/diff/merge_text.hpp"
#include "cad/lang/format.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"

namespace cad::cli {

// The three files of `cad merge`, where the result goes and the name the messages use.
struct MergeOptions {
  std::string base;    // the common ancestor
  std::string ours;    // our version
  std::string theirs;  // their version
  std::string out;     // -o OUT; ours when -o is not given (git's driver expects the result there)
  std::string path;    // -p PATH: the name messages use for the merged file; empty when not given
};

// Parses the arguments that follow `merge` (args[0] is the first one after it). For each argument a, in
// order, files_only false at the start:
//   - when !files_only:
//       "--": files_only = true, and it is not an operand;
//       "-o": takes the next argument verbatim as out and skips it, so a value starting with '-' stays a
//         value; no next argument: the error "option '-o' needs a file name" (this test comes first, so a
//         second -o with no argument after it gives it too); a second -o: "option '-o' given twice";
//       "-p": takes the next argument verbatim as path and skips it, so a value starting with '-' stays a
//         value; no next argument: the error "option '-p' needs a path" (this test comes first, so a
//         second -p with no argument after it gives it too); a second -p: "option '-p' given twice";
//       any other a starting with '-' (including "-" alone): the error "unknown option '" + a + "'";
//   - otherwise: a is an operand.
// After the loop, a number of operands other than 3 is the error "expected the base, ours and theirs files".
// Returns {operand 0, operand 1, operand 2, out, path}, out = ours when -o was not given and path = "" when
// -p was not given (an empty -o value is a value, so it suppresses that default and a second -o is still
// "given twice"). std::nullopt on the first refusal with error set to its text (no newline); error is left
// unchanged on success. Reads args only.
inline std::optional<MergeOptions> parse_merge_args(std::span<const std::string_view> args,
                                                    std::string& error) {
  std::vector<std::string> operands;
  std::optional<std::string> out;
  std::optional<std::string> path;
  bool files_only = false;
  for (std::size_t i = 0; i < args.size(); ++i) {
    const std::string_view a = args[i];
    if (!files_only) {
      if (a == "--") {
        files_only = true;
        continue;
      }
      if (a == "-o") {
        if (i + 1 >= args.size()) {
          error = "option '-o' needs a file name";
          return std::nullopt;
        }
        if (out.has_value()) {
          error = "option '-o' given twice";
          return std::nullopt;
        }
        out = std::string(args[i + 1]);
        ++i;
        continue;
      }
      if (a == "-p") {
        if (i + 1 >= args.size()) {
          error = "option '-p' needs a path";
          return std::nullopt;
        }
        if (path.has_value()) {
          error = "option '-p' given twice";
          return std::nullopt;
        }
        path = std::string(args[i + 1]);
        ++i;
        continue;
      }
      if (!a.empty() && a[0] == '-') {
        error = "unknown option '" + std::string(a) + "'";
        return std::nullopt;
      }
    }
    operands.push_back(std::string(a));
  }
  if (operands.size() != 3) {
    error = "expected the base, ours and theirs files";
    return std::nullopt;
  }
  MergeOptions opt;
  opt.base = operands[0];
  opt.ours = operands[1];
  opt.theirs = operands[2];
  opt.out = out.has_value() ? *out : opt.ours;
  if (path.has_value()) {
    opt.path = *path;
  }
  return opt;
}

// What the merge decided: status 0 with the merged file's text; 1 with the conflict report in err;
// 2 with an error line in err. text is empty unless status is 0.
struct MergeRun {
  int status = 0;
  std::string text;
  std::string err;
};

namespace detail {

// tokenize + parse_file into tree: true when the text parses.
// In: text, the file's text; name, how the message refers to the file, copied in verbatim; tree,
//   default-constructed on entry, since parse_file appends to what it is given.
// Out: false on a parse error, with err = name + ":" + line + ":" + column + ": error: " + message + "\n"
//   from the one Diagnostic parse_file appends, and tree unspecified. Reads text and name only.
inline bool merge_parse(std::string_view text, std::string_view name, cad::lang::SyntaxTree& tree,
                        std::string& err) {
  const std::vector<cad::lang::Token> tokens = cad::lang::tokenize(text);
  std::vector<cad::lang::Diagnostic> diagnostics;
  if (cad::lang::parse_file(tokens, tree, diagnostics)) {
    return true;
  }
  const cad::lang::Diagnostic& d = diagnostics.front();
  err = std::string(name) + ":" + std::to_string(d.line) + ":" + std::to_string(d.column) +
        ": error: " + d.message + "\n";
  return false;
}

}  // namespace detail

// Runs `cad merge` on the three files' texts: the merged file's text, or what stopped it.
// In: base, ours, theirs, the three files' texts; opt, their names for the messages (a file that does not
//   parse is named by opt.base, opt.ours and opt.theirs, the merged file by opt.path when it is not empty,
//   else opt.ours).
// Out, in order, the first failure of each step ending the call:
//   1. detail::merge_parse of base (named opt.base), then ours (opt.ours), then theirs (opt.theirs): on a
//      failure status 2 with err that line;
//   2. ta = format_file of ours' tree, tb = format_file of theirs', each parsed again into a fresh tree, so
//      those trees' positions are positions in ta and tb, the text the lines are cut out of;
//   3. m = merge_trees(base's tree, ours' canonical tree, theirs' canonical tree); with n conflicts,
//      status 1 and err = conflicts_text(m.conflicts) + "cad merge: " + n + " conflict" (" conflicts" when
//      n != 1) + " in " + N + "\n", text empty, N being opt.path when it is not empty, else opt.ours;
//   4. merge_text over the plan and the two canonical texts, parsed and formatted: text = that, status 0,
//      err empty.
// Steps 2 and 4 cannot fail on a tree the formatter just wrote; should one of them not parse, status 2 with
// "cad merge: internal error: canonical text does not parse\n" or
// "cad merge: internal error: the merged text does not parse\n". Reads all four arguments only.
inline MergeRun merge_sources(std::string_view base, std::string_view ours,
                              std::string_view theirs, const MergeOptions& opt) {
  MergeRun run;

  // 1. the three files must parse.
  cad::lang::SyntaxTree o;
  if (!detail::merge_parse(base, opt.base, o, run.err)) {
    run.status = 2;
    return run;
  }
  cad::lang::SyntaxTree a;
  if (!detail::merge_parse(ours, opt.ours, a, run.err)) {
    run.status = 2;
    return run;
  }
  cad::lang::SyntaxTree b;
  if (!detail::merge_parse(theirs, opt.theirs, b, run.err)) {
    run.status = 2;
    return run;
  }

  // 2. canonical text, reparsed so the positions are positions in it.
  const std::string ta = cad::lang::format_file(a);
  const std::string tb = cad::lang::format_file(b);
  cad::lang::SyntaxTree a2;
  cad::lang::SyntaxTree b2;
  std::string ignored;
  if (!detail::merge_parse(ta, opt.ours, a2, ignored) ||
      !detail::merge_parse(tb, opt.theirs, b2, ignored)) {
    run.status = 2;
    run.err = "cad merge: internal error: canonical text does not parse\n";
    return run;
  }

  // 3. the plan and its conflicts.
  const cad::diff::Merge m = cad::diff::merge_trees(o, a2, b2);
  const std::size_t n = m.conflicts.size();
  if (n > 0) {
    run.status = 1;
    run.err = cad::diff::conflicts_text(m.conflicts) + "cad merge: " + std::to_string(n) +
              " conflict" + (n == 1 ? "" : "s") + " in " + (opt.path.empty() ? opt.ours : opt.path) +
              "\n";
    return run;
  }

  // 4. the merged text, formatted.
  const std::string raw = cad::diff::merge_text(m.root, a2, ta, b2, tb);
  cad::lang::SyntaxTree merged;
  if (!detail::merge_parse(raw, opt.ours, merged, ignored)) {
    run.status = 2;
    run.err = "cad merge: internal error: the merged text does not parse\n";
    return run;
  }
  run.text = cad::lang::format_file(merged);
  return run;
}

}  // namespace cad::cli
