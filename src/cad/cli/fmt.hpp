// fmt.hpp — the two pure decisions of `cad fmt` (SPEC §10: "cad fmt — canonical formatting";
// SPEC §2.3: "cad fmt rewrites any valid file to it"): format one source text to canonical text, and
// read the options that follow `fmt` on the command line.
//
// The pure part is separate from the program so it is unit-testable without a file system: the
// program (app/cad.cpp) only reads files and writes them, everything it decides is here.
//
// format_source returns the canonical text or one error line, never a thrown exception, so the
// program can print the line and set its exit status without catching anything.
//
// Error line: `name:line:column: error: message` followed by a newline — the format compilers use,
// which editors and CI logs turn into links. name is passed through verbatim (a path, or "<stdin>"),
// the numbers are the diagnostic's decimal line and column.
//
// Argument rules for parse_fmt_args, checked per argument in order: after a "--" every later argument
// is a file; "--" itself switches to that mode and is not a file; "--check" sets check; any other
// argument starting with '-' (including "-" alone) is an error; anything else is a file.
#pragma once

#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace cad::cli {

// The result of formatting one source text: on success ok is true and text is the canonical text
// (error empty); on failure ok is false and error is one line (text empty).
struct FmtResult {
  bool ok = false;
  std::string text;
  std::string error;
};

// Formats source, a whole .part/.asm file; name is how errors refer to it (a path, or "<stdin>").
// tokens = tokenize(source); a default-constructed SyntaxTree; parse_file(tokens, tree, diags).
// Success: {true, format_file(tree), ""}.
// Failure: {false, "", name + ":" + line + ":" + column + ": error: " + message + "\n"}, with line,
// column and message from the diagnostic parse_file appended, the numbers in decimal.
// Never throws for bad input.
FmtResult format_source(std::string_view source, std::string_view name);

// The options of `cad fmt`.
struct FmtOptions {
  bool check = false;               // --check: report files that are not formatted, change nothing
  std::vector<std::string> files;   // in the order given; empty means standard input
};

// Parses the arguments that follow `fmt` (args[0] is the first one after it). Rules, in order, for
// each argument a:
//   - after an argument "--", every argument is a file, whatever it starts with;
//   - "--" itself switches to that mode and is not a file;
//   - "--check" sets check (more than once is the same as once);
//   - any other argument starting with '-' (including "-" alone) is an error: return std::nullopt and
//     set error to "unknown option '" + a + "'" (no newline); error is left unchanged on success.
// Returns the options, or std::nullopt on the first unknown option.
std::optional<FmtOptions> parse_fmt_args(std::span<const std::string_view> args, std::string& error);

}  // namespace cad::cli
