// mv_cmd.hpp — the decisions of `cad mv FILE OLD NEW` (SPEC §3.5.1, D-013, docs/algorithms/rename.md):
// rename the op whose base name is OLD to NEW and record the rename as a `was "OLD"` statement, the first
// one in the op's block, so the diffs show a rename:
//
//     op pocket    "cable_slot" {          op pocket    "wire_slot" {
//       setup top                   →        was "cable_slot"
//                                            setup top
//
// The program command is a later task; this file holds its decisions, so all of it is testable without a
// file system.
//
// Why a minimal text edit and not cad fmt: a rename is a two-line change in git, and formatting the file
// would make the rename carry reformatting too. Formatting stays the user's choice.
//
// Where the record goes: at the end of the line holding the op block's '{', on its own new line indented
// the op's column plus two spaces — one level inside the block. When what follows the '{' on that line is
// more than spaces, tabs, a '\r' or a comment (the one-line block form, `op hole "m5" { setup top }`), the
// record goes right after the '{' as ` was "OLD";` and the block stays one line.
//
// Why OLD and NEW are base names: an op's identity is its name before its first '[', its base; a pattern
// such as "[1..4]" is not part of what gets renamed and stays in the text where it was.
//
// What names an op: in phase 1 every reference to an op is the op name, since nothing else in the file
// names one, and the name edit is all a rename has to reach. Assemblies will.
//
// The refusals, each one line on stderr: the file does not parse (its own line and message); the file is
// not a `part` — a rename only means something inside a part; no op has OLD as its base; NEW is not a
// valid op name (a-z, 0-9 and '_', the first character not a digit, and not "stock"); NEW is OLD, which
// renames nothing; another op already has NEW as its base, which would leave two ops with one name.
//
// The statuses: 0 renamed, with the new text and the line it prints; 1 refused, with the reason.
//
// Cost: one tokenize and parse_file over the file, then two edits into a copy of its text; the parse
// dominates.
//
// Thread safety: every function is a pure function of its arguments and allocates only what it returns, so
// concurrent calls on shared read-only inputs are safe.
//
// Only <cstddef>, <cstdint>, <optional>, <span>, <string>, <string_view>, <vector> and
// cad/cli/check_cmd.hpp.
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/cli/check_cmd.hpp"

namespace cad::cli {

// The operands of `cad mv`.
struct MvOptions {
  std::string file;      // the part file to rename in
  std::string old_name;  // an op's base name
  std::string new_name;  // its new base name
};

// Parses the arguments that follow `mv` (args[0] is the first one after it). For each argument a, in
// order, with files_only false at the start:
//   - when !files_only:
//       "--": files_only = true, and it is not an operand;
//       any other a starting with '-' (including "-" alone): error "unknown option '" + a + "'";
//   - otherwise: a is an operand.
// After the loop, a number of operands other than 3 is the error "expected a file, the old name and the
// new name".
// Returns {operand 0, operand 1, operand 2}, or std::nullopt on the first refusal with error set to its
// text (no newline); error is left unchanged on success. Reads args only.
inline std::optional<MvOptions> parse_mv_args(std::span<const std::string_view> args,
                                              std::string& error) {
  std::vector<std::string> operands;
  bool files_only = false;
  for (const std::string_view a : args) {
    if (!files_only) {
      if (a == "--") {
        files_only = true;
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
    error = "expected a file, the old name and the new name";
    return std::nullopt;
  }
  MvOptions opt;
  opt.file = operands[0];
  opt.old_name = operands[1];
  opt.new_name = operands[2];
  return opt;
}

// What `cad mv` writes and prints: status 0 with the new file text in text and one line in out, or
// status 1 with one line in err (text and out empty).
struct MvRun {
  int status = 0;
  std::string text;
  std::string out;
  std::string err;
};

namespace detail {

// The offset into text of the position (line, column): the start of that line (the byte after line - 1
// '\n's) plus column - 1. Lines are 1-based, columns are 1-based byte counts. A line or column past the
// end of text gives text.size().
inline std::size_t byte_offset(std::string_view text, std::uint32_t line, std::uint32_t column) {
  std::size_t start = 0;
  for (std::uint32_t i = 1; i < line; ++i) {
    const std::size_t nl = text.find('\n', start);
    if (nl == std::string_view::npos) {
      return text.size();
    }
    start = nl + 1;
  }
  const std::size_t past = static_cast<std::size_t>(column) - 1;
  return past > text.size() - start ? text.size() : start + past;
}

// The part of name before its first '[' — all of name without one.
inline std::string_view base_name(std::string_view name) {
  const std::size_t b = name.find('[');
  return b == std::string_view::npos ? name : name.substr(0, b);
}

// True when n is a valid op name: non-empty, every character a-z, 0-9 or '_', the first character not a
// digit, and not "stock".
inline bool valid_op_name(std::string_view n) {
  if (n.empty() || n == "stock") {
    return false;
  }
  for (std::size_t i = 0; i < n.size(); ++i) {
    const char c = n[i];
    const bool ok = (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_';
    if (!ok || (i == 0 && c >= '0' && c <= '9')) {
      return false;
    }
  }
  return true;
}

}  // namespace detail

// Runs `cad mv` on one file's text: renames the op whose base name is old_name to new_name and records the
// rename, the steps the file header gives.
// In: source, the part file's text; file, how the messages refer to it (the path as the user typed it),
//   copied into them verbatim; old_name and new_name, the two base names, as parse_mv_args gives them.
// Out, in order, the first failure of each step ending the call with status 1, its line in err and text and
//   out empty:
//   1. detail::parse_text(source, file) fails;
//   2. the root statement's keyword is not "part": file:line:column: error: not a part: cad mv renames the
//      ops of `part` files (the root's own line and column);
//   3. no op has old_name as its base: file: error: no op named 'OLD';
//   4. new_name is not a valid op name (detail::valid_op_name): file: error: 'NEW' is not a valid op name;
//   5. new_name == old_name: file: error: the new name is the old name;
//   6. some op's base is new_name: file: error: an op named 'NEW' already exists.
// An op below is a statement of the root's body whose keyword is "op", which has at least two args and
// whose args[1] is a String; its name is that String's text, its base detail::base_name of it.
// The edit, on a copy of source, in this order (the record lies after the name, so it goes in first and the
// name's position stays valid):
//   a. at the end of the line holding the op's '{', a new line holding was "OLD" indented the op's column
//      plus two spaces, when what follows the '{' on that line is empty or a comment; otherwise
//      ` was "OLD";` right after the '{';
//   b. the old_name.size() characters after the name String's opening '"' become new_name, so a pattern
//      such as "[1..4]" stays where it was.
// Success: text = the edited copy and out = renamed op <args[0]> "old name" to "new name"\n, both names in
//   full (the new one with the old one's pattern); status 0. Reads source, file and the two names only, so
//   concurrent calls are safe.
inline MvRun rename_op(std::string_view source, std::string_view file, std::string_view old_name,
                       std::string_view new_name) {
  MvRun run;

  // 1. the file must parse.
  cad::lang::SyntaxTree tree;
  if (!detail::parse_text(source, file, tree, run.err)) {
    run.status = 1;
    return run;
  }

  // 2. it must be a part.
  const cad::lang::Statement& root = tree.statements[static_cast<std::size_t>(tree.root)];
  if (root.keyword != "part") {
    run.status = 1;
    run.err = std::string(file) + ":" + std::to_string(root.line) + ":" +
              std::to_string(root.column) +
              ": error: not a part: cad mv renames the ops of `part` files\n";
    return run;
  }

  // The name String of an op statement, else null.
  const auto op_name = [&tree](const cad::lang::Statement& s) -> const cad::lang::Expr* {
    if (s.keyword != "op" || s.args.size() < 2) {
      return nullptr;
    }
    const cad::lang::Expr& e = tree.exprs[static_cast<std::size_t>(s.args[1])];
    return e.kind == cad::lang::ExprKind::String ? &e : nullptr;
  };

  // 3. the op whose base is old_name.
  const cad::lang::Statement* found = nullptr;
  const cad::lang::Expr* name = nullptr;
  for (const cad::lang::StmtId id : root.body) {
    const cad::lang::Statement& s = tree.statements[static_cast<std::size_t>(id)];
    const cad::lang::Expr* n = op_name(s);
    if (n != nullptr && detail::base_name(n->text) == old_name) {
      found = &s;
      name = n;
      break;
    }
  }
  if (found == nullptr) {
    run.status = 1;
    run.err = std::string(file) + ": error: no op named '" + std::string(old_name) + "'\n";
    return run;
  }

  // 4. the new name must be a valid op name.
  if (!detail::valid_op_name(new_name)) {
    run.status = 1;
    run.err =
        std::string(file) + ": error: '" + std::string(new_name) + "' is not a valid op name\n";
    return run;
  }

  // 5. a rename must change the name.
  if (new_name == old_name) {
    run.status = 1;
    run.err = std::string(file) + ": error: the new name is the old name\n";
    return run;
  }

  // 6. the new name must be free.
  for (const cad::lang::StmtId id : root.body) {
    const cad::lang::Statement& s = tree.statements[static_cast<std::size_t>(id)];
    const cad::lang::Expr* n = op_name(s);
    if (n != nullptr && detail::base_name(n->text) == new_name) {
      run.status = 1;
      run.err =
          std::string(file) + ": error: an op named '" + std::string(new_name) + "' already exists\n";
      return run;
    }
  }

  // 7a. the was record, inserted before the name edit so the name's position stays valid.
  std::string text(source);
  const std::size_t brace = detail::byte_offset(text, found->open_line, found->open_column);
  const std::size_t nl = text.find('\n', brace);
  const std::size_t line_end = nl == std::string::npos ? text.size() : nl;
  bool own_line = true;
  for (std::size_t i = brace + 1; i < line_end; ++i) {
    const char c = text[i];
    if (c == ' ' || c == '\t' || c == '\r') {
      continue;
    }
    own_line = c == '#';
    break;
  }
  const std::string record = std::string(old_name) + "\"";
  if (own_line) {
    const std::size_t indent = static_cast<std::size_t>(found->column) - 1 + 2;
    text.insert(line_end, "\n" + std::string(indent, ' ') + "was \"" + record);
  } else {
    text.insert(brace + 1, " was \"" + record + ";");
  }

  // 7b. the name itself, keeping anything after the base (a pattern such as "[1..4]").
  const std::size_t quote = detail::byte_offset(text, name->line, name->column);
  const std::size_t at = quote < text.size() ? quote + 1 : text.size();
  text.replace(at, old_name.size(), new_name);

  // 8. success.
  run.text = text;
  const std::string_view full_old = name->text;
  const std::string full_new =
      std::string(new_name) + std::string(full_old.substr(detail::base_name(full_old).size()));
  run.out = "renamed op " + tree.exprs[static_cast<std::size_t>(found->args[0])].text + " \"" +
            std::string(full_old) + "\" to \"" + full_new + "\"\n";
  return run;
}

}  // namespace cad::cli
