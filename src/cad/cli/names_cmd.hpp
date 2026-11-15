// names_cmd.hpp — the decisions of `cad names FILE` (SPEC §10): one row per generated face name, with the
// statement that created it and that statement's line. The part is built the way `cad build` builds it and
// the rows follow the built part's names in face order, so they are the names `cad build --names` already
// prints, placed at their source:
//
//     stock.bottom             process mill_3axis (line 4)
//     top_face.floor           op face_mill "top_face" (line 8)
//     cable_slot.corner[+X-Y]  op pocket "cable_slot" (line 12)
//     mount[1].bore            op hole "mount[1..4]" (line 18)
//
// This is the other half of naming: a name is a stable handle you can quote in a report or a diff, and the
// table says where each one came from, so a person holding a name goes from it to the statement that made
// it. The line is what makes the jump — an editor or a person opens the file at it. The program
// (app/cad.cpp, a later task) only reads the file and writes what this returns, so every decision is here
// and unit-testable without a file system.
//
// Usage: cad names [--] FILE
//
// parse_names_args parses the arguments after the command word: "--" ends the options, exactly one file is
// required, and any other argument starting with '-' is an unknown option. The program prints such an
// error with cad's usage and exits 2.
//
// How a row is placed: a name's op is the name's op part, the text before its first '.' or '[' —
// "cable_slot" for cable_slot.corner[+X-Y], "mount" for mount[1].bore, all of a name with neither. The row
// goes at the first statement of the part's block, in the order the statements appear, whose keyword is
// "op" and whose op part matches — the op's own name without its "[1..4]" pattern, which is why
// mount[1].bore lands on op hole "mount[1..4]" (line 18), the pattern that generated the instance. A name
// whose op part is "stock" is placed at the process statement instead, because the stock and its faces are
// made there.
//
// Why "(unknown)" and not an error: a name the table cannot place is still worth listing, so it gets a row
// with origin "(unknown)" and no line instead of failing the command.
//
// The alignment: every name is padded to the longest name plus two spaces, so the origins start in one
// column and a line's own text stays readable.
//
// The statuses and error lines are cad build's: status 0 with the table, or status 1 with
// the one line a parse, a non-part file or a failed build produces, in the
// name:line:column: error: message form an editor or a CI log links to a place in the file.
//
// Cost: one build_part over the file (dominant), then name_rows at O(names · statements) and names_table
// at O(characters). Thread safety: every function reads the tree and its arguments and allocates only what
// it returns, so concurrent calls on shared read-only inputs are safe.
//
// Only <cstddef>, <cstdint>, <optional>, <span>, <string>, <string_view>, <vector>,
// cad/cli/build_errors.hpp, cad/cli/build_run.hpp, cad/cli/check_cmd.hpp and cad/model/build.hpp.
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/cli/build_errors.hpp"
#include "cad/cli/build_run.hpp"
#include "cad/cli/check_cmd.hpp"
#include "cad/model/build.hpp"

namespace cad::cli {

// One row of the table: the face name, the statement that created it ("(unknown)" when none), and
// that statement's line (0 when none, which names_table leaves off the line).
struct NameRow {
  std::string name;
  std::string origin;
  std::uint32_t line = 0;
};

namespace detail {

// The op part of a face name: its text before the first '.' or '[', all of it when it has neither, so
// "cable_slot" for "cable_slot.corner[+X-Y]" and "mount" for "mount[1].bore". A view into name. O(length).
inline std::string_view name_op(std::string_view name) {
  std::size_t cut = name.find('.');
  const std::size_t br = name.find('[');
  if (br != std::string_view::npos && (cut == std::string_view::npos || br < cut))
    cut = br;
  return cut == std::string_view::npos ? name : name.substr(0, cut);
}

// The op part of an op statement's name argument: its text before the first '[', all of it without one, so
// "mount" for "mount[1..4]". A view into text. O(length).
inline std::string_view arg_base(std::string_view text) {
  const std::size_t br = text.find('[');
  return br == std::string_view::npos ? text : text.substr(0, br);
}

}  // namespace detail

// One row per name of `names`, in that order: name, and origin and line as the file header places them —
// the first statement of tree's root block, in order, that matches, stopping the search. No statement
// matches: origin "(unknown)", line 0.
// In: tree, the parsed part file; names, the built part's face names.
// Out: names.size() rows. Cost: O(names · statements). Reads tree and names only.
inline std::vector<NameRow> name_rows(const cad::lang::SyntaxTree& tree,
                                      std::span<const std::string> names) {
  std::vector<NameRow> rows;
  rows.reserve(names.size());
  const cad::lang::Statement& root = tree.statements[static_cast<std::size_t>(tree.root)];
  for (const std::string& n : names) {
    NameRow row;
    row.name = n;
    row.origin = "(unknown)";
    const std::string_view op = detail::name_op(n);
    for (const cad::lang::StmtId s : root.body) {
      const cad::lang::Statement& st = tree.statements[static_cast<std::size_t>(s)];
      if (op == "stock") {
        // The stock's faces come from the stock made in the process statement.
        if (st.keyword == "process") {
          row.origin = "process " + std::string(detail::stmt_arg_text(tree, s, 0));
          row.line = st.line;
          break;
        }
        continue;
      }
      if (st.keyword != "op")
        continue;
      const std::string_view arg = detail::stmt_arg_text(tree, s, 1);
      if (detail::arg_base(arg) != op)
        continue;
      row.origin = "op " + std::string(detail::stmt_arg_text(tree, s, 0)) + " \"" +
                   std::string(arg) + "\"";
      row.line = st.line;
      break;
    }
    rows.push_back(std::move(row));
  }
  return rows;
}

// The table: each row on its line — name, then spaces up to w + 2 characters where w is the longest name's
// size, then origin, then " (line " + std::to_string(line) + ")" when line > 0, then "\n".
// Empty for no rows. A row's own text is never cut, so a line shorter than w still gets the two spaces.
inline std::string names_table(std::span<const NameRow> rows) {
  std::size_t w = 0;
  for (const NameRow& r : rows) {
    if (r.name.size() > w)
      w = r.name.size();
  }
  std::string out;
  for (const NameRow& r : rows) {
    out += r.name;
    out.append(w + 2 - r.name.size(), ' ');
    out += r.origin;
    if (r.line > 0)
      out += " (line " + std::to_string(r.line) + ")";
    out += '\n';
  }
  return out;
}

// What `cad names` prints: status 0 with the table in out, or status 1 with one line in err.
struct NamesRun {
  int status = 0;
  std::string out;
  std::string err;
};

// Runs `cad names` on one part file's text: the steps the file header gives.
// In: source, the part file's text; name, how the messages refer to it (the path as the user typed it, or
//   "<stdin>"), copied into the messages verbatim.
// Out, in order, the first failure of each step ending the call with status 1, its line in err and out
//   empty:
//   1. detail::parse_text fails on source: that parse error line;
//   2. the root statement's keyword is not "part": name:line:column: error: not a part: cad names lists the
//      faces of `part` files (the root's own line and column);
//   3. build_part(tree, tree.root, kBuildTolerance) fails: build_error_line (T-144), the place and message
//      of the step that failed.
// Success: status 0 with out = names_table(name_rows(tree, b.state.names)) and err empty.
// Cost: the file header's. Reads source and name only, so concurrent calls are safe.
inline NamesRun run_names(std::string_view source, std::string_view name) {
  NamesRun run;

  // 1. lex and parse; a parse error is the one line cad build prints for it.
  cad::lang::SyntaxTree tree;
  if (!detail::parse_text(source, name, tree, run.err)) {
    run.status = 1;
    return run;
  }

  // 2. the file must describe a part.
  const cad::lang::Statement& root = tree.statements[static_cast<std::size_t>(tree.root)];
  if (root.keyword != "part") {
    run.status = 1;
    run.err = std::string(name) + ":" + std::to_string(root.line) + ":" +
              std::to_string(root.column) +
              ": error: not a part: cad names lists the faces of `part` files\n";
    return run;
  }

  // 3. build.
  const cad::model::BuildResult b = cad::model::build_part(tree, tree.root, kBuildTolerance);
  if (b.error != cad::model::BuildError::none) {
    run.status = 1;
    run.err = build_error_line(tree, b, name);
    return run;
  }

  // 4. the table.
  run.out = names_table(std::span<const NameRow>(name_rows(tree, b.state.names)));
  run.status = 0;
  return run;
}

// The arguments after `names`. For each argument a, in order, with files_only false at the start: when
// !files_only, "--" sets files_only (and is not a file), and any other a starting with '-' (including "-"
// alone) is the error "unknown option '" + a + "'"; otherwise a is a file, and a second file is the error
// "more than one input file". After the loop, no file: "no input file".
// In: args, the arguments after the command word; error, left untouched on success.
// Out: the file, or std::nullopt with error set to the message alone, without a newline. An empty argument
// does not start with '-', so it is a file. Cost: O(arguments).
inline std::optional<std::string> parse_names_args(std::span<const std::string_view> args,
                                                   std::string& error) {
  bool files_only = false;
  std::optional<std::string> file;
  for (const std::string_view a : args) {
    if (!files_only && a == "--") {
      files_only = true;
      continue;
    }
    if (!files_only && a.starts_with('-')) {
      error = "unknown option '" + std::string(a) + "'";
      return std::nullopt;
    }
    if (file) {
      error = "more than one input file";
      return std::nullopt;
    }
    file = std::string(a);
  }
  if (!file) {
    error = "no input file";
    return std::nullopt;
  }
  return file;
}

}  // namespace cad::cli
