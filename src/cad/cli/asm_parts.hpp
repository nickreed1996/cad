// Loads the part files an assembly uses: the assembly's already-parsed tree and its use records in,
// one built part per use out, so a later command can check mates against real faces and put material
// and mass in the bill. Only the decisions are here; app/cad.cpp is what opens a file.
//
// The file a use names hangs off the assembly file, not the working directory (D-036): use_file_path
// gives `asm_path` up to and including its last '/', then `use_path` as written, so a project still
// builds when the command is run from somewhere else. With no '/' in `asm_path` the result is
// `use_path`; nothing is normalised and only '/' counts as a separator, so
// ("dir/e.asm", "parts/a.part") gives "dir/parts/a.part" and ("a/b/c.asm", "../p.part") gives
// "a/b/../p.part".
//
// load_used_parts walks the uses in order and, for each:
//   1. builds the path with use_file_path.
//   2. reads it into a new empty text with the given reader. A reader that returns false ends the load
//      with `name:line:column: error: use: cannot read 'path'\n` at the `use` statement, because that
//      is where the path is written; whatever the reader left in the text is ignored.
//   3. tokenizes and parses the text (detail::parse_text, cad/cli/check_cmd.hpp). Its error line is
//      passed through unchanged — it already names the part file and gives the place in THAT file
//      where the problem is, the same line `cad build` prints for it.
//   4. needs the part file's root statement to have the keyword "part", else
//      `path:line:column: error: not a part: an assembly uses `part` files\n` at that statement's own
//      line and column.
//   5. builds the part with cad::model::build_part at cad::model::kBuildTolerance. A build error ends
//      the load with cad::model::build_error_line for it.
//   6. appends the path and the built state (moved, it is large).
// One failure ends the load: no parts are returned even when earlier uses built fine, and the uses
// after the failing one are never read, because later failures are often consequences of the first.
// Every use is read and built on its own, also when two uses name the same file — no cache — so
// parts[i] belongs to uses[i] with no bookkeeping, and a part used under two names is built twice,
// which costs little. With no uses nothing is read and the status is 0.
//
// The reader is a function so this file never opens a file: it is tested without a disk and only
// app/cad.cpp touches the file system.
//
// Cost: one read, parse and build per use. Thread safety: as safe as the reader given; every other
// part reads its arguments and allocates only what it returns.
//
// Only <cstddef>, <functional>, <span>, <string>, <string_view>, <utility>, <vector>,
// cad/cli/check_cmd.hpp, cad/lang/ast.hpp, cad/model/asm_uses.hpp, cad/model/build.hpp,
// cad/model/build_report.hpp and cad/model/run_ops.hpp.
#pragma once

#include <cstddef>
#include <functional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "cad/cli/check_cmd.hpp"
#include "cad/lang/ast.hpp"
#include "cad/model/asm_uses.hpp"
#include "cad/model/build.hpp"
#include "cad/model/build_report.hpp"
#include "cad/model/run_ops.hpp"

namespace cad::cli {

// Opens one used part file and puts its text in `text`, returning false when it cannot be read.
// `path` is what use_file_path built, `text` is empty on entry, and a false return may leave
// anything in it. Injected so this code never touches the file system.
using ReadFile = std::function<bool(const std::string& path, std::string& text)>;

// One used part, built.
struct UsedPart {
  std::string path;               // the file that was read (use_file_path's result)
  cad::model::PartState state;    // the built part: its body and its face names
};

// What loading an assembly's uses gave.
struct UsedParts {
  int status = 0;                 // 0: every use loaded; 1: err holds the one error line
  std::string err;                // empty when status is 0
  std::vector<UsedPart> parts;    // parts[i] belongs to uses[i]; empty when status is 1
};

// The file a use names, seen from where the assembly file is: `asm_path` up to and including its
// last '/', then `use_path` as written. With no '/' in `asm_path` the result is `use_path`. Nothing
// is normalised and only '/' counts as a separator, so use_file_path("d\\e.asm", "a.part") is
// "a.part".
inline std::string use_file_path(std::string_view asm_path, std::string_view use_path) {
  const std::size_t slash = asm_path.find_last_of('/');
  if (slash == std::string_view::npos)
    return std::string(use_path);
  return std::string(asm_path.substr(0, slash + 1)) + std::string(use_path);
}

// Reads and builds the part file of every use, in order, so parts[i] belongs to uses[i].
// `tree` is the parsed assembly file and `name` its path as the user typed it — both only for the
// line, column and name an error line needs; `read` opens the files. The first use that cannot be
// read, does not parse, is not a `part` file or does not build ends the call with status 1, that
// error line and no parts; see the file header for each line. Success gives status 0, an empty err
// and one part per use; with no uses, nothing is read.
inline UsedParts load_used_parts(const cad::lang::SyntaxTree& tree, std::string_view name,
                                 std::span<const cad::model::UseRecord> uses,
                                 const ReadFile& read) {
  UsedParts out;
  std::vector<UsedPart> parts;
  for (const cad::model::UseRecord& use : uses) {
    const std::string path = use_file_path(name, use.path);
    std::string text;
    if (!read(path, text)) {
      const cad::lang::Statement& stmt = tree.statements[static_cast<std::size_t>(use.stmt)];
      out.status = 1;
      out.err = std::string(name) + ":" + std::to_string(stmt.line) + ":" +
                std::to_string(stmt.column) + ": error: use: cannot read '" + path + "'\n";
      return out;
    }
    cad::lang::SyntaxTree part_tree;
    std::string err;
    if (!detail::parse_text(text, path, part_tree, err)) {
      out.status = 1;
      out.err = err;
      return out;
    }
    const cad::lang::Statement& root =
        part_tree.statements[static_cast<std::size_t>(part_tree.root)];
    if (root.keyword != "part") {
      out.status = 1;
      out.err = path + ":" + std::to_string(root.line) + ":" + std::to_string(root.column) +
                ": error: not a part: an assembly uses `part` files\n";
      return out;
    }
    cad::model::BuildResult built =
        cad::model::build_part(part_tree, part_tree.root, cad::model::kBuildTolerance);
    if (built.error != cad::model::BuildError::none) {
      out.status = 1;
      out.err = cad::model::build_error_line(part_tree, built, path);
      return out;
    }
    parts.push_back(UsedPart{path, std::move(built.state)});
  }
  out.parts = std::move(parts);
  return out;
}

}  // namespace cad::cli
