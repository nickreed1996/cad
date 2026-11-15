// explain_cmd.hpp — the decisions of `cad explain FILE NAME` (SPEC §10): what created an entity, what it
// absorbed, what references it. Phase 1 answers that for one face name, in three lines:
//
//     cable_slot.corner[+X+Y]
//       created by: op pocket "cable_slot" (line 12)
//       surface: cylinder, radius 3
//       checks: 3
//         ok   cable_slot.corner[+X+Y]: corner_radius 3 >= 1.5 (min_tool_diameter)
//         ok   cable_slot.corner[+X+Y]: corner_depth_ratio 2.667 <= 8 (max_depth_to_radius)
//         ok   cable_slot.corner[+X+Y]: wall_thickness 23.507 >= 1 (min_wall)
//
// The three lines are the three things a person holding a name wants next. A name arrives out of context —
// from a line of `cad check` output, from a `cad diff` — and the first line takes them back to the statement
// in the file that made it, the second says what geometry carries it, and the third lists the rules that
// looked at it, which is what references it today.
//
// Usage: `cad explain [--] FILE NAME`. A name like `cable_slot.corner[+X+Y]` needs quoting in most shells.
//
// What it absorbed — the faces a boolean merged into this one — needs the history records the kernel does
// not keep yet, so a later task adds that line.
//
// Why "no face named" is an error here while `cad names` prints a row with "(unknown)": `cad names` lists
// every name, and one it cannot place is still worth showing; here the person asked about a single name, so
// a typo has to say so rather than return an empty answer that reads like a face with nothing known about
// it.
//
// The checks run with the part's own rules only — run_checks with no project rule file — because the answer
// explains this file. When a rule the file gives is rejected, no results exist to list and the line points at
// `cad check`, which prints the place in the file that caused it.
//
// The statuses and error lines are cad build's: status 0 with the text, or status 1 with the one line a
// parse, a non-part file or a failed build produces, in the name:line:column: error: message form an editor
// or a CI log links to a place in the file.
//
// Cost: one build_part over the file (dominant) plus one run_checks. Thread safety: every function reads its
// arguments and allocates only what it returns, so concurrent calls on shared read-only inputs are safe.
//
// Only <cstddef>, <optional>, <span>, <string>, <string_view>, <vector>, cad/check/report.hpp,
// cad/check/run_checks.hpp, cad/cli/build_errors.hpp, cad/cli/build_run.hpp, cad/cli/check_cmd.hpp,
// cad/cli/names_cmd.hpp, cad/model/build.hpp and cad/topo/body.hpp.
#pragma once

#include <cstddef>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/check/report.hpp"
#include "cad/check/run_checks.hpp"
#include "cad/cli/build_errors.hpp"
#include "cad/cli/build_run.hpp"
#include "cad/cli/check_cmd.hpp"
#include "cad/cli/names_cmd.hpp"
#include "cad/model/build.hpp"
#include "cad/topo/body.hpp"

namespace cad::cli {

// The operands of `cad explain`: the part file and the face name.
struct ExplainOptions {
  std::string file;
  std::string name;
};

// The arguments after `explain`, which is `cad explain [--] FILE NAME`.
// In: args, the arguments after the command word, in order; error, left unchanged on success.
// Out: {operand 0, operand 1}, or std::nullopt with error set (no newline) when an argument is an
// unknown option or the number of operands is not 2. A "--" makes every later argument an operand and is
// not one itself; any other argument starting with '-' (including "-" alone) before that is the error
// "unknown option '<arg>'"; any other argument is an operand. Reads args only. O(args).
inline std::optional<ExplainOptions> parse_explain_args(std::span<const std::string_view> args,
                                                        std::string& error) {
  bool files_only = false;
  std::vector<std::string_view> operands;
  for (const std::string_view arg : args) {
    if (!files_only && arg == "--") {
      files_only = true;
      continue;
    }
    if (!files_only && !arg.empty() && arg.front() == '-') {
      error = "unknown option '" + std::string(arg) + "'";
      return std::nullopt;
    }
    operands.push_back(arg);
  }
  if (operands.size() != 2) {
    error = "expected a file and a name";
    return std::nullopt;
  }
  return ExplainOptions{std::string(operands[0]), std::string(operands[1])};
}

// What face lies on, as one line of text: "plane" for a plane face, "cylinder, radius " +
// number_text(the cylinder's radius) for a cylinder face, "other" for every other kind (none, cone,
// sphere, torus). The radius is in the body's length unit, in the same characters `cad check` prints
// numbers in.
// In: body, the built part's body; face, an index into body.faces whose surface.index is a valid index
// into the array of its kind. Reads both only. O(1).
inline std::string surface_text(const cad::topo::Body& body, std::size_t face) {
  const cad::topo::SurfaceRef& s = body.faces[face].surface;
  if (s.kind == cad::topo::SurfaceKind::plane)
    return "plane";
  if (s.kind == cad::topo::SurfaceKind::cylinder) {
    const double radius = body.cylinders[static_cast<std::size_t>(s.index)].radius;
    return "cylinder, radius " + cad::check::number_text(radius);
  }
  return "other";
}

// The face a name names: the lowest index i with body.faces[i].alive and names[i] == name, so the first
// face wins when a dead and a live face share a name and a dead face is never returned.
// In: body, the built part's body; names, the built part's face names (names[f] is the name of face f);
// name, the name asked about, compared exactly.
// Out: the index, or names.size() when no face carries it. The scan stops at the shorter of names and
// body.faces. Reads its arguments only. O(faces).
inline std::size_t find_face(const cad::topo::Body& body, std::span<const std::string> names,
                             std::string_view name) {
  const std::size_t n = names.size() < body.faces.size() ? names.size() : body.faces.size();
  for (std::size_t i = 0; i < n; ++i) {
    if (body.faces[i].alive && names[i] == name)
      return i;
  }
  return names.size();
}

// A row's place as `cad explain` prints it: row.origin, then " (line " + std::to_string(row.line) + ")"
// when row.line > 0, so an "(unknown)" origin with line 0 stays the single word. O(length).
inline std::string origin_text(const NameRow& row) {
  std::string out = row.origin;
  if (row.line > 0)
    out += " (line " + std::to_string(row.line) + ")";
  return out;
}

// The check results that name the face: result_line of each result whose entities contain name, in the
// order the run produced them — once per result, however many times name is listed in it. Empty when no
// result names it.
// In: results, one run's results; name, compared exactly. Reads its arguments only.
// O(results · entities · characters).
inline std::vector<std::string> check_lines(std::span<const cad::check::CheckResult> results,
                                            std::string_view name) {
  std::vector<std::string> out;
  for (const cad::check::CheckResult& r : results) {
    for (const std::string& e : r.entities) {
      if (e == name) {
        out.push_back(cad::check::result_line(r));
        break;
      }
    }
  }
  return out;
}

// What `cad explain` prints: status 0 with the text in out, or status 1 with one line in err.
struct ExplainRun {
  int status = 0;
  std::string out;
  std::string err;
};

// Runs `cad explain` on one part file's text: the steps the file header gives.
// In: source, the part file's text; file, how the messages refer to it (the path as the user typed it, or
//   "<stdin>"), copied into the messages verbatim; name, the face name asked about, compared exactly.
// Out, in order, the first failure of each step ending the call with status 1, its line in err and out
//   empty:
//   1. detail::parse_text fails on source: that parse error line;
//   2. the root statement's keyword is not "part": file:line:column: error: not a part: cad explain
//      explains the faces of `part` files (the root's own line and column);
//   3. build_part(tree, tree.root, kBuildTolerance) fails: build_error_line (T-144), the place and message
//      of the step that failed;
//   4. no live face is named `name`: file: error: no face named '<name>'.
// Success: status 0 with out = the name's line, the "  created by: " line of name_rows' row for the face,
// and the "  surface: " line of surface_text, then the checks of run_checks on the built state with no
// project rule file: "  checks: not run (cad check <file> says why)" when a rule the file gives was
// rejected, else "  checks: " with the count of the check_lines that name it and each of those lines
// indented two more spaces. err is then empty.
// Cost: the file header's. Reads source, file and name only, so concurrent calls are safe.
inline ExplainRun run_explain(std::string_view source, std::string_view file,
                              std::string_view name) {
  ExplainRun run;

  // 1. lex and parse.
  cad::lang::SyntaxTree tree;
  if (!detail::parse_text(source, file, tree, run.err)) {
    run.status = 1;
    return run;
  }

  // 2. the file must describe a part.
  const cad::lang::Statement& root = tree.statements[static_cast<std::size_t>(tree.root)];
  if (root.keyword != "part") {
    run.status = 1;
    run.err = std::string(file) + ":" + std::to_string(root.line) + ":" +
              std::to_string(root.column) +
              ": error: not a part: cad explain explains the faces of `part` files\n";
    return run;
  }

  // 3. build.
  const cad::model::BuildResult b = cad::model::build_part(tree, tree.root, kBuildTolerance);
  if (b.error != cad::model::BuildError::none) {
    run.status = 1;
    run.err = build_error_line(tree, b, file);
    return run;
  }

  // 4. the face the name names.
  const std::span<const std::string> names(b.state.names);
  const std::size_t face = find_face(b.state.body, names, name);
  if (face == names.size()) {
    run.status = 1;
    run.err = std::string(file) + ": error: no face named '" + std::string(name) + "'\n";
    return run;
  }

  // 5. the creating statement, the surface, the checks that name it.
  const std::vector<std::string> one{b.state.names[face]};
  const NameRow row = name_rows(tree, one)[0];
  run.out = std::string(name) + "\n";
  run.out += "  created by: " + origin_text(row) + "\n";
  run.out += "  surface: " + surface_text(b.state.body, face) + "\n";
  const cad::check::ChecksRun c = cad::check::run_checks(tree, b.state, nullptr);
  if (!c.rules_ok) {
    run.out += "  checks: not run (cad check " + std::string(file) + " says why)\n";
  } else {
    const std::vector<std::string> lines = check_lines(c.results, name);
    run.out += "  checks: " + std::to_string(lines.size()) + "\n";
    for (const std::string& line : lines)
      run.out += "    " + line + "\n";
  }
  run.status = 0;
  return run;
}

}  // namespace cad::cli
