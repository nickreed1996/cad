// rules.hpp — RuleSet and apply_rules(): the thresholds, the tool table, the drill table, the tap
// table and the machine envelope the manufacturing checks read (SPEC §5; docs/algorithms/checks.md),
// taken from the `tool`, `rule`, `drill`, `tap` and `envelope` statements of the part file syntax.
// First file of the check module (docs/architecture.md,
// rank 7: the built part, the part file and a rule set become the results that say which named entity
// passes or fails which rule).
//
// The phase 1 mill_3axis rules, their kind, their built-in default and what the rule requires — the
// table of the design note:
//   min_tool_diameter      length, 3mm  with no tool table, the smallest tool assumed (SPEC §5.2)
//   max_depth_to_radius    number, 8    a vertical internal corner's depth / its radius at most this
//   min_wall               length, 1mm  thinnest wall next to a cut face
//   min_floor              length, 1mm  thinnest material under a floor
//   max_drill_depth_ratio  number, 10   a drilled hole's depth / diameter at most this
//   max_tap_depth_ratio    number, 3    a tapped hole's depth / thread major diameter at most this
// Lengths are held in millimetres, the kernel's only length unit; a ratio is a plain number. Every
// threshold is finite and > 0: apply_rules refuses any other value, so a check downstream compares
// what it measures against a number a file actually asked for.
//
// Why the rules use the part file syntax: one parser reads them, `cad fmt` formats a rule file as it
// formats a part, and the diff works on them — a project's thresholds are then text a person reads and
// version-controls with the same tools as the part, and `rule min_wall = 1.5mm` means what the same
// statement inside a process block means. The statement forms:
//
//     tool "1/4in endmill" { diameter 6.35mm; reach 25mm }
//     rule min_wall = 1.5mm
//     drill 3.3mm
//     tap "M5x0.8"
//     envelope block(400, 300, 250)
//
// The drill table is the project's list of allowed drill diameters (SPEC §5.4: standard thread and
// drill sizes only), read from one `drill` statement per size. Why one statement per size instead of a
// list of them: the table then diffs and merges line by line like every other statement, and needs no
// list syntax (D-017). Why a size already in the table is dropped instead of added again: two levels
// that list the same drill — a project rule file and the part's process block both listing 6.35mm —
// must not make the table say it twice.
//
// The tap table is the threads the shop has taps for (SPEC §5.4: standard thread sizes only), read from
// one `tap` statement per thread. Why an entry is the full name of the row the string named and not the
// text written: the hole check compares an entry with the name of the thread a hole uses, and "M5" and
// "M5x0.8" must be one entry. Why a string that names no thread of the built-in table is an error
// instead of an entry: it could never match a hole, so the mistake would stay hidden (D-018).
//
// The machine envelope is the travel of the machine's three axes, read from one `envelope` statement
// that names the box a workpiece must fit in (D-029). Why the shape word is `block`, the same word the
// stock's shape uses: the envelope is that box, and its three values are read the way the stock's
// sizes are — a plain number in the file's unit, a parameter, an expression, or a number with a unit.
// Why the three stay in the order written: they are the travel along X, Y and Z, and Z is the spindle's
// travel, judged against a different extent of the stock than X and Y, so they are not interchangeable.
// Why a second `envelope` replaces the first instead of adding to it: a machine has one envelope, and a
// part that names its own machine overrides the project's. Why there is no built-in default: with no
// statement has_envelope stays false and nothing is checked — a machine's size is not something to
// guess.
//
// Why apply_rules takes the block and the rule set to add to, and not a whole configuration: rules are
// overridable per project and per part (SPEC §5.3), and the precedence — the built-in defaults, then a
// project rule file (`rules mill_3axis { ... }`), then the part's own process block — is that order of
// calls to this one function on one RuleSet. Each level is an ordinary block, so nothing here needs to
// know where a block came from.
//
// Why a tool with a name already in the table replaces it in place instead of being appended: a later
// `rule` simply overwrites its threshold, and a later tool overwrites its entry, so the table keeps the
// order it had. That order is what the corner check's tie-break reads when two tools of the same
// diameter both reach a depth (docs/algorithms/checks.md, check 1), so overriding one tool's reach must
// not move it in the table.
//
// Why a failure leaves the rule set unchanged: the statements of one block are one author's set of
// thresholds, and half of them applied is a configuration that file never asked for. The work happens
// on a copy that is copied back only after the last statement, so a caller that rejects a rule file
// still holds exactly what it passed in and can apply the next level from there.
//
// Cost: O(statements in the block) for the walk; a `tool` adds two op_length calls (one evaluation
// each, O(nodes * params.size())) and a scan of the tool table, a `rule` one evaluation, a `drill` one
// evaluation and a scan of the drill table, a `tap` a scan of the 21-row thread table and of the tap
// table; the copy of the rule set is O(tools + drills + taps). apply_rules
// reads the tree and the parameters and writes only its `rules` argument, so it is safe to call
// concurrently on shared read-only trees with one RuleSet each.
// Nothing here compares two doubles for equality: a value is accepted by `std::isfinite(v) &&
// v > 0.0`, written so a NaN fails it (AGENTS.md rule 4).
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "cad/lang/ast.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/eval.hpp"
#include "cad/model/hole.hpp"
#include "cad/model/op_args.hpp"
#include "cad/model/units.hpp"

namespace cad::check {

// One cutting tool. `name` is the text of the `tool` statement's String argument, compared exactly
// (case-sensitive) when a later level replaces an entry; `diameter` and `reach` are in millimetres,
// reach the usable length below the holder — the deepest this tool cuts.
struct Tool {
  std::string name;
  double diameter = 0.0;
  double reach = 0.0;
};

// The thresholds a check compares what it measured against, holding the built-in defaults of the
// table at the top of this file, plus the tool table (empty by default, which is what makes
// min_tool_diameter the tool the corner check assumes). Lengths in millimetres, ratios plain numbers.
// After apply_rules every field is finite and > 0; a default-constructed RuleSet is too. The envelope
// is the one exception: its three values are finite and > 0 only when has_envelope is true, and all
// three are 0 when it is false.
struct RuleSet {
  double min_tool_diameter = 3.0;
  double max_depth_to_radius = 8.0;
  double min_wall = 1.0;
  double min_floor = 1.0;
  double max_drill_depth_ratio = 10.0;
  double max_tap_depth_ratio = 3.0;
  std::vector<Tool> tools;
  std::vector<double> drills;   // the project drill table in mm, in the order written; empty:
                                // no table (the built-in sizes apply)
  std::vector<std::string> taps;  // the project tap table: full thread names ("M5x0.8") in the order
                                  // written; empty: no table (any thread the build knows is allowed)
  bool has_envelope = false;                      // an `envelope` statement was read
  std::array<double, 3> envelope{0.0, 0.0, 0.0};  // the machine's travel along X, Y, Z in mm
};

// Why apply_rules stopped. none on success.
enum class RuleError : std::uint8_t {
  none,
  bad_tool,      // not exactly `tool "<name>" { ... }` (stmt = the tool statement)
  tool_value,    // op_length of diameter or reach failed (arg = its error; stmt, expr = its stmt, expr)
  bad_rule,      // not exactly `rule <Name> = <value>` (stmt = the rule statement)
  unknown_rule,  // the Name is not one of the six rules (expr = the Name)
  eval,          // evaluate failed on the value (expr = the value)
  not_length,    // a length rule's value is not a length or plain number (expr = the value)
  not_number,    // a ratio rule's value is not a plain number (expr = the value)
  not_positive,  // the value (in mm for a length) is not finite and > 0 (expr = the value)
  bad_drill,     // not exactly `drill <value>` (stmt = the drill statement)
  bad_tap,       // not exactly `tap "<thread>"` (stmt = the tap statement)
  unknown_thread,  // the string names no thread of the built-in table (expr = the string)
  bad_envelope,    // not exactly `envelope block(x, y, z)` (stmt = the envelope statement)
};

// On failure: the error, op_length's error for tool_value, the statement and the expression it names
// (expr 0 where it names none). Default fields on success.
struct RuleResult {
  RuleError error = RuleError::none;
  cad::model::ArgError arg = cad::model::ArgError::none;
  cad::lang::StmtId stmt = 0;
  cad::lang::ExprId expr = 0;
};

// Apply the `tool`, `rule`, `drill`, `tap` and `envelope` statements among the direct children of
// `block` (a process block, or the root of a rule file) to `rules`, in order, on top of whatever
// `rules` already holds — the precedence of the file header is the caller applying defaults, a project
// file and then the part in that order.
// `params` are the parameters visible to a value (as evaluate takes them) and `file_factor` the factor
// of the file's units statement, so a plain number in a value is in that file's unit (as in op_length).
// Statements of nested blocks belong to their own block and are not looked at; any other keyword is
// skipped. On success error is none and rules holds the new values; on failure rules is exactly as it
// was and the result names the statement and expression to blame. The first failure ends the call, so
// only one problem is reported.
//
// For each child s (id `id`), in order:
//   keyword "tool": bad_tool unless s.args.size() == 1, args[0] is a String, !s.has_value and
//     s.has_block. d = op_length(tree, id, "diameter", params, file_factor), then
//     r = op_length(tree, id, "reach", ...): the first failure is tool_value, with arg, stmt and expr
//     from it (a keyword the block omits is op_length's missing, whose stmt is the tool and expr 0).
//     The tool {the String's text, d.mm, r.mm} replaces, in place, the first tool of the copy with the
//     same name; otherwise it is appended.
//   keyword "rule": bad_rule unless s.args.size() == 1, args[0] is a Name, s.has_value and
//     !s.has_block. The Name's text picks the field — min_tool_diameter, min_wall, min_floor as length
//     rules, max_depth_to_radius, max_drill_depth_ratio, max_tap_depth_ratio as ratio rules; any other
//     text is unknown_rule with expr = args[0]. e = evaluate(tree.exprs, s.value, params): eval unless
//     its error is none. A length rule takes v = as_length(e.q, file_factor).mm, its error not_length;
//     a ratio rule needs e.q.dim == Dim{0, 0} (not_number) and takes v = e.q.value. Then not_positive
//     unless std::isfinite(v) && v > 0.0, which a NaN and a zero or negative value both fail; on
//     success the field becomes v.
//   keyword "drill": bad_drill unless s.args.size() == 1, !s.has_value and !s.has_block.
//     e = evaluate(tree.exprs, s.args[0], params): eval unless its error is none. Then
//     l = as_length(e.q, file_factor): not_length unless its error is none, so a plain number is in the
//     file's unit, as for a length rule. not_positive unless std::isfinite(l.mm) && l.mm > 0.0. An
//     entry d of the copy's drills with std::fabs(d - l.mm) <= 1e-6 (kDrillTol of
//     cad/check/drill_sizes.hpp) means the size is already in the table and nothing is added; otherwise
//     l.mm is appended, so the table keeps the order the sizes were written in, not a sorted one.
//   keyword "tap": bad_tap unless s.args.size() == 1, args[0] is a String, !s.has_value and
//     !s.has_block. th = cad::model::find_thread(tree.exprs[s.args[0]].text): unknown_thread with
//     expr = args[0] when it is nullptr. An entry of the copy's taps equal to th->name means the thread
//     is already in the table and nothing is added; otherwise th->name is appended, so the table holds
//     the rows' full names in the order the statements were written — `tap "M5"` stores "M5x0.8". The
//     string is never evaluated, so parameters and the file's unit play no part.
//   keyword "envelope": bad_envelope unless s.args.size() == 1, !s.has_value and !s.has_block.
//     c = tree.exprs[s.args[0]]: bad_envelope unless c.kind is Call, c.children.size() == 4,
//     c.children[0] is a Name whose text is "block" (a Call's children are the callee first, then the
//     arguments), and no string of c.arg_names is non-empty (a named argument). For i = 0, 1, 2 in
//     order, with x = c.children[i + 1]: e = evaluate(tree.exprs, x, params): eval unless its error is
//     none; l = as_length(e.q, file_factor): not_length unless its error is none, so a plain number is
//     in the file's unit, as for a length rule; not_positive unless std::isfinite(l.mm) && l.mm > 0.0,
//     which a NaN and a zero or negative value both fail; then travel[i] = l.mm. Each value is judged
//     completely before the next one is looked at, so the first bad value is the one reported.
//     has_envelope becomes true and envelope becomes the three travels in millimetres in the order
//     written, not a sorted one — so a later `envelope` statement replaces an earlier one, in the
//     same block or at a later level.
//   any other keyword: skipped.
// Precondition (as in op_args.hpp): block and every id reachable from it index the tree's vectors, as
// the parser guarantees. Not checked.
// Cost and thread safety: see the file header.
inline RuleResult apply_rules(const cad::lang::SyntaxTree& tree, cad::lang::StmtId block,
                              std::span<const cad::model::Param> params, double file_factor,
                              RuleSet& rules) {
  RuleSet work = rules;
  for (const cad::lang::StmtId id : tree.statements[block].body) {
    const cad::lang::Statement& s = tree.statements[id];
    if (s.keyword == "tool") {
      // The name is the one String argument; the two lengths come from the block.
      if (s.args.size() != 1 || s.has_value || !s.has_block ||
          tree.exprs[s.args[0]].kind != cad::lang::ExprKind::String) {
        return RuleResult{RuleError::bad_tool, cad::model::ArgError::none, id, 0};
      }
      const cad::model::LengthArg d = cad::model::op_length(tree, id, "diameter", params, file_factor);
      if (d.error != cad::model::ArgError::none) {
        return RuleResult{RuleError::tool_value, d.error, d.stmt, d.expr};
      }
      const cad::model::LengthArg r = cad::model::op_length(tree, id, "reach", params, file_factor);
      if (r.error != cad::model::ArgError::none) {
        return RuleResult{RuleError::tool_value, r.error, r.stmt, r.expr};
      }
      Tool tool{tree.exprs[s.args[0]].text, d.mm, r.mm};
      bool replaced = false;
      for (Tool& t : work.tools) {
        if (t.name == tool.name) {
          t = std::move(tool);
          replaced = true;
          break;
        }
      }
      if (!replaced) work.tools.push_back(std::move(tool));
      continue;
    }
    if (s.keyword == "rule") {
      if (s.args.size() != 1 || !s.has_value || s.has_block ||
          tree.exprs[s.args[0]].kind != cad::lang::ExprKind::Name) {
        return RuleResult{RuleError::bad_rule, cad::model::ArgError::none, id, 0};
      }
      const std::string_view name = tree.exprs[s.args[0]].text;
      double* field = nullptr;
      bool length_rule = false;
      if (name == "min_tool_diameter") { field = &work.min_tool_diameter; length_rule = true; }
      else if (name == "min_wall") { field = &work.min_wall; length_rule = true; }
      else if (name == "min_floor") { field = &work.min_floor; length_rule = true; }
      else if (name == "max_depth_to_radius") field = &work.max_depth_to_radius;
      else if (name == "max_drill_depth_ratio") field = &work.max_drill_depth_ratio;
      else if (name == "max_tap_depth_ratio") field = &work.max_tap_depth_ratio;
      else return RuleResult{RuleError::unknown_rule, cad::model::ArgError::none, id, s.args[0]};
      const cad::model::EvalResult e = cad::model::evaluate(tree.exprs, s.value, params);
      if (e.error != cad::model::EvalError::none) {
        return RuleResult{RuleError::eval, cad::model::ArgError::none, id, s.value};
      }
      double v = 0.0;
      if (length_rule) {
        const cad::model::LengthResult l = cad::model::as_length(e.q, file_factor);
        if (l.error != cad::model::LengthError::none) {
          return RuleResult{RuleError::not_length, cad::model::ArgError::none, id, s.value};
        }
        v = l.mm;
      } else {
        if (!(e.q.dim == cad::model::Dim{0, 0})) {
          return RuleResult{RuleError::not_number, cad::model::ArgError::none, id, s.value};
        }
        v = e.q.value;
      }
      if (!(std::isfinite(v) && v > 0.0)) {
        return RuleResult{RuleError::not_positive, cad::model::ArgError::none, id, s.value};
      }
      *field = v;
      continue;
    }
    if (s.keyword == "drill") {
      // One size per statement; the value is a length like a length rule's, in the file's unit.
      if (s.args.size() != 1 || s.has_value || s.has_block) {
        return RuleResult{RuleError::bad_drill, cad::model::ArgError::none, id, 0};
      }
      const cad::model::EvalResult e = cad::model::evaluate(tree.exprs, s.args[0], params);
      if (e.error != cad::model::EvalError::none) {
        return RuleResult{RuleError::eval, cad::model::ArgError::none, id, s.args[0]};
      }
      const cad::model::LengthResult l = cad::model::as_length(e.q, file_factor);
      if (l.error != cad::model::LengthError::none) {
        return RuleResult{RuleError::not_length, cad::model::ArgError::none, id, s.args[0]};
      }
      if (!(std::isfinite(l.mm) && l.mm > 0.0)) {
        return RuleResult{RuleError::not_positive, cad::model::ArgError::none, id, s.args[0]};
      }
      bool held = false;
      for (const double d : work.drills) {
        // 1e-6 is kDrillTol of cad/check/drill_sizes.hpp, written as a literal so this header needs
        // no include: two entries that close are one size.
        if (std::fabs(d - l.mm) <= 1e-6) {
          held = true;
          break;
        }
      }
      if (!held) work.drills.push_back(l.mm);
      continue;
    }
    if (s.keyword == "tap") {
      // One thread per statement; the String names a row of the built-in thread table and is never
      // evaluated, so parameters and the file's unit play no part.
      if (s.args.size() != 1 || s.has_value || s.has_block ||
          tree.exprs[s.args[0]].kind != cad::lang::ExprKind::String) {
        return RuleResult{RuleError::bad_tap, cad::model::ArgError::none, id, 0};
      }
      const cad::model::ThreadSpec* th = cad::model::find_thread(tree.exprs[s.args[0]].text);
      if (th == nullptr) {
        return RuleResult{RuleError::unknown_thread, cad::model::ArgError::none, id, s.args[0]};
      }
      bool held = false;
      for (const std::string& t : work.taps) {
        if (t == th->name) {
          held = true;
          break;
        }
      }
      if (!held) work.taps.push_back(std::string(th->name));
      continue;
    }
    if (s.keyword == "envelope") {
      // The one argument is the call block(x, y, z); the three values are lengths like a length
      // rule's, in the file's unit, and each is judged completely before the next is looked at.
      if (s.args.size() != 1 || s.has_value || s.has_block) {
        return RuleResult{RuleError::bad_envelope, cad::model::ArgError::none, id, 0};
      }
      const cad::lang::Expr& c = tree.exprs[s.args[0]];
      if (c.kind != cad::lang::ExprKind::Call || c.children.size() != 4 ||
          tree.exprs[c.children[0]].kind != cad::lang::ExprKind::Name ||
          tree.exprs[c.children[0]].text != "block") {
        return RuleResult{RuleError::bad_envelope, cad::model::ArgError::none, id, 0};
      }
      for (const std::string& n : c.arg_names) {
        if (!n.empty()) {
          return RuleResult{RuleError::bad_envelope, cad::model::ArgError::none, id, 0};
        }
      }
      std::array<double, 3> travel{0.0, 0.0, 0.0};
      for (std::size_t i = 0; i < travel.size(); ++i) {
        const cad::lang::ExprId x = c.children[i + 1];
        const cad::model::EvalResult e = cad::model::evaluate(tree.exprs, x, params);
        if (e.error != cad::model::EvalError::none) {
          return RuleResult{RuleError::eval, cad::model::ArgError::none, id, x};
        }
        const cad::model::LengthResult l = cad::model::as_length(e.q, file_factor);
        if (l.error != cad::model::LengthError::none) {
          return RuleResult{RuleError::not_length, cad::model::ArgError::none, id, x};
        }
        if (!(std::isfinite(l.mm) && l.mm > 0.0)) {
          return RuleResult{RuleError::not_positive, cad::model::ArgError::none, id, x};
        }
        travel[i] = l.mm;
      }
      work.has_envelope = true;
      work.envelope = travel;
      continue;
    }
  }
  rules = work;
  return RuleResult{};
}

}  // namespace cad::check
