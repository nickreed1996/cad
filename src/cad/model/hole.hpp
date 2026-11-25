// hole.hpp — reads one hole op's `type` statement and returns the drill diameter the op cuts: the
// diameter a `type drilled` hole is bored to, the tap drill a `type tapped "M5x0.8"` hole is cut
// with, or the finished diameter a `type reamed` hole is reamed to. SPEC §0 (the op form) and SPEC
// §4.1 (holes); the thread table is D-004's fixed data.
//
//     op hole "mount[1..4]" {
//       setup top
//       type tapped "M5x0.8"
//       depth 10
//     }
//
// The three kinds. A drilled hole's size is the op's own `diameter <length>` statement, read by
// op_length so it may be a number, an expression or a parameter, in the file's unit or in millimetres.
// A reamed hole is a drilled hole finished to size with a reamer: its `diameter` is that finished
// diameter, so the kind is an attribute of the hole the way a thread is, and its statement is read by
// the same steps as a drilled one (D-024). A tapped hole's size is its thread: the thread fixes the tap
// drill, so a `diameter` statement beside `type tapped` would be a second source for one number, and
// the two could disagree. That is extra_diameter rather than one of them winning: the file has to say
// which hole it wants. The thread itself is an attribute of the hole, not geometry — this reads only
// the drill diameter.
//
// The table. One row per thread, in the order below (coarse sizes first, each size's fine pitches
// after it): `name` "M<major>x<pitch>", `coarse_name` the shorthand "M<major>" when the row's pitch is
// that size's coarse pitch and "" for a fine pitch, `major` and `pitch` in millimetres, `tap_drill`
// the diameter in millimetres the op cuts. The sizes are the ISO 261 coarse and fine series; the tap
// drills are the usual ISO 2306 ones (major - pitch) rounded to a stock drill size, which is why
// M8x1.25 gives 6.8 and not the 6.75 the arithmetic alone gives. The
// rows are written out rather than computed (D-004): a fixed table gives the same numbers in every
// build, and a formula would have to reproduce that rounding rule to agree.
//
// Names are matched byte for byte — no trimming, no case folding, and "M10x1.0" is not "M10x1" — so a
// row either matches the string in the file or the op is rejected with unknown_thread, and which row a
// file names is never a matter of a locale or a spelling variant. The coarse shorthand works because
// the coarse rows carry their "M<major>" name: "M5" and "M5x0.8" find the same row. A shorthand is
// never ambiguous, because each size's coarse row comes before its fine rows and only coarse rows
// carry one, so the first row that matches a name is the row that name means.
//
// The order of checks is the order in read_hole_type below: the `type` statement itself (present, one
// of them, well formed), then its argument (a known kind), then what that kind needs (a diameter for
// drilled or reamed, none and a known thread for tapped). The first failure ends the call and is the
// only one reported, with the statement — and for a bad argument, the expression — to blame.
//
// Cost: O(statements in the op block) for the two find_arg calls, plus one evaluation for a drilled or
// reamed hole; find_thread is O(21) string comparisons. Reads its inputs only and allocates nothing,
// and the table is constant, so all three functions are safe to call concurrently on shared read-only
// trees.
// No tolerance: nothing here compares two doubles, and a length is checked where it is read, in
// op_length.
//
// Open problems: a reamed hole carries no fit (such as H7) and there is no reamer table, so its
// finished diameter is not checked against any table; the later hole kinds of SPEC §4.1 (counterbored,
// countersunk) have no reader; inch threads (UNF/UNC, the "1/4-20" form) are not in the table.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

#include "cad/lang/ast.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/eval.hpp"
#include "cad/model/op_args.hpp"
#include "cad/model/params.hpp"

namespace cad::model {

// One ISO metric thread: name "M<major>x<pitch>", coarse_name "M<major>" for the coarse pitch of that
// size ("" for a fine pitch), sizes in mm, tap_drill the usual tap drill (major - pitch rounded to a
// stock drill size).
struct ThreadSpec {
  std::string_view name;
  std::string_view coarse_name;
  double major = 0.0;
  double pitch = 0.0;
  double tap_drill = 0.0;
};

// The table, in this order and with exactly these values (D-004: a fixed table, not a formula).
inline constexpr std::array<ThreadSpec, 21> kMetricThreads{{
    {"M1.6x0.35", "M1.6", 1.6, 0.35, 1.25},
    {"M2x0.4", "M2", 2.0, 0.4, 1.6},
    {"M2.5x0.45", "M2.5", 2.5, 0.45, 2.05},
    {"M3x0.5", "M3", 3.0, 0.5, 2.5},
    {"M4x0.7", "M4", 4.0, 0.7, 3.3},
    {"M5x0.8", "M5", 5.0, 0.8, 4.2},
    {"M6x1", "M6", 6.0, 1.0, 5.0},
    {"M8x1.25", "M8", 8.0, 1.25, 6.8},
    {"M8x1", "", 8.0, 1.0, 7.0},
    {"M10x1.5", "M10", 10.0, 1.5, 8.5},
    {"M10x1.25", "", 10.0, 1.25, 8.75},
    {"M10x1", "", 10.0, 1.0, 9.0},
    {"M12x1.75", "M12", 12.0, 1.75, 10.2},
    {"M12x1.5", "", 12.0, 1.5, 10.5},
    {"M12x1.25", "", 12.0, 1.25, 10.75},
    {"M16x2", "M16", 16.0, 2.0, 14.0},
    {"M16x1.5", "", 16.0, 1.5, 14.5},
    {"M20x2.5", "M20", 20.0, 2.5, 17.5},
    {"M20x1.5", "", 20.0, 1.5, 18.5},
    {"M24x3", "M24", 24.0, 3.0, 21.0},
    {"M24x2", "", 24.0, 2.0, 22.0},
}};

// The first row whose name == text, or whose coarse_name is not empty and == text; nullptr if none.
// Exact bytes: no trimming, no case folding, "M10x1.0" is not "M10x1".
inline const ThreadSpec* find_thread(std::string_view text) noexcept {
  for (const ThreadSpec& t : kMetricThreads) {
    if (t.name == text) return &t;
    if (!t.coarse_name.empty() && t.coarse_name == text) return &t;
  }
  return nullptr;
}

// How the hole is made: drilled to a diameter the op gives, tapped to a thread, or reamed to a
// finished diameter the op gives.
enum class HoleKind : std::uint8_t { drilled, tapped, reamed };

// Why read_hole_type failed. none on success.
enum class HoleError : std::uint8_t {
  none,
  missing_type,   // no `type` statement among the op block's direct children (stmt = the op)
  duplicate_type, // a second one (stmt = the second)
  bad_type,       // not `type drilled`, `type reamed` or `type tapped <String>` (stmt = the type
                  // statement)
  unknown_type,   // the first argument is a Name other than drilled, tapped or reamed (expr = it)
  unknown_thread, // tapped with a string find_thread does not know (expr = the string)
  diameter,       // drilled or reamed: op_length(..., "diameter", ...) failed (diameter = its result)
  extra_diameter, // tapped with a `diameter` statement (stmt = the one find_arg reports)
};

// On success error == none, kind, drill_diameter in mm, thread (tapped only, else nullptr), stmt the
// type statement, expr 0, diameter op_length's result (drilled or reamed, else default). On failure
// kind drilled, drill_diameter 0.0, thread nullptr, stmt and expr as HoleError says (expr 0 where it
// names none) and diameter op_length's result for error == diameter (default otherwise).
struct HoleSpec {
  HoleError error = HoleError::none;
  HoleKind kind = HoleKind::drilled;
  double drill_diameter = 0.0;
  const ThreadSpec* thread = nullptr;
  cad::lang::StmtId stmt = 0;
  cad::lang::ExprId expr = 0;
  LengthArg diameter{};
};

// The hole op's `type` statement: which kind of hole it is and what diameter the op cuts, in
// millimetres. tree and op as for op_length (op and every id reachable from it index the tree's
// vectors; params and file_factor are passed straight to op_length, whose precondition on
// file_factor — file_units' factor — is its precondition here).
// Steps, the first failure ending the call:
//   1. a = find_arg(tree, op, "type"): missing_type or duplicate_type with stmt a.stmt.
//   2. s = tree.statements[a.stmt]; bad_type (stmt a.stmt) if s.has_value, s.has_block, s.args is
//      empty, or s.args[0] is not a Name.
//   3. Name "drilled" or "reamed": bad_type unless s.args.size() == 1. d = op_length(tree, op,
//      "diameter", params, file_factor); if d.error != none: diameter, with stmt d.stmt, expr d.expr
//      and diameter = d. Else kind drilled or reamed to match the name, drill_diameter d.mm, stmt
//      a.stmt, diameter d.
//   4. Name "tapped": bad_type unless s.args.size() == 2 and s.args[1] is a String. t =
//      find_thread(its text); unknown_thread (stmt a.stmt, expr s.args[1]) if nullptr. Then
//      x = find_arg(tree, op, "diameter"); extra_diameter (stmt x.stmt) unless x.error == missing.
//      Else kind tapped, thread t, drill_diameter t->tap_drill, stmt a.stmt.
//   5. Any other name: unknown_type (stmt a.stmt, expr s.args[0]).
// Cost: O(statements in the op block) plus one evaluation. Reads its inputs only.
inline HoleSpec read_hole_type(const cad::lang::SyntaxTree& tree, cad::lang::StmtId op,
                               std::span<const Param> params, double file_factor) {
  HoleSpec out;
  const ArgStmt a = find_arg(tree, op, "type");
  if (a.error == ArgError::duplicate) {
    out.error = HoleError::duplicate_type;
    out.stmt = a.stmt;
    return out;
  }
  if (a.error != ArgError::none) {
    out.error = HoleError::missing_type;
    out.stmt = a.stmt;
    return out;
  }
  const cad::lang::Statement& s = tree.statements[a.stmt];
  if (s.has_value || s.has_block || s.args.empty() ||
      tree.exprs[s.args[0]].kind != cad::lang::ExprKind::Name) {
    out.error = HoleError::bad_type;
    out.stmt = a.stmt;
    return out;
  }
  const std::string_view type_name = tree.exprs[s.args[0]].text;
  if (type_name == "drilled" || type_name == "reamed") {
    if (s.args.size() != 1) {
      out.error = HoleError::bad_type;
      out.stmt = a.stmt;
      return out;
    }
    const LengthArg d = op_length(tree, op, "diameter", params, file_factor);
    if (d.error != ArgError::none) {
      out.error = HoleError::diameter;
      out.stmt = d.stmt;
      out.expr = d.expr;
      out.diameter = d;
      return out;
    }
    out.kind = (type_name == "reamed") ? HoleKind::reamed : HoleKind::drilled;
    out.drill_diameter = d.mm;
    out.stmt = a.stmt;
    out.diameter = d;
    return out;
  }
  if (type_name == "tapped") {
    if (s.args.size() != 2 || tree.exprs[s.args[1]].kind != cad::lang::ExprKind::String) {
      out.error = HoleError::bad_type;
      out.stmt = a.stmt;
      return out;
    }
    const ThreadSpec* t = find_thread(tree.exprs[s.args[1]].text);
    if (t == nullptr) {
      out.error = HoleError::unknown_thread;
      out.stmt = a.stmt;
      out.expr = s.args[1];
      return out;
    }
    const ArgStmt x = find_arg(tree, op, "diameter");
    if (x.error != ArgError::missing) {
      out.error = HoleError::extra_diameter;
      out.stmt = x.stmt;
      return out;
    }
    out.kind = HoleKind::tapped;
    out.thread = t;
    out.drill_diameter = t->tap_drill;
    out.stmt = a.stmt;
    return out;
  }
  out.error = HoleError::unknown_type;
  out.stmt = a.stmt;
  out.expr = s.args[0];
  return out;
}

}  // namespace cad::model
