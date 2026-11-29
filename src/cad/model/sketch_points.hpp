// sketch_points.hpp — collect_sketch_points(): the `point`, `line` and `arc` statements of one block
// of a parsed sketch op (SPEC §4.2, D-050, D-051, D-055, docs/algorithms/sketch.md). The block's
// constraints are read by another function; nothing here solves anything.
//
// A sketch names points with a drawn position, joins some pairs of them with lines and arcs, and
// constrains the result:
//
//     op sketch "outline" {
//       point a(0, 0)
//       point b(38, 1)
//       line a b          # e1
//       fix a
//       horizontal e1
//     }
//     -> points: a at (0, 0) mm, b at (38, 1) mm; lines: {0, 1}
//
// The three forms this reads are `point <name>(<u>, <v>)`, `line <name> <name>` and
// `arc <from> <to> <center>`, none with a value or a block, and the k-th line or arc is the element
// the file calls e<k + 1>: an arc is an element like a line and shares that numbering whatever mix of
// the two the block holds (D-055, SPEC §4.2.1). Why a point is written as a call: D-051 makes a name
// followed by `(` a call in this grammar with or without a space, so `point a(0, 0)` is one argument —
// the Call a(0, 0) whose callee is the Name a — and `cad fmt` prints it that way. A statement with one
// of these three keywords that is spelled otherwise is an error, not a statement to skip: a point
// nobody reads would look like a point that is there. Any other keyword is skipped, and a nested
// block is not searched.
//
// An arc goes into the same list as the lines with its flag set and the index of its center. Why the
// two ends come first, as for a line: code that only needs an element's ends reads p and q for both,
// and the center is last. The arc runs anticlockwise about the center from its first point to its
// second, so the three names say which of the two arcs is meant (`arc b a m` is the other one). The
// positions are not checked here beyond the names: they are only where the solver starts (D-050). The
// three points must be different — an arc from a point to itself would be a full circle or nothing,
// and an end on the center has no radius.
//
// Units: a coordinate is read like every other length. A plain number is in the file's unit, so it is
// multiplied by `file_factor`; a number that carries a unit is already millimetres and `file_factor`
// is not applied again (as_length). The result is always millimetres. The drawn position is only
// where the solver starts (D-050), so a coordinate may be negative or zero; it must be finite.
//
// What is refused, and why. A point named like a line (is_line_name) is refused because
// `horizontal e1` must mean one thing. A second point with a name already used is refused because
// lines and constraints name points. A line may only use a point written above it: one pass in file
// order reports the first problem in file order (D-004), and a line naming a point written below it
// would be an error either way. A line from a point to itself is refused: it relates a point to
// itself, which constrains nothing. The same line written twice is not refused here — the profile
// check (a later task) refuses a point used by more than two lines, by name.
//
// What is NOT done here. The constraints are not read; the sketch is not solved, so a point keeps its
// drawn position; and nothing checks that the lines form a closed loop — that is the profile check.
// A point that no line uses is kept.
//
// The order of the checks is written above collect_sketch_points. The first failing statement stops
// the walk and gives exactly one error, with stmt the statement to fix and expr the expression at
// fault, and both lists empty rather than half a sketch a caller might use by accident.
//
// Cost: O(statements × points) — the block's statements walked once, each coordinate evaluated and
// each name compared with the names already collected; it allocates only the result. Reads the tree
// and `params` only, so it is safe to call concurrently on shared read-only inputs.
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/ast.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/eval.hpp"
#include "cad/model/units.hpp"

namespace cad::model {

// One `point` statement: the name as written and where it was drawn.
struct SketchPoint {
  std::string name;                    // as written
  std::array<double, 2> mm{0.0, 0.0};  // the drawn position (u, v) in millimetres
  cad::lang::StmtId stmt = 0;          // its `point` statement
};

// One `line` or `arc` statement: the two points it joins, by index into the points in file order.
struct SketchLine {
  std::size_t p = 0;          // index into points: the first point written
  std::size_t q = 0;          // the second
  cad::lang::StmtId stmt = 0; // its `line` or `arc` statement
  bool arc = false;           // true for an `arc` statement: an arc from p to q, anticlockwise about c
  std::size_t c = 0;          // arc only: index into points of the center; 0 and unused for a line
};
// lines[k] is the line or arc named e<k + 1>: the first is e1, and arcs share the lines' numbering
// and their order in the file (D-050, D-055).

// Why collect_sketch_points stopped. none on success.
enum class SketchPointsError : std::uint8_t {
  none,             // 0
  bad_form,         // 1  not `point <name>(<u>, <v>)` / not `line <name> <name>`
  reserved_name,    // 2  a point named like a line (expr = the name)
  duplicate_point,  // 3  a second point with a name (expr = the second's name)
  eval,             // 4  a coordinate did not evaluate (expr = it, eval = evaluate's result)
  not_length,       // 5  a coordinate is not a finite length (expr = it)
  unknown_point,    // 6  a line names no point written above it (expr = that name)
  same_point,       // 7  a line from a point to itself (expr = the second name)
};

// The result of collect_sketch_points. On success error == none, points and lines in file order,
// stmt 0, expr 0 and eval default. Otherwise error is set, points and lines are empty, and stmt and
// expr say what to fix; for error == eval, eval is what evaluate returned.
struct SketchPointsResult {
  SketchPointsError error = SketchPointsError::none;
  std::vector<SketchPoint> points;  // in file order; empty on error
  std::vector<SketchLine> lines;    // lines and arcs, in file order; empty on error
  cad::lang::StmtId stmt = 0;       // the statement at fault; 0 when error is none
  cad::lang::ExprId expr = 0;       // the expression at fault, see the steps; 0 when none
  EvalResult eval{};                // evaluate's result for error == eval; default otherwise
};

// True for `e` followed by one or more digits 0-9 and nothing else: "e1", "e12", "e007".
// False for "", "e", "a1", "e1a", "E1", "edge".
inline bool is_line_name(std::string_view name) noexcept {
  if (name.size() < 2 || name.front() != 'e') return false;
  for (std::size_t i = 1; i < name.size(); ++i) {
    if (name[i] < '0' || name[i] > '9') return false;
  }
  return true;
}

// The `point`, `line` and `arc` statements of block `block` (a statement id of `tree`; normally the
// block of an `op sketch` statement), with `params` the parameters visible to a coordinate and
// `file_factor` the factor of the file's units statement (see as_length). For each id of
// tree.statements[block].body, in order (direct children only), with s = tree.statements[same id]:
// a statement whose keyword is none of exactly "point", exactly "line" or exactly "arc" is skipped.
// keyword "point":
//   1. bad_form with expr 0 unless s has exactly one argument, no value and no block.
//   2. With c = tree.exprs[s.args[0]]: bad_form with expr = s.args[0] unless c is a call with exactly
//      two arguments (children = {callee, arg0, arg1}), every entry of c.arg_names empty (a named
//      argument is not one), and its callee tree.exprs[c.children[0]] a Name.
//   3. With name the callee's text: reserved_name with expr = c.children[0] if is_line_name(name).
//   4. duplicate_point with expr = c.children[0] if a point already read has that name.
//   5. For the first coordinate e = c.children[1] and then the second e = c.children[2] — the first
//      done completely before the second is looked at — with r = evaluate(tree.exprs, e, params) and
//      len = as_length(r.q, file_factor): eval with expr = e and eval = r when r is an error;
//      not_length with expr = e when len is an error or len.mm is not finite.
//   6. append SketchPoint{name, {u, v}, id}.
// keyword "line":
//   1. bad_form with expr 0 unless s has exactly two arguments, no value and no block.
//   2. For the first argument and then the second, with a = tree.exprs[s.args[k]]: bad_form with
//      expr = s.args[k] unless a is a Name, and unknown_point with expr = s.args[k] when no point
//      already read has a.name == a.text. The first argument is done completely before the second is
//      looked at.
//   3. same_point with expr = s.args[1] if both arguments are the same point.
//   4. append SketchLine{p, q, id}.
// keyword "arc":
//   1. bad_form with expr 0 unless s has exactly three arguments, no value and no block.
//   2. For k = 0, 1, 2 in order, with a = tree.exprs[s.args[k]]: bad_form with expr = s.args[k]
//      unless a is a Name, and unknown_point with expr = s.args[k] when no point already read has
//      that name. Each argument is done completely before the next is looked at.
//   3. same_point with expr = s.args[1] if the second point is the first; then same_point with
//      expr = s.args[2] if the third point is the first or the second.
//   4. append SketchLine{from, to, id, true, center}: p the first point, q the second, c the third.
// The first failure stops the walk: error, stmt and expr are set, eval is evaluate's result for
// error == eval and the default otherwise, and points and lines are cleared, so a call gives one
// error and no sketch rather than half one. After a walk with no failure, error is none, stmt and
// expr are 0 and eval is default.
// Precondition: block < tree.statements.size(), and every id of that statement's body and of its
// expressions' children indexes the vector it names, as the parser guarantees. None of this is
// checked here.
// Cost: O(statements × points). Reads its inputs only.
inline SketchPointsResult collect_sketch_points(const cad::lang::SyntaxTree& tree,
                                                cad::lang::StmtId block,
                                                std::span<const Param> params, double file_factor) {
  SketchPointsResult out;
  const auto fail = [&](SketchPointsError e, cad::lang::StmtId id, cad::lang::ExprId x,
                        EvalResult eval_result = {}) {
    out.error = e;
    out.stmt = id;
    out.expr = x;
    out.eval = eval_result;
    out.points.clear();
    out.lines.clear();
    return out;
  };
  for (const cad::lang::StmtId id : tree.statements[block].body) {
    const cad::lang::Statement& s = tree.statements[id];
    if (s.keyword == "point") {
      // 1: one argument, no value, no block.
      if (s.args.size() != 1 || s.has_value || s.has_block) {
        return fail(SketchPointsError::bad_form, id, 0);
      }
      // 2: a positional call of a name with two arguments.
      const cad::lang::ExprId call_id = s.args[0];
      const cad::lang::Expr& c = tree.exprs[call_id];
      if (c.kind != cad::lang::ExprKind::Call || c.children.size() != 3) {
        return fail(SketchPointsError::bad_form, id, call_id);
      }
      for (const std::string& arg_name : c.arg_names) {
        if (!arg_name.empty()) return fail(SketchPointsError::bad_form, id, call_id);
      }
      const cad::lang::Expr& callee = tree.exprs[c.children[0]];
      if (callee.kind != cad::lang::ExprKind::Name) {
        return fail(SketchPointsError::bad_form, id, call_id);
      }
      // 3 and 4: the name is not one a line may have, and not one already used.
      const std::string name = callee.text;
      if (is_line_name(name)) return fail(SketchPointsError::reserved_name, id, c.children[0]);
      for (const SketchPoint& p : out.points) {
        if (p.name == name) return fail(SketchPointsError::duplicate_point, id, c.children[0]);
      }
      // 5: both coordinates, the first finished before the second is looked at.
      std::array<double, 2> coord{0.0, 0.0};
      for (std::size_t k = 0; k < coord.size(); ++k) {
        const cad::lang::ExprId e = c.children[k + 1];
        const EvalResult r = evaluate(tree.exprs, e, params);
        if (r.error != EvalError::none) return fail(SketchPointsError::eval, id, e, r);
        const LengthResult len = as_length(r.q, file_factor);
        if (len.error != LengthError::none || !std::isfinite(len.mm)) {
          return fail(SketchPointsError::not_length, id, e);
        }
        coord[k] = len.mm;
      }
      // 6: keep it.
      out.points.push_back(SketchPoint{name, coord, id});
      continue;
    }
    if (s.keyword != "line" && s.keyword != "arc") continue;
    if (s.keyword == "arc") {
      // 1: three arguments, no value, no block.
      if (s.args.size() != 3 || s.has_value || s.has_block) {
        return fail(SketchPointsError::bad_form, id, 0);
      }
      // 2: the two ends and the center, each resolved before the next is looked at.
      std::array<std::size_t, 3> aidx{0, 0, 0};
      for (std::size_t k = 0; k < aidx.size(); ++k) {
        const cad::lang::ExprId e = s.args[k];
        const cad::lang::Expr& arg = tree.exprs[e];
        if (arg.kind != cad::lang::ExprKind::Name) return fail(SketchPointsError::bad_form, id, e);
        bool found = false;
        for (std::size_t i = 0; i < out.points.size(); ++i) {
          if (out.points[i].name == arg.text) {
            aidx[k] = i;
            found = true;
            break;
          }
        }
        if (!found) return fail(SketchPointsError::unknown_point, id, e);
      }
      // 3: three different points.
      if (aidx[0] == aidx[1]) return fail(SketchPointsError::same_point, id, s.args[1]);
      if (aidx[2] == aidx[0] || aidx[2] == aidx[1]) {
        return fail(SketchPointsError::same_point, id, s.args[2]);
      }
      // 4: keep it.
      out.lines.push_back(SketchLine{aidx[0], aidx[1], id, true, aidx[2]});
      continue;
    }
    // 1: two arguments, no value, no block.
    if (s.args.size() != 2 || s.has_value || s.has_block) {
      return fail(SketchPointsError::bad_form, id, 0);
    }
    // 2: both endpoints, the first resolved before the second is looked at.
    std::array<std::size_t, 2> idx{0, 0};
    for (std::size_t k = 0; k < idx.size(); ++k) {
      const cad::lang::ExprId e = s.args[k];
      const cad::lang::Expr& a = tree.exprs[e];
      if (a.kind != cad::lang::ExprKind::Name) return fail(SketchPointsError::bad_form, id, e);
      bool found = false;
      for (std::size_t i = 0; i < out.points.size(); ++i) {
        if (out.points[i].name == a.text) {
          idx[k] = i;
          found = true;
          break;
        }
      }
      if (!found) return fail(SketchPointsError::unknown_point, id, e);
    }
    // 3: the two endpoints are different points.
    if (idx[0] == idx[1]) return fail(SketchPointsError::same_point, id, s.args[1]);
    // 4: keep it.
    out.lines.push_back(SketchLine{idx[0], idx[1], id});
  }
  return out;
}

}  // namespace cad::model
