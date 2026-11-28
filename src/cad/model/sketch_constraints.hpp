// sketch_constraints.hpp — collect_sketch_constraints(): every statement of one sketch block that is
// not a point, a line or a rename, read as a constraint for the solver (SPEC §4.2, D-050, D-051,
// docs/algorithms/sketch.md). The points and lines themselves are read by collect_sketch_points.
//
// A sketch names points with a drawn position, joins some pairs of them with lines, and constrains
// the result:
//
//     op sketch "outline" {
//       point a(0, 0)
//       point b(38, 1)
//       line a b          # e1
//       fix a
//       horizontal e1
//       distance a b 40
//     }
//     -> fixed {p 0, a 0, b 0}; horizontal {p 0, q 1}; distance {p 0, q 1, a 40}
//
// The forms a constraint statement may take. `kind` is the ConstraintKind the statement becomes; a
// line is allowed in place of the two point names only where the table says yes:
//
//     keyword        kind         point names   one line instead?   then a length?
//     "fix"          fixed        1             no                  no
//     "coincident"   coincident   2             no                  no
//     "horizontal"   horizontal   2             yes                 no
//     "vertical"     vertical     2             yes                 no
//     "distance"     distance     2             yes                 yes
//
// "point", "line" and "was" are skipped; any other keyword is an error. A statement with one of the
// five keywords above that is spelled otherwise is an error too, never a statement to skip.
//
// Why each rule.
//   * An unknown statement is an error, not skipped: a constraint nobody applies would look applied.
//     `was` is the rename record `cad mv` writes into any op and is not a constraint.
//   * A line name stands for its two points in the line's own order, so `horizontal e1` and
//     `horizontal a b` are the same constraint when e1 is `line a b`.
//   * Where a point is needed a line's name is a wrong form, not an unknown point: a point cannot
//     have such a name (D-051), so the author meant the line.
//   * `fix` holds the point at its drawn position: that is the one use of the drawn coordinates
//     beyond being the solver's start.
//   * A distance must be > 0: zero is `coincident`, and the solver's formula divides by it.
//   * D-051: a length starting with a sign joins the name before it (`distance a b -3` is read by
//     the grammar as `distance a (b - 3)`); it arrives here as two arguments and is refused as
//     bad_form.
//   * The points and lines passed in are the ones used; the block's own `point` and `line`
//     statements are not read again.
//   * The same constraint twice is kept twice: the solver converges on redundant constraints.
//
// Units: a length is read like every other length — a plain number is in the file's unit and is
// multiplied by `file_factor`, a number that carries a unit is already millimetres (as_length) — and
// what reaches the constraint is millimetres.
//
// What is NOT done here. The `point` and `line` statements are not read (collect_sketch_points);
// the sketch is not solved, so nothing checks that the constraints can all hold or that the points
// and lines they name are enough to place; and a nested block is not searched.
//
// The first failing statement stops the walk: one error, with stmt the statement to fix and expr the
// expression at fault, and both result vectors empty rather than half a constraint list a caller
// might use by accident (D-004).
//
// Cost: O(statements × points) — the block's statements walked once, each point name compared with
// the names passed in, each length evaluated once; it allocates only the result. Reads the tree, the
// points, the lines and `params`, so it is safe to call concurrently on shared read-only inputs.
#pragma once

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
#include "cad/model/sketch_points.hpp"
#include "cad/model/units.hpp"
#include "cad/sketch/constraints.hpp"

namespace cad::model {

// Why collect_sketch_constraints stopped. none on success.
enum class SketchConstraintsError : std::uint8_t {
  none,              // 0
  unknown_statement, // 1  the keyword is not a statement of a sketch (expr 0)
  bad_form,          // 2  wrong arguments for the keyword (expr: see the steps)
  unknown_point,     // 3  no point has that name (expr = the name)
  unknown_line,      // 4  no line has that name (expr = the name)
  same_point,        // 5  the same point twice (expr = the second name)
  eval,              // 6  the length did not evaluate (expr = it, eval = evaluate's result)
  not_length,        // 7  the length is not a length (expr = it)
  not_positive,      // 8  the length in mm is not finite and > 0 (expr = it)
};

// The result of collect_sketch_constraints. On success error == none, constraints and stmts hold one
// entry per constraint statement in file order, stmt 0, expr 0 and eval default. Otherwise error is
// set, both vectors are empty, and stmt and expr say what to fix; for error == eval, eval is what
// evaluate returned.
struct SketchConstraintsResult {
  SketchConstraintsError error = SketchConstraintsError::none;
  std::vector<cad::sketch::Constraint> constraints;  // in file order; empty on error
  std::vector<cad::lang::StmtId> stmts;              // stmts[i] is the statement of constraints[i]
  cad::lang::StmtId stmt = 0;                        // the statement at fault; 0 when none
  cad::lang::ExprId expr = 0;                        // the expression at fault; 0 when none
  EvalResult eval{};                                 // for error == eval; default otherwise
};

// The 0-based index of the line that `name` stands for among line_count lines ("e1" -> 0), or
// line_count itself when there is no such line. A name is_line_name does not accept, a number that
// is 0 ("e0", "e00"), and a number greater than line_count all give line_count; leading zeros are
// ignored, so "e03" is line 3. The number is compared with line_count while it is read, so a very
// long number cannot overflow.
inline std::size_t sketch_line_index(std::string_view name, std::size_t line_count) noexcept {
  if (!is_line_name(name)) return line_count;
  std::size_t v = 0;
  for (std::size_t i = 1; i < name.size(); ++i) {
    v = v * 10u + static_cast<std::size_t>(name[i] - '0');
    if (v > line_count) return line_count;
  }
  if (v == 0) return line_count;
  return v - 1;
}

// The constraints of block `block` (a statement id of `tree`; normally the block of an `op sketch`
// statement), with `points` and `lines` the points and lines of that block as collect_sketch_points
// returns them, `params` the parameters visible to a length and `file_factor` the factor of the
// file's units statement (see as_length). For each id of tree.statements[block].body, in order, with
// s = tree.statements[same id] (direct children only):
//   1. The keyword. "point", "line" and "was" are skipped. Otherwise the keyword decides the kind and
//      how many point names it takes, with a line allowed in place of two names for horizontal,
//      vertical and distance, and a trailing length for distance only (see the table in the file
//      header); any other keyword: unknown_statement with expr 0.
//   2. bad_form with expr 0 if s has a value or a block.
//   3. The number of arguments decides the form. With extra = 1 for distance, else 0:
//        s.args.size() == (point names) + extra: the POINT form;
//        else, if a line is allowed and s.args.size() == 1 + extra: the LINE form;
//        else bad_form with expr 0.
//   4. POINT form. For each point name in order (k = 0, then 1), with a = tree.exprs[s.args[k]]:
//      bad_form with expr = s.args[k] unless a is a Name and NOT is_line_name(a.text), then the index
//      of the FIRST points[i] whose name equals a.text, or unknown_point with expr = s.args[k]. The
//      first name is resolved completely before the second is looked at. Two names that give the same
//      index: same_point with expr = s.args[1]. p = the first index, q = the second.
//   5. LINE form. With a = tree.exprs[s.args[0]]: bad_form with expr = s.args[0] unless a is a Name
//      and is_line_name(a.text); with i = sketch_line_index(a.text, lines.size()), unknown_line with
//      expr = s.args[0] when i == lines.size(). p = lines[i].p, q = lines[i].q.
//   6. The constraint: the kind, p and q from step 4 or 5, a = 0, b = 0. For fixed: q = 0,
//      a = points[p].mm[0], b = points[p].mm[1] — the point stays where it was drawn.
//   7. The length (distance only), e = the last argument, in millimetres: eval with expr = e and
//      eval = r when r = evaluate(tree.exprs, e, params) is an error; not_length with expr = e when
//      as_length(r.q, file_factor) is an error; not_positive with expr = e when its mm is not finite
//      or not > 0. Then a = that length.
//   8. Append the constraint and the statement id.
// The first failure stops the walk and returns that error with stmt the id of the statement being
// read, expr as said above, and both vectors empty. After a walk with no failure error is none,
// stmt and expr are 0 and eval is default.
// Precondition: block < tree.statements.size(), and every lines[i].p and lines[i].q is an index into
// points. Neither is checked here.
// Cost: O(statements × points). Reads its inputs only.
inline SketchConstraintsResult collect_sketch_constraints(
    const cad::lang::SyntaxTree& tree, cad::lang::StmtId block, std::span<const SketchPoint> points,
    std::span<const SketchLine> lines, std::span<const Param> params, double file_factor) {
  SketchConstraintsResult out;
  // A failure returns a fresh result: error, stmt, expr and eval set, both vectors empty.
  const auto fail = [&](SketchConstraintsError e, cad::lang::StmtId id, cad::lang::ExprId x,
                        EvalResult eval_result = {}) {
    return SketchConstraintsResult{e, {}, {}, id, x, eval_result};
  };
  for (const cad::lang::StmtId id : tree.statements[block].body) {
    const cad::lang::Statement& s = tree.statements[id];
    if (s.keyword == "point" || s.keyword == "line" || s.keyword == "was") continue;
    // 1: the keyword decides the kind, how many point names, and whether a line or a length fits.
    cad::sketch::ConstraintKind kind = cad::sketch::ConstraintKind::fixed;
    std::size_t names = 0;
    bool line_form_allowed = false;
    bool wants_length = false;
    if (s.keyword == "fix") {
      kind = cad::sketch::ConstraintKind::fixed;
      names = 1;
    } else if (s.keyword == "coincident") {
      kind = cad::sketch::ConstraintKind::coincident;
      names = 2;
    } else if (s.keyword == "horizontal") {
      kind = cad::sketch::ConstraintKind::horizontal;
      names = 2;
      line_form_allowed = true;
    } else if (s.keyword == "vertical") {
      kind = cad::sketch::ConstraintKind::vertical;
      names = 2;
      line_form_allowed = true;
    } else if (s.keyword == "distance") {
      kind = cad::sketch::ConstraintKind::distance;
      names = 2;
      line_form_allowed = true;
      wants_length = true;
    } else {
      return fail(SketchConstraintsError::unknown_statement, id, 0);
    }
    // 2 and 3: no value, no block, and one of the two argument counts.
    if (s.has_value || s.has_block) return fail(SketchConstraintsError::bad_form, id, 0);
    const std::size_t extra = wants_length ? 1u : 0u;
    const bool point_form = (s.args.size() == names + extra);
    const bool one_line_form = (!point_form && line_form_allowed && s.args.size() == 1u + extra);
    if (!point_form && !one_line_form) return fail(SketchConstraintsError::bad_form, id, 0);
    cad::sketch::Constraint c{};
    c.kind = kind;
    std::size_t first = 0;
    std::size_t second = 0;
    if (point_form) {
      // 4: both names, the first resolved before the second is looked at.
      for (std::size_t k = 0; k < names; ++k) {
        const cad::lang::ExprId e = s.args[k];
        const cad::lang::Expr& a = tree.exprs[e];
        if (a.kind != cad::lang::ExprKind::Name || is_line_name(a.text)) {
          return fail(SketchConstraintsError::bad_form, id, e);
        }
        std::size_t found = points.size();
        for (std::size_t i = 0; i < points.size(); ++i) {
          if (points[i].name == a.text) {
            found = i;
            break;
          }
        }
        if (found == points.size()) return fail(SketchConstraintsError::unknown_point, id, e);
        if (k == 0) {
          first = found;
        } else {
          second = found;
        }
      }
      if (names == 2 && first == second) {
        return fail(SketchConstraintsError::same_point, id, s.args[1]);
      }
      c.p = static_cast<std::uint32_t>(first);
      c.q = static_cast<std::uint32_t>(second);
    } else {
      // 5: the line's two points, in the line's own order.
      const cad::lang::ExprId e = s.args[0];
      const cad::lang::Expr& a = tree.exprs[e];
      if (a.kind != cad::lang::ExprKind::Name || !is_line_name(a.text)) {
        return fail(SketchConstraintsError::bad_form, id, e);
      }
      const std::size_t i = sketch_line_index(a.text, lines.size());
      if (i == lines.size()) return fail(SketchConstraintsError::unknown_line, id, e);
      first = lines[i].p;
      c.p = static_cast<std::uint32_t>(lines[i].p);
      c.q = static_cast<std::uint32_t>(lines[i].q);
    }
    // 6: fixed holds the point at the position it was drawn.
    if (kind == cad::sketch::ConstraintKind::fixed) {
      c.q = 0;
      c.a = points[first].mm[0];
      c.b = points[first].mm[1];
    }
    // 7: the length of a distance, in millimetres.
    if (wants_length) {
      const cad::lang::ExprId e = s.args.back();
      const EvalResult r = evaluate(tree.exprs, e, params);
      if (r.error != EvalError::none) return fail(SketchConstraintsError::eval, id, e, r);
      const LengthResult len = as_length(r.q, file_factor);
      if (len.error != LengthError::none) return fail(SketchConstraintsError::not_length, id, e);
      if (!std::isfinite(len.mm) || !(len.mm > 0.0)) {
        return fail(SketchConstraintsError::not_positive, id, e);
      }
      c.a = len.mm;
    }
    // 8: keep it.
    out.constraints.push_back(c);
    out.stmts.push_back(id);
  }
  return out;
}

}  // namespace cad::model
