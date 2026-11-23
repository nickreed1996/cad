// pattern_points.hpp — read_points(): the `pattern points((u, v), ...)` statement of one op block.
// SPEC §4.4 lists four patterns — grid, circular, along_curve and an explicit list of points; this
// reads the last one. read_grid (cad/model/pattern.hpp) reads the first. Using it in the hole op is
// a later task.
//
// The statement, as it appears among an op block's direct children:
//
//     op hole "pin[1..3]" {
//       setup top
//       type drilled
//       diameter 4
//       depth 6
//       pattern points((12, 10), (40, 22), (71, 48))
//     }
//
// What the values mean: the instances' places, in millimetres, in the order the file writes them —
// instance k is the k-th point written, points[k - 1] being instance k (SPEC §3.4.1's documented
// index order for the `points` pattern). A coordinate may be zero or negative, because the plane's
// origin is wherever the setup puts it. Two points may be equal: two holes in one place are the op's
// to refuse, not the reader's.
//
// Why the points are positional and not named: a list of points is all there is to say, as for
// `polygon`; a name would add a word and nothing else.
//
// Why there is no limit on the number of points, though the other patterns check
// kMaxPatternInstances: the parser allows an expression of at most 4096 nodes, and a point takes
// three, so the list cannot reach the limit. A check that cannot fire is not written.
//
// Why instance k is the k-th point written: it is the only order the file shows, and inserting a
// point renumbers the ones after it just as visibly as it moves them in the file. `skip`
// (SPEC §3.4.2) leaves one out without renumbering.
//
// Why the checks stop at the first failure, and in this order: one error per call keeps one
// diagnostic per problem, and the order is the one a person reading the statement left to right
// reaches — the pattern, then the whole argument list (any name, then the count), then the points in
// order with each pair's first coordinate before its second. A failure leaves points empty, so a
// caller cannot use a point it did not check.
//
// The steps of the function are written above it. Cost: O(statements in the op block) for find_arg,
// plus two evaluations per point. Reads its inputs only, so it is safe to call concurrently on
// shared read-only trees. No tolerance: nothing here compares two doubles for equality.
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <span>
#include <utility>
#include <vector>

#include "cad/lang/ast.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/eval.hpp"
#include "cad/model/op_args.hpp"
#include "cad/model/pattern.hpp"
#include "cad/model/units.hpp"

namespace cad::model {

// On success error == none, points the instances' places in mm in the order written (at least
// 1; points[k - 1] is instance k), stmt the pattern statement, expr 0 and eval default. On
// failure points is empty, stmt is as PatternError says (the pattern statement from bad_form on),
// expr the node it names (0 for missing, duplicate and bad_form) and eval evaluate's result for
// error == eval.
struct PointsResult {
  PatternError error = PatternError::none;
  std::vector<std::array<double, 2>> points;
  cad::lang::StmtId stmt = 0;
  cad::lang::ExprId expr = 0;
  EvalResult eval{};
};

// The op's `pattern points((u, v), ...)` — the pattern statement of the op block `op`, its points as
// millimetres in the order written. With c the Call node: c.children[0] is the callee, c.children[i
// + 1] is argument i and c.arg_names[i] its name ("" for a positional argument); n is the number of
// arguments, c.children.size() - 1. Steps, the first failure ending the call:
//   1. a = find_arg(tree, op, "pattern"); missing or duplicate with a.stmt.
//   2. With s = tree.statements[a.stmt]: bad_form unless s.args.size() == 1, !s.has_value,
//      !s.has_block, the argument c is a Call and c's callee (children[0]) is a Name.
//   3. unknown_pattern (expr = c) unless the callee's text is "points".
//   4. The argument list before any point is looked at: bad_args (expr = c) if any argument has a
//      name (c.arg_names[i] is not empty); bad_args (expr = c) unless n >= 1.
//   5. For each argument i in order, v = c.children[i + 1]: not_pair (expr = v) unless v is a Tuple
//      with exactly 2 children (the kind is checked too — a sum or a one-argument call has 2 children
//      as well). Then its two children e in order, the first coordinate first:
//      r = evaluate(tree.exprs, e, params), error: eval with expr e and eval r;
//      l = as_length(r.q, file_factor), error: not_length with expr e;
//      not_finite (expr = e) unless std::isfinite(l.mm).
//      The points are collected in a local vector and moved into the result only when all of them
//      succeeded.
// A coordinate has no sign or positivity check: it may be zero or negative. Two equal points are read
// as written.
// Inputs: tree the parsed file and op the op block's statement id; params the parameters visible to
// the op's expressions, as evaluate takes them; file_factor is file_units' factor, the mm-per-unit of
// the file's units statement, applied to a value written without a unit.
// Precondition: op and every id reachable from it index the tree's vectors (the parser guarantees it);
// file_factor is file_units' factor. Not checked.
// Cost: O(statements in the op block) plus two evaluations per point — O(nodes in a coordinate *
// params.size()) each. Reads its inputs only, so it is safe to call concurrently on shared read-only
// trees; the only allocation is the result's own vector.
inline PointsResult read_points(const cad::lang::SyntaxTree& tree, cad::lang::StmtId op,
                                std::span<const Param> params, double file_factor) {
  PointsResult out;
  // 1. the pattern statement
  const ArgStmt a = find_arg(tree, op, "pattern");
  if (a.error != ArgError::none) {
    out.error = (a.error == ArgError::duplicate) ? PatternError::duplicate
                                                 : PatternError::missing;
    out.stmt = a.stmt;
    return out;
  }
  out.stmt = a.stmt;
  const cad::lang::Statement& s = tree.statements[a.stmt];
  // 2. `pattern <Call>` with a Name callee, and nothing else
  if (s.args.size() != 1 || s.has_value || s.has_block) {
    out.error = PatternError::bad_form;
    return out;
  }
  const cad::lang::Expr& c = tree.exprs[s.args[0]];
  if (c.kind != cad::lang::ExprKind::Call || c.children.empty() ||
      tree.exprs[c.children[0]].kind != cad::lang::ExprKind::Name) {
    out.error = PatternError::bad_form;
    return out;
  }
  // 3. only `points` here
  if (tree.exprs[c.children[0]].text != "points") {
    out.error = PatternError::unknown_pattern;
    out.expr = s.args[0];
    return out;
  }
  // 4. every argument positional, and at least one of them
  const std::size_t nargs = c.children.size() - 1;
  for (std::size_t i = 0; i < nargs; ++i) {
    const bool named = i < c.arg_names.size() && !c.arg_names[i].empty();
    if (named) {
      out.error = PatternError::bad_args;
      out.expr = s.args[0];
      return out;
    }
  }
  if (nargs < 1) {
    out.error = PatternError::bad_args;
    out.expr = s.args[0];
    return out;
  }
  // 5. the points in order, each coordinate in turn; a local vector so a failure leaves the result
  // empty
  std::vector<std::array<double, 2>> points;
  points.reserve(nargs);
  for (std::size_t i = 0; i < nargs; ++i) {
    const cad::lang::ExprId v = c.children[i + 1];
    const cad::lang::Expr& t = tree.exprs[v];
    if (t.kind != cad::lang::ExprKind::Tuple || t.children.size() != 2) {
      out.error = PatternError::not_pair;
      out.expr = v;
      return out;
    }
    std::array<double, 2> point{0.0, 0.0};
    for (std::size_t k = 0; k < 2; ++k) {
      const cad::lang::ExprId e = t.children[k];
      const EvalResult r = evaluate(tree.exprs, e, params);
      if (r.error != EvalError::none) {
        out.error = PatternError::eval;
        out.expr = e;
        out.eval = r;
        return out;
      }
      const LengthResult l = as_length(r.q, file_factor);
      if (l.error != LengthError::none) {
        out.error = PatternError::not_length;
        out.expr = e;
        return out;
      }
      if (!std::isfinite(l.mm)) {
        out.error = PatternError::not_finite;
        out.expr = e;
        return out;
      }
      point[k] = l.mm;
    }
    points.push_back(point);
  }
  out.points = std::move(points);
  return out;
}

}  // namespace cad::model
