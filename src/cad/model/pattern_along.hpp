// pattern_along.hpp — read_along_curve(): the `pattern along_curve(sketch(<name>), count: n)`
// statement of one op block. SPEC §4.4 lists four patterns — grid, circular, along_curve and an
// explicit list of points; read_grid reads the first and read_points the last. D-057 is the along-curve
// one, and using it in the hole op is a later task.
//
// The statement, as it appears among an op block's direct children. Its curve is a sketch named the
// way `profile sketch(<name>)` names one — the op sketch that find_op_sketch looks up:
//
//     op hole "pin[1..5]" {
//       setup top
//       type drilled
//       diameter 4
//       depth 6
//       pattern along_curve(sketch(path), count: 5)
//     }
//
// What the values mean: the instances' places, in millimetres, in instance order — points[k - 1] is
// instance k. They are the sketch's own coordinates, the op's profile axes of D-012, exactly as
// `pattern points` gives them; the hole op uses them the same way. The sketch is solved with the
// build's numbers first, so the path is the solved one and not the drawn one.
//
// The spacing rule (D-057): instance 1 sits at the path's first point and, on an open chain, the last
// instance at its last; the places are equally spaced by length, L / (count - 1) apart along an open
// chain and L / count around a closed loop, L being the path's length. path_points does that
// arithmetic; this file reads the statement and hands it the path.
//
// Why count is at least 2: one instance has no spacing; a single hole is written without a pattern.
//
// Why an arc turns the way the walk runs: an element is drawn anticlockwise about its center from its
// p to its q, so an element the walk runs forwards turns anticlockwise and one it runs backwards
// clockwise — ccw = (el.p == path.points[k]), the rule read_sketch_outline uses (D-056 point 1).
//
// Why the checks stop at the first failure, and in this order: one error per call keeps one diagnostic
// per problem, and the order is the one a person reading the statement left to right reaches — the
// pattern, its arguments, the curve's form, the count, then what the name refers to: the sketch, its
// solve, its path, its geometry. Every refusal about the sketch names the sketch itself (expr = the
// name), so the message points at the word to fix. A failure leaves points empty, so a caller cannot
// use a point it did not check.
//
// The steps of the function are written above it. Cost: find_arg, one block walk for find_op_sketch,
// one solve, one sketch_path and path_points. Reads its inputs only, so it is safe to call
// concurrently on shared read-only trees.
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "cad/geom/path_points.hpp"
#include "cad/lang/ast.hpp"
#include "cad/lang/parser.hpp"
#include "cad/math/point2.hpp"
#include "cad/model/eval.hpp"
#include "cad/model/op_args.hpp"
#include "cad/model/pattern.hpp"
#include "cad/model/profile_sketch.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/model/run_sketch.hpp"
#include "cad/model/sketch_path.hpp"
#include "cad/model/sketch_solved.hpp"

namespace cad::model {

// The places `pattern along_curve` puts its instances at, and why it failed. On success error == none,
// points has count places, stmt is the pattern statement, expr 0 and eval default. On failure points
// is empty.
struct AlongResult {
  PatternError error = PatternError::none;
  std::vector<std::array<double, 2>> points;  // count places in mm, instance order; empty on error
  cad::lang::StmtId stmt = 0;                 // the pattern statement (the op for missing, the second
                                              // pattern statement for duplicate)
  cad::lang::ExprId expr = 0;                 // the node at fault; 0 on success and for missing,
                                              // duplicate, bad_form
  EvalResult eval{};                          // evaluate's result for error == eval
};

// The op's `pattern along_curve(sketch(<name>), count: n)` — the pattern statement of the op block
// `op` and the n places along the named sketch's path. With c the Call node: c.children[0] is the
// callee and c.children[i + 1] is argument i, whose name is c.arg_names[i] ("" for a positional one).
// Steps, the first failure ending the call with points empty — tree is *ctx.tree:
//   1. a = find_arg(tree, op, "pattern"): duplicate for ArgError::duplicate, else missing, stmt =
//      a.stmt. From here on stmt = a.stmt.
//   2. With s = tree.statements[a.stmt]: bad_form unless s.args.size() == 1, !s.has_value,
//      !s.has_block, and c = tree.exprs[s.args[0]] is a Call whose children[0] is a Name.
//   3. unknown_pattern (expr = s.args[0]) unless that Name's text is "along_curve".
//   4. bad_args (expr = s.args[0]) unless c has exactly two arguments (c.children.size() == 3), the
//      first positional (no name: `0 >= c.arg_names.size()` or `c.arg_names[0]` empty) and the second
//      named "count" (`1 < c.arg_names.size()` and `c.arg_names[1] == "count"`).
//   5. The curve, x = c.children[1]: not_sketch (expr = x) unless x is a Call with exactly one
//      argument (children.size() == 2), its children[0] a Name with text "sketch", its argument
//      positional and a Name. name_expr = that argument; name = its text.
//   6. The count, e = c.children[2]: r = evaluate(tree.exprs, e, ctx.params); eval (expr = e,
//      eval = r) on an error; not_count (expr = e) unless r.q.dim == Dim{0, 0}, x >= 2.0,
//      x <= kMaxPatternInstances (as a double) and !(std::floor(x) < x), with x = r.q.value.
//      count = static_cast<std::uint32_t>(x).
//   7. f = find_op_sketch(tree, op, name): unknown_sketch (expr = name_expr) unless f.found.
//   8. solved = solve_op_sketch(ctx, f.stmt): sketch_failed (expr = name_expr) unless solved.error is
//      none.
//   9. path = sketch_path(solved.points.size(), solved.lines): not_a_path (expr = name_expr) unless
//      path.error is none.
//  10. The edges, for k = 0 .. path.edges.size() - 1, with el = solved.lines[path.edges[k]]:
//      start = the solved point solved.points[path.points[k]].mm as {mm[0], mm[1]}; an arc: arc true,
//      center = solved.points[el.c].mm, ccw = (el.p == path.points[k]); a line: the defaults.
//      end = the solved point solved.points[path.points.back()].mm when !path.closed, else {0, 0}
//      (not read).
//      pp = cad::geom::path_points(edges, end, path.closed, count, ctx.tol): bad_path (expr =
//      name_expr) unless pp.error is none.
//  11. Success: points = pp.points as {x, y} arrays in order; expr 0.
// Inputs: ctx the build's tree, parameters, unit factor, setups and tolerance; op the op block's
// statement id. Precondition: op and every id reachable from it index the tree's vectors (the parser
// guarantees it), and ctx.tol is finite and > 0, which path_points requires. Not checked.
// Cost: find_arg, one block walk for find_op_sketch, one solve, one sketch_path, path_points. Reads
// its inputs only, so it is safe to call concurrently on shared read-only trees.
inline AlongResult read_along_curve(const OpContext& ctx, cad::lang::StmtId op) {
  const cad::lang::SyntaxTree& tree = *ctx.tree;
  AlongResult out;
  // 1. the pattern statement
  const ArgStmt a = find_arg(tree, op, "pattern");
  if (a.error != ArgError::none) {
    out.error = (a.error == ArgError::duplicate) ? PatternError::duplicate : PatternError::missing;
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
  const cad::lang::ExprId cid = s.args[0];
  const cad::lang::Expr& c = tree.exprs[cid];
  if (c.kind != cad::lang::ExprKind::Call || c.children.empty() ||
      tree.exprs[c.children[0]].kind != cad::lang::ExprKind::Name) {
    out.error = PatternError::bad_form;
    return out;
  }
  // 3. only `along_curve` here
  if (tree.exprs[c.children[0]].text != "along_curve") {
    out.error = PatternError::unknown_pattern;
    out.expr = cid;
    return out;
  }
  // 4. one positional curve and `count:`
  const bool curve_positional = c.arg_names.empty() || c.arg_names[0].empty();
  const bool count_named = c.arg_names.size() > 1 && c.arg_names[1] == "count";
  if (c.children.size() != 3 || !curve_positional || !count_named) {
    out.error = PatternError::bad_args;
    out.expr = cid;
    return out;
  }
  // 5. the curve: `sketch(<Name>)`, its argument positional
  const cad::lang::ExprId curve = c.children[1];
  const cad::lang::Expr& sc = tree.exprs[curve];
  const bool arg_positional = sc.arg_names.empty() || sc.arg_names[0].empty();
  if (sc.kind != cad::lang::ExprKind::Call || sc.children.size() != 2 ||
      tree.exprs[sc.children[0]].kind != cad::lang::ExprKind::Name ||
      tree.exprs[sc.children[0]].text != "sketch" || !arg_positional ||
      tree.exprs[sc.children[1]].kind != cad::lang::ExprKind::Name) {
    out.error = PatternError::not_sketch;
    out.expr = curve;
    return out;
  }
  const cad::lang::ExprId name_expr = sc.children[1];
  const std::string& name = tree.exprs[name_expr].text;
  // 6. the count: a whole plain number from 2 to kMaxPatternInstances
  const cad::lang::ExprId ce = c.children[2];
  const EvalResult r = evaluate(tree.exprs, ce, ctx.params);
  if (r.error != EvalError::none) {
    out.error = PatternError::eval;
    out.expr = ce;
    out.eval = r;
    return out;
  }
  const double x = r.q.value;
  if (!(r.q.dim == Dim{0, 0}) || !(x >= 2.0) || !(x <= static_cast<double>(kMaxPatternInstances)) ||
      std::floor(x) < x) {
    out.error = PatternError::not_count;
    out.expr = ce;
    return out;
  }
  const std::uint32_t count = static_cast<std::uint32_t>(x);
  // 7. the sketch the name refers to
  const SketchFind f = find_op_sketch(tree, op, name);
  if (!f.found) {
    out.error = PatternError::unknown_sketch;
    out.expr = name_expr;
    return out;
  }
  // 8. its solved points and elements
  const SolvedSketch solved = solve_op_sketch(ctx, f.stmt);
  if (solved.error != SolvedSketchError::none) {
    out.error = PatternError::sketch_failed;
    out.expr = name_expr;
    return out;
  }
  // 9. one open chain or one closed loop
  const SketchPath path = sketch_path(solved.points.size(), solved.lines);
  if (path.error != SketchLoopError::none) {
    out.error = PatternError::not_a_path;
    out.expr = name_expr;
    return out;
  }
  // 10. the path's geometry, then the places along it
  std::vector<cad::geom::OutlineEdge> edges;
  edges.reserve(path.edges.size());
  for (std::size_t k = 0; k < path.edges.size(); ++k) {
    const SketchLine& el = solved.lines[path.edges[k]];
    const std::array<double, 2>& start = solved.points[path.points[k]].mm;
    cad::geom::OutlineEdge oe;
    oe.start = {start[0], start[1]};
    if (el.arc) {
      oe.arc = true;
      const std::array<double, 2>& center = solved.points[el.c].mm;
      oe.center = {center[0], center[1]};
      oe.ccw = (el.p == path.points[k]);
    }
    edges.push_back(oe);
  }
  cad::math::Point2 end{0.0, 0.0};
  if (!path.closed) {
    const std::array<double, 2>& last = solved.points[path.points.back()].mm;
    end = {last[0], last[1]};
  }
  const cad::geom::PathPoints pp =
      cad::geom::path_points(edges, end, path.closed, count, ctx.tol);
  if (pp.error != cad::geom::PathError::none) {
    out.error = PatternError::bad_path;
    out.expr = name_expr;
    return out;
  }
  // 11. success
  out.points.reserve(pp.points.size());
  for (const cad::math::Point2& p : pp.points) {
    out.points.push_back({p.x, p.y});
  }
  return out;
}

}  // namespace cad::model
