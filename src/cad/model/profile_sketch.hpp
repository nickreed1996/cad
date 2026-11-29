// profile_sketch.hpp — read_sketch_polygon(): the `profile sketch(<name>)` statement of one op
// block, given as the polygon that the named sketch's closed loop describes (T-378).
//
// A sketch is used by another op as its profile (D-050):
//
//     op sketch "outline" { point a(10, 5) ... line a b ... distance e1 40 ... }
//     op pocket "window" { setup top; profile sketch(outline); depth 5 }
//
// The reader finds the sketch by name, solves it with solve_op_sketch (T-375), walks its lines into
// one closed loop with sketch_loop (T-377) and gives that loop's points as a PolygonResult — the same
// result type `profile polygon(...)` gives. The points are millimetres in the coordinates of the
// setup plane of the op that names the sketch; which way those coordinates point is the setup's
// frame, which nothing here knows.
//
// Why the result is a polygon's: D-050 point 4 — a sketch has no plane of its own; it is used in the
// profile coordinates of the op that names it, exactly like an inline polygon. An op that builds from
// a polygon can therefore take a sketch without knowing.
//
// Why the sketch must be written above the op that uses it, in the same block: ops run in file order,
// and the build has then already solved it and reported its errors at the sketch (D-052). That is
// also why sketch_failed carries no detail: the detail is the build's message at the sketch itself.
//
// Why the sketch is solved again here rather than kept from its own run: the solve is deterministic,
// so it gives the same bits, and the part's state needs no new member (D-052 point 1).
//
// Why the loop's points are the solved positions: the drawn ones are only the solver's start.
//
// Why a point of the sketch that no line uses is not in the outline: it is a construction point, not
// a corner.
//
// Why each way of not being one closed loop has its own value: RunResult carries one ProfileError and
// nothing else about a profile, so the name is what says what to fix.
//
// Why a loop holding an arc is refused as sketch_arc: a PolygonResult holds corners only, so an arc
// passed on as its two ends would be cut as a straight chord, a different part with no error. Refusing
// by name is the honest answer until the ring of a sketch with arcs and the ops that cut it exist
// (D-055 point 9). The check sits after the loop's, because the loop's errors say what is wrong with
// the sketch itself while sketch_arc says what this reader cannot do yet.
//
// Why nothing here looks at the outline itself: whether it crosses itself or can be cut is the
// polygon builder's business, as for `profile polygon(...)`.
//
// Why read_polygon_or_sketch exists: so that an op that reads a polygon profile takes a sketch by
// changing one call.
//
// The steps of read_sketch_polygon are written above it. Cost: one find_arg, one walk of the block
// holding the op, one solve_op_sketch and one sketch_loop. Reads its inputs only, so it is safe to
// call concurrently on shared read-only trees; the only allocation is the result's own vector. No
// tolerance: nothing here compares two doubles for equality.
#pragma once

#include <array>
#include <cstddef>
#include <string>
#include <utility>
#include <vector>

#include "cad/lang/ast.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/op_args.hpp"
#include "cad/model/profile.hpp"
#include "cad/model/profile_polygon.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/model/run_sketch.hpp"
#include "cad/model/sketch_loop.hpp"
#include "cad/model/sketch_solved.hpp"

namespace cad::model {

// True when the op block has exactly one `profile` statement and it is `profile sketch(...)`:
// find_arg finds it, it has one argument, no value, no block, the argument is a Call and the
// callee is the Name "sketch". False in every other case (no arguments are looked at, so
// `sketch()` or `sketch(1, 2)` is still a sketch profile — read_sketch_polygon is what refuses it).
// O(statements in the op block). Reads its input only.
inline bool is_sketch_profile(const cad::lang::SyntaxTree& tree, cad::lang::StmtId op) {
  const ArgStmt a = find_arg(tree, op, "profile");
  if (a.error != ArgError::none) return false;
  const cad::lang::Statement& s = tree.statements[a.stmt];
  if (s.args.size() != 1u || s.has_value || s.has_block) return false;
  const cad::lang::Expr& c = tree.exprs[s.args[0]];
  if (c.kind != cad::lang::ExprKind::Call || c.children.empty()) return false;
  const cad::lang::Expr& callee = tree.exprs[c.children[0]];
  return callee.kind == cad::lang::ExprKind::Name && callee.text == "sketch";
}

// The op's `profile sketch(<name>)` — the closed loop of the sketch written above the op in the same
// block under that name, as a polygon of the loop's solved points in millimetres.
// Inputs: ctx the run context (ctx.tree the parsed file, ctx.params the parameters visible to the
// sketch's expressions, ctx.file_factor file_units' factor, ctx.setups and ctx.tol what
// solve_op_sketch takes) and op the using op block's statement id.
// On success error == none, points the loop's solved points in loop order (at least 3), stmt the
// profile statement, expr 0 and eval default. On failure points is empty, stmt is the profile
// statement (the op for missing, the second profile statement for duplicate) and expr is the node
// each ProfileError names. Steps, the first failure ending the call (tree = *ctx.tree, c the
// argument's Call node, whose children are {callee, arg0, ...}):
//   1. a = find_arg(tree, op, "profile"); duplicate for ArgError::duplicate, else missing, with
//      a.stmt. From here on stmt = a.stmt in every result.
//   2. With s = tree.statements[a.stmt]: bad_form (expr 0) unless s.args.size() == 1, !s.has_value,
//      !s.has_block, the argument c is a Call and c's callee (children[0]) is a Name.
//   3. unknown_shape (expr = s.args[0]) unless the callee's text is "sketch".
//   4. bad_args (expr = s.args[0]) unless the call has exactly one argument
//      (c.children.size() == 2), that argument has no name (c.arg_names[0] is empty) and it is a
//      Name. name is that Name's text and name_expr = c.children[1].
//   5. The sketch: the first statement b of tree.statements whose body contains op is the block that
//      holds the op; walking b's body in order and stopping at op, the sketch is a statement before
//      it with keyword "op", exactly two arguments, args[0] a Name with text "sketch" and args[1] a
//      String with text == name. None, or no block holds the op: unknown_sketch, expr = name_expr.
//   6. solved = solve_op_sketch(ctx, the sketch's statement id): sketch_failed, expr = name_expr,
//      for any SolvedSketchError.
//   7. lp = sketch_loop(solved.points.size(), solved.lines): sketch_empty, sketch_open,
//      sketch_branching, sketch_split or sketch_too_few for the SketchLoopError of the same name,
//      expr = name_expr.
//   8. sketch_arc (expr = name_expr) if any k of lp.edges has solved.lines[k].arc: a loop holding an
//      arc cannot be a polygon yet (D-055 point 9). After step 7 so the loop's own errors come first.
//   9. points = solved.points[i].mm for each i of lp.points, in that order.
// Precondition: op and every id reachable from it index the tree's vectors (the parser guarantees
// it), and ctx is as OpContext documents. Not checked.
// Cost: one find_arg, one walk of the block holding the op, one solve_op_sketch and one sketch_loop.
// Reads its inputs only.
inline PolygonResult read_sketch_polygon(const OpContext& ctx, cad::lang::StmtId op) {
  PolygonResult out;
  const cad::lang::SyntaxTree& tree = *ctx.tree;
  // 1. the profile statement
  const ArgStmt a = find_arg(tree, op, "profile");
  if (a.error != ArgError::none) {
    out.error = (a.error == ArgError::duplicate) ? ProfileError::duplicate : ProfileError::missing;
    out.stmt = a.stmt;
    return out;
  }
  out.stmt = a.stmt;
  const cad::lang::Statement& s = tree.statements[a.stmt];
  // 2. `profile <Call>` with a Name callee, and nothing else
  if (s.args.size() != 1u || s.has_value || s.has_block) {
    out.error = ProfileError::bad_form;
    return out;
  }
  const cad::lang::Expr& c = tree.exprs[s.args[0]];
  if (c.kind != cad::lang::ExprKind::Call || c.children.empty() ||
      tree.exprs[c.children[0]].kind != cad::lang::ExprKind::Name) {
    out.error = ProfileError::bad_form;
    return out;
  }
  // 3. the one shape this reader owns
  if (tree.exprs[c.children[0]].text != "sketch") {
    out.error = ProfileError::unknown_shape;
    out.expr = s.args[0];
    return out;
  }
  // 4. exactly one positional argument, a Name
  if (c.children.size() != 2u || (0u < c.arg_names.size() && !c.arg_names[0].empty())) {
    out.error = ProfileError::bad_args;
    out.expr = s.args[0];
    return out;
  }
  const cad::lang::ExprId name_expr = c.children[1];
  if (tree.exprs[name_expr].kind != cad::lang::ExprKind::Name) {
    out.error = ProfileError::bad_args;
    out.expr = s.args[0];
    return out;
  }
  const std::string name(tree.exprs[name_expr].text);
  // 5
  bool found = false;
  cad::lang::StmtId sketch = 0;
  for (const cad::lang::Statement& b : tree.statements) {
    const std::vector<cad::lang::StmtId>& body = b.body;
    bool holds = false;
    for (const cad::lang::StmtId id : body) {
      if (id == op) {
        holds = true;
        break;
      }
    }
    if (!holds) continue;
    for (const cad::lang::StmtId id : body) {
      if (id == op) break;
      const cad::lang::Statement& o = tree.statements[id];
      if (o.keyword != "op" || o.args.size() != 2u) continue;
      const cad::lang::Expr& kind = tree.exprs[o.args[0]];
      if (kind.kind != cad::lang::ExprKind::Name || kind.text != "sketch") continue;
      if (tree.exprs[o.args[1]].kind != cad::lang::ExprKind::String) continue;
      if (tree.exprs[o.args[1]].text != name) continue;
      sketch = id;
      found = true;
      break;
    }
    break;
  }
  if (!found) {
    out.error = ProfileError::unknown_sketch;
    out.expr = name_expr;
    return out;
  }
  // 6
  const SolvedSketch solved = solve_op_sketch(ctx, sketch);
  if (solved.error != SolvedSketchError::none) {
    out.error = ProfileError::sketch_failed;
    out.expr = name_expr;
    return out;
  }
  // 7
  const SketchLoop lp = sketch_loop(solved.points.size(), solved.lines);
  if (lp.error != SketchLoopError::none) {
    ProfileError e = ProfileError::none;
    switch (lp.error) {
    case SketchLoopError::none:
      break;
    case SketchLoopError::empty:
      e = ProfileError::sketch_empty;
      break;
    case SketchLoopError::open:
      e = ProfileError::sketch_open;
      break;
    case SketchLoopError::branching:
      e = ProfileError::sketch_branching;
      break;
    case SketchLoopError::split:
      e = ProfileError::sketch_split;
      break;
    case SketchLoopError::too_few:
      e = ProfileError::sketch_too_few;
      break;
    }
    out.error = e;
    out.expr = name_expr;
    return out;
  }
  // 8
  for (const std::size_t k : lp.edges) {
    if (solved.lines[k].arc) {
      out.error = ProfileError::sketch_arc;
      out.expr = name_expr;
      return out;
    }
  }
  // 9
  std::vector<std::array<double, 2>> points;
  points.reserve(lp.points.size());
  for (const std::size_t i : lp.points) points.push_back(solved.points[i].mm);
  out.points = std::move(points);
  return out;
}

inline PolygonResult read_polygon_or_sketch(const OpContext& ctx, cad::lang::StmtId op) {
  if (is_sketch_profile(*ctx.tree, op)) return read_sketch_polygon(ctx, op);
  return read_polygon(*ctx.tree, op, ctx.params, ctx.file_factor);
}

}  // namespace cad::model
