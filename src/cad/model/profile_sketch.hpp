// profile_sketch.hpp — read_sketch_polygon() and read_sketch_outline(): the `profile sketch(<name>)`
// statement of one op block, given as the polygon (T-378) or the outline of lines and arcs (D-056
// point 1) that the named sketch's closed loop describes. Both start from one helper, walk_sketch.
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
// Why a loop holding an arc is refused as sketch_arc by read_sketch_polygon: a PolygonResult holds
// corners only, so an arc passed on as its two ends would be cut as a straight chord, a different part
// with no error (D-055 point 9). read_sketch_outline is the reader that takes arcs, as edges carrying a
// center and the turn as walked; the ops that read polygons keep refusing until they are taught the
// outline. The check sits after the loop's, because the loop's errors say what is wrong with the
// sketch itself while sketch_arc says what this reader cannot do yet.
//
// Why an arc's turn is the walk's rather than the statement's (D-056 point 1): an arc always runs
// anticlockwise about its center from its first point to its second (D-055), but the loop may pass the
// same element from either end, and which way round decides whether the outline takes that arc the way
// the sketch wrote it or backwards. The direction the loop walks it is the only one the ring needs.
//
// Why steps 1 to 7 of the polygon reader live in walk_sketch: both readers must find, solve and walk a
// sketch the same way and report the same errors at the same statement and expression, and two copies
// of those steps would drift apart.
//
// Why step 5 is its own function, find_op_sketch: the rule it applies — a sketch named in an op is the
// `op sketch "<name>"` written above it in the same block — is D-057 point 1, which the curve of a
// pattern follows too, so both readers call the one function.
//
// Why nothing here looks at the outline itself: read_sketch_polygon leaves the polygon to the builder
// that follows it, as `profile polygon(...)` does, and read_sketch_outline leaves its edges to
// cad/geom/outline_ring.hpp, which does its own checks on them.
//
// Why read_polygon_or_sketch exists: so that an op that reads a polygon profile takes a sketch by
// changing one call.
//
// The steps of walk_sketch and the two readers are written above each of them. Cost: one find_arg, one
// walk of the block holding the op, one solve_op_sketch and one sketch_loop, plus O(loop points) for
// the result. Reads its inputs only, so it is safe to call concurrently on shared read-only trees; the
// only allocation is the result's own vector. No tolerance: nothing here compares two doubles for
// equality.
#pragma once

#include <array>
#include <cstddef>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "cad/geom/outline_ring.hpp"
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

// What walk_sketch found. On success error == none, stmt the profile statement, expr the sketch's
// name, solved the solved sketch and loop its closed loop; on failure error, stmt and expr say what to
// fix, and solved and loop are unspecified — a step 6 failure leaves solved holding what
// solve_op_sketch returned, a step 7 failure loop holding what sketch_loop returned — so callers must
// not read them.
struct SketchWalk {
  ProfileError error = ProfileError::none;
  cad::lang::StmtId stmt = 0;  // the profile statement (the op for missing, the second profile
                               // statement for duplicate), as read_sketch_polygon's stmt
  cad::lang::ExprId expr = 0;  // the node at fault; on success the sketch's name (name_expr), so a
                               // caller that refuses the loop can name the sketch
  SolvedSketch solved;         // on success, the sketch as solve_op_sketch gave it
  SketchLoop loop;             // on success, its closed loop as sketch_loop gave it
};

// What find_op_sketch found: found, and on success stmt the statement of the sketch it found. stmt is
// 0 when not found.
struct SketchFind {
  bool found = false;
  cad::lang::StmtId stmt = 0;  // the sketch's `op sketch` statement when found; else 0
};

// The `op sketch "<name>"` that an op uses: D-057 point 1 — the curve of a pattern and the profile of
// an op name a sketch by the same rule, so the rule lives here rather than in each reader.
// Inputs: tree the parsed file, op the using op's statement id and name the sketch's name.
// Steps:
//   1. the block that holds op: the first statement b of tree.statements, in order, whose body holds
//      op. None: not found.
//   2. in that block's body, in order, up to (not including) op itself: the first statement o with
//      o.keyword == "op", o.args.size() == 2, args[0] a Name with text "sketch" and args[1] a String
//      with text == name. That one is found, stmt = its id. None before op: not found.
// Only the block holding op is searched (step 1 stops at the first block that holds it): a sketch of
// another part is not this part's. Above the op only, because a sketch is solved where it is written
// and an op can use only what the file has already said (D-050). The first match wins; two sketches
// of one name are the op list's error (unique op names), not this function's.
// Returns {false, 0} when there is no such statement, {true, its id} when there is.
// Cost: O(statements + block length). Reads its inputs only.
inline SketchFind find_op_sketch(const cad::lang::SyntaxTree& tree, cad::lang::StmtId op,
                                 std::string_view name) {
  SketchFind out;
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
      out.found = true;
      out.stmt = id;
      break;
    }
    break;
  }
  return out;
}

// The first seven steps of read_sketch_polygon, shared with read_sketch_outline so the two readers
// cannot drift apart. Inputs: ctx and op as for read_sketch_polygon. Steps, the first failure ending
// the call (tree = *ctx.tree, c the argument's Call node, whose children are {callee, arg0, ...}):
//   1. a = find_arg(tree, op, "profile"); duplicate for ArgError::duplicate, else missing, with
//      a.stmt. From here on stmt = a.stmt in every result.
//   2. With s = tree.statements[a.stmt]: bad_form (expr 0) unless s.args.size() == 1, !s.has_value,
//      !s.has_block, the argument c is a Call and c's callee (children[0]) is a Name.
//   3. unknown_shape (expr = s.args[0]) unless the callee's text is "sketch".
//   4. bad_args (expr = s.args[0]) unless the call has exactly one argument
//      (c.children.size() == 2), that argument has no name (c.arg_names[0] is empty) and it is a
//      Name. name is that Name's text and name_expr = c.children[1].
//   5. sf = find_op_sketch(tree, op, name), quoted above that function: the sketch written above the
//      op in the block that holds the op. !sf.found: unknown_sketch, expr = name_expr.
//   6. solved = solve_op_sketch(ctx, the sketch's statement id): sketch_failed, expr = name_expr,
//      for any SolvedSketchError.
//   7. loop = sketch_loop(solved.points.size(), solved.lines): sketch_empty, sketch_open,
//      sketch_branching, sketch_split or sketch_too_few for the SketchLoopError of the same name,
//      expr = name_expr.
// On success error == none and expr = name_expr. Precondition and cost: as read_sketch_polygon. Reads
// its inputs only.
inline SketchWalk walk_sketch(const OpContext& ctx, cad::lang::StmtId op) {
  SketchWalk out;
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
  const SketchFind sf = find_op_sketch(tree, op, name);
  if (!sf.found) {
    out.error = ProfileError::unknown_sketch;
    out.expr = name_expr;
    return out;
  }
  // 6
  out.solved = solve_op_sketch(ctx, sf.stmt);
  if (out.solved.error != SolvedSketchError::none) {
    out.error = ProfileError::sketch_failed;
    out.expr = name_expr;
    return out;
  }
  // 7
  out.loop = sketch_loop(out.solved.points.size(), out.solved.lines);
  if (out.loop.error != SketchLoopError::none) {
    ProfileError e = ProfileError::none;
    switch (out.loop.error) {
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
  out.expr = name_expr;
  return out;
}

// The op's `profile sketch(<name>)` — the closed loop of the sketch written above the op in the same
// block under that name, as a polygon of the loop's solved points in millimetres.
// Inputs: ctx the run context (ctx.tree the parsed file, ctx.params the parameters visible to the
// sketch's expressions, ctx.file_factor file_units' factor, ctx.setups and ctx.tol what
// solve_op_sketch takes) and op the using op block's statement id.
// On success error == none, points the loop's solved points in loop order (at least 3), stmt the
// profile statement, expr 0 and eval default. On failure points is empty, stmt is the profile
// statement (the op for missing, the second profile statement for duplicate) and expr is the node
// each ProfileError names. Steps, the first failure ending the call:
//   1. w = walk_sketch(ctx, op) — its steps 1 to 7, quoted above that function: the profile
//      statement, its form, the name, the sketch it names, its solve and its closed loop. error, stmt
//      and expr are copied from w and the call ends on any error.
//   2. sketch_arc (expr = w.expr) if any k of w.loop.edges has w.solved.lines[k].arc: a loop holding
//      an arc cannot be a polygon yet (D-055 point 9). After the loop's steps so those come first.
//   3. expr = 0 and points = w.solved.points[i].mm for each i of w.loop.points, in that order.
// Precondition: op and every id reachable from it index the tree's vectors (the parser guarantees
// it), and ctx is as OpContext documents. Not checked.
// Cost: as walk_sketch, plus O(loop points). Reads its inputs only.
inline PolygonResult read_sketch_polygon(const OpContext& ctx, cad::lang::StmtId op) {
  PolygonResult out;
  const SketchWalk w = walk_sketch(ctx, op);
  out.error = w.error;
  out.stmt = w.stmt;
  out.expr = w.expr;
  if (w.error != ProfileError::none) return out;
  // 2
  for (const std::size_t k : w.loop.edges) {
    if (w.solved.lines[k].arc) {
      out.error = ProfileError::sketch_arc;
      out.expr = w.expr;
      return out;
    }
  }
  // 3
  out.expr = 0;
  std::vector<std::array<double, 2>> points;
  points.reserve(w.loop.points.size());
  for (const std::size_t i : w.loop.points) points.push_back(w.solved.points[i].mm);
  out.points = std::move(points);
  return out;
}

// The result of read_sketch_outline. On success error == none, edges the outline's edges in loop
// order, stmt the profile statement and expr 0; on failure error, stmt and expr say what to fix and
// edges is empty.
struct OutlineResult {
  ProfileError error = ProfileError::none;
  std::vector<cad::geom::OutlineEdge> edges;  // in loop order; empty on error
  cad::lang::StmtId stmt = 0;                 // the profile statement (as for PolygonResult)
  cad::lang::ExprId expr = 0;                 // the node at fault; 0 on success
};

// The op's `profile sketch(<name>)` as the outline of lines and arcs that its closed loop describes:
// the edges a ring of the sketch is built from, arc and all. Unlike a PolygonResult this carries an
// arc's center and the way the loop passes it, which a polygon's corners cannot (D-056 point 1).
// Inputs: ctx and op as for read_sketch_polygon.
// Steps: w = walk_sketch(ctx, op) (its steps 1 to 7; error, stmt and expr are copied from w and the
// call ends on any error, with no edges — an arc is not one of them). Otherwise expr = 0 and for
// k = 0 .. w.loop.points.size() - 1, with el = w.solved.lines[w.loop.edges[k]], one edge:
//   - start = the solved point w.solved.points[w.loop.points[k]].mm, as {mm[0], mm[1]};
//   - a line: arc false, center and ccw left at their defaults;
//   - an arc: arc true, center = the solved point w.solved.points[el.c].mm, and
//     ccw = (el.p == w.loop.points[k]): the walk passes the arc from its first point to its second,
//     which is the arc's own anticlockwise direction (D-055); otherwise it passes it backwards,
//     clockwise.
// So edge k runs from start to edge k + 1's start (the last back to the first), and nothing here
// checks that it does, that the edges cross, or which way round the outline goes — that is
// cad/geom/outline_ring.hpp's. An outline of lines only is fine: every edge is a line, at the
// polygon's points. Nothing is compared with a tolerance.
// Precondition: as read_sketch_polygon. Cost: as walk_sketch, plus O(loop points). Reads its inputs
// only.
inline OutlineResult read_sketch_outline(const OpContext& ctx, cad::lang::StmtId op) {
  OutlineResult out;
  const SketchWalk w = walk_sketch(ctx, op);
  out.error = w.error;
  out.stmt = w.stmt;
  out.expr = w.expr;
  if (w.error != ProfileError::none) return out;
  out.expr = 0;
  out.edges.reserve(w.loop.points.size());
  for (std::size_t k = 0; k < w.loop.points.size(); ++k) {
    const SketchLine& el = w.solved.lines[w.loop.edges[k]];
    const std::array<double, 2>& mm = w.solved.points[w.loop.points[k]].mm;
    cad::geom::OutlineEdge e;
    e.start = {mm[0], mm[1]};
    if (el.arc) {
      const std::array<double, 2>& cm = w.solved.points[el.c].mm;
      e.arc = true;
      e.center = {cm[0], cm[1]};
      e.ccw = (el.p == w.loop.points[k]);
    }
    out.edges.push_back(e);
  }
  return out;
}

inline PolygonResult read_polygon_or_sketch(const OpContext& ctx, cad::lang::StmtId op) {
  if (is_sketch_profile(*ctx.tree, op)) return read_sketch_polygon(ctx, op);
  return read_polygon(*ctx.tree, op, ctx.params, ctx.file_factor);
}

}  // namespace cad::model
