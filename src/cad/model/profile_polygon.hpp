// profile_polygon.hpp — read_polygon(): the `profile polygon(...)` statement of one op block.
// SPEC §4.2.4 allows the simple profiles `rect`, `circle`, `slot` and `polygon` inline in an op;
// this reads `polygon`, the last of them. read_rect and read_slot (cad/model/profile.hpp) and
// read_circle (cad/model/profile_circle.hpp) read the other three; this is the same reader for a
// list of points, and using it in the pocket op is a later task.
//
// The statement, as it appears among an op block's direct children (SPEC §0 shows the rect form):
//
//     op pocket "wedge" {
//       setup top
//       profile polygon((30, 20), (70, 20), (50, 45))
//       depth 8
//     }
//
// What the values mean: the polygon's corners, in the order the file writes them, each a point in
// millimetres in the coordinates of the setup's plane — which way those coordinates point is the
// setup's frame, which nothing here knows. A coordinate may be zero or negative, because the plane's
// origin is wherever the setup puts it and a negative coordinate is a point on the other side of it.
// The result is the corners only: whether they are a valid outline is geometry, not reading, and
// read_polygon rejects nothing the file's text does not already make impossible.
//
// Why the points are positional and not named: the polygon *is* its corners in order — the order is
// the meaning — so a name on each point would carry no information the position does not already give.
//
// Why at least three corners is checked here and nothing else about the shape: three is what a
// statement has to contain before it can be a polygon at all, which the text alone shows, whereas
// whether the corners turn, repeat or cross needs the numbers and their geometry. cad::geom::polygon_ring
// is where the outline is made and refused, so the reader only reports what the file says.
//
// Why either turning direction is accepted: polygon_ring turns a clockwise list round, so a file may
// list its corners either way and mean the same outline; the reader keeps the written order and lets
// the caller's own check decide.
//
// Why the last corner is not a repeat of the first: the polygon closes itself, so writing the first
// corner again would be a corner that does not turn.
//
// Why the checks stop at the first failure, and in this order: one error per call keeps one diagnostic
// per problem (D-004 — same input, same build, one result), and the order is the one a person reading
// the statement left to right reaches — the shape, then the whole argument list (any name, then the
// count), then the points in order with each pair's first coordinate before its second. A failure
// leaves points empty, so a caller cannot use a point it did not check.
//
// The steps of the function are written above it. Cost: O(statements in the op block) for find_arg,
// plus two evaluations per point — O(nodes in a coordinate * params.size()) each. Reads its inputs
// only, so it is safe to call concurrently on shared read-only trees; the only allocation is the
// result's own vector. No tolerance: nothing here compares two doubles for equality.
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
#include "cad/model/profile.hpp"
#include "cad/model/units.hpp"

namespace cad::model {

// On success error == none, points the polygon's corners in mm in the order written (at least 3),
// stmt the profile statement, expr 0 and eval default. On failure points is empty, stmt is as
// ProfileError says (the profile statement from bad_form on), expr the node it names (0 for
// missing, duplicate and bad_form) and eval evaluate's result for error == eval.
struct PolygonResult {
  ProfileError error = ProfileError::none;
  std::vector<std::array<double, 2>> points;
  cad::lang::StmtId stmt = 0;
  cad::lang::ExprId expr = 0;
  EvalResult eval{};
};

// The op's `profile polygon((u0, v0), (u1, v1), ...)` — the profile statement of the op block `op`,
// its corners as millimetres in the order written. With c the Call node: c.children[0] is the callee,
// c.children[i + 1] is argument i and c.arg_names[i] its name ("" for a positional argument); n is
// the number of arguments, c.children.size() - 1. Steps, the first failure ending the call:
//   1. a = find_arg(tree, op, "profile"); missing or duplicate with a.stmt.
//   2. With s = tree.statements[a.stmt]: bad_form unless s.args.size() == 1, !s.has_value,
//      !s.has_block, the argument c is a Call and c's callee (children[0]) is a Name.
//   3. unknown_shape (expr = c) unless the callee's text is "polygon".
//   4. The argument list before any point is looked at: bad_args (expr = c) if any argument has a
//      name (c.arg_names[i] is not empty); bad_args (expr = c) unless n >= 3.
//   5. For each argument i in order, v = c.children[i + 1]: not_pair (expr = v) unless v is a Tuple
//      with exactly 2 children (the kind is checked too — a sum or a one-argument call has 2 children
//      as well). Then its two children e in order, the first coordinate first:
//      r = evaluate(tree.exprs, e, params), error: eval with expr e and eval r;
//      l = as_length(r.q, file_factor), error: not_length with expr e;
//      not_finite (expr = e) unless std::isfinite(l.mm).
//      The points are collected in a local vector and moved into the result only when all of them
//      succeeded.
// A coordinate has no sign or positivity check: a corner may be zero or negative.
// Inputs: tree the parsed file and op the op block's statement id; params the parameters visible to
// the op's expressions, as evaluate takes them; file_factor is file_units' factor, the mm-per-unit of
// the file's units statement, applied to a value written without a unit.
// Precondition: op and every id reachable from it index the tree's vectors (the parser guarantees it);
// file_factor is file_units' factor. Not checked.
// Cost: O(statements in the op block) plus two evaluations per point. Reads its inputs only.
inline PolygonResult read_polygon(const cad::lang::SyntaxTree& tree, cad::lang::StmtId op,
                                  std::span<const Param> params, double file_factor) {
  PolygonResult out;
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
  if (s.args.size() != 1 || s.has_value || s.has_block) {
    out.error = ProfileError::bad_form;
    return out;
  }
  const cad::lang::Expr& c = tree.exprs[s.args[0]];
  if (c.kind != cad::lang::ExprKind::Call || c.children.empty() ||
      tree.exprs[c.children[0]].kind != cad::lang::ExprKind::Name) {
    out.error = ProfileError::bad_form;
    return out;
  }
  // 3. only `polygon` here
  if (tree.exprs[c.children[0]].text != "polygon") {
    out.error = ProfileError::unknown_shape;
    out.expr = s.args[0];
    return out;
  }
  // 4. every argument positional, and at least three of them
  const std::size_t nargs = c.children.size() - 1;
  for (std::size_t i = 0; i < nargs; ++i) {
    const bool named = i < c.arg_names.size() && !c.arg_names[i].empty();
    if (named) {
      out.error = ProfileError::bad_args;
      out.expr = s.args[0];
      return out;
    }
  }
  if (nargs < 3) {
    out.error = ProfileError::bad_args;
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
      out.error = ProfileError::not_pair;
      out.expr = v;
      return out;
    }
    std::array<double, 2> point{0.0, 0.0};
    for (std::size_t k = 0; k < 2; ++k) {
      const cad::lang::ExprId e = t.children[k];
      const EvalResult r = evaluate(tree.exprs, e, params);
      if (r.error != EvalError::none) {
        out.error = ProfileError::eval;
        out.expr = e;
        out.eval = r;
        return out;
      }
      const LengthResult l = as_length(r.q, file_factor);
      if (l.error != LengthError::none) {
        out.error = ProfileError::not_length;
        out.expr = e;
        return out;
      }
      if (!std::isfinite(l.mm)) {
        out.error = ProfileError::not_finite;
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
