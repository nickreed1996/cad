// pattern_circular.hpp — read_circular(): an op's `pattern circular(...)` statement and the points
// its instances sit at. SPEC §4.4 gives the patterns and SPEC §3.4.1 the index order their names are
// numbered in; this is the bolt circle, next to read_grid (pattern.hpp), which reads `grid`. Using it
// in the hole op is a later task.
//
// The statement, as it appears among an op block's direct children:
//
//     op hole "bolt[1..6]" {
//       setup top
//       type tapped "M5x0.8"
//       depth 10
//       pattern circular(center: (50, 30), radius: 20, count: 6, start: 30deg)
//     }
//
// The index order (SPEC §3.4.1): counter-clockwise from the start angle about the axis, counted from
// 1, so points[k - 1] is instance k and instance 1 sits at the start angle. `start:` may be left out,
// which is 0, and angle 0 is +u with a quarter turn reaching +v. The two coordinates are the profile
// plane's (u, v) of D-012, as for the grid; which way that looks from outside is the setup's frame,
// which nothing here knows. For `count: 4` with the centre at (50, 30), a radius of 20 and no
// `start:`, the four points are (70, 30), (50, 50), (30, 30), (50, 10).
//
// What each value means and may be: center is a pair of lengths — a position in the plane, so any
// finite value; radius is one length, finite and greater than 0, since two instances on one point is
// a mistake; count is a whole plain number from 1 to kMaxPatternInstances, so a typo like
// count: 1000000 reports not_count instead of asking for a million holes; start is a plain number
// (radians) or an angle (`30deg`), any value — a start angle says where the first instance is, and
// one past a turn lands where its coterminal angle does.
//
// Why the angle of point k is start + k * step and not the last angle plus step: a running sum
// collects a rounding error at every step, so instance 10000 would sit measurably off; from its own
// index each point has one multiplication's error.
//
// Why counter-clockwise means from u toward v: the two coordinates are the profile plane's (u, v) of
// D-012, as for the grid; angle 0 is +u and a quarter turn is +v. Which way that looks from outside
// is the setup's frame, which nothing here knows.
//
// Why a full circle only: `count` instances share one turn equally, which is what a bolt circle is;
// an arc of instances is a later pattern argument if a part needs it.
//
// Why a radius and not a diameter here, when `profile circle` takes a diameter: a bolt circle's
// points are found from its centre with the radius; nothing is cut at that size.
//
// The points use std::cos and std::sin, which come from the platform's C library, so they are the
// same bits on one platform and agree within a tolerance across C libraries (docs/decisions/D-004,
// "Across platforms"). Everything else in the formula is correctly rounded.
//
// Why the checks stop at the first failure: one error per call is one diagnostic per problem, and the
// order — the pattern statement, then its form and callee, then the argument names, then center,
// radius, count and start in that order whatever order they were written in — is the one a person
// reading the statement left to right reaches. A failure leaves center, radius, start and count zero
// and points empty, so a caller cannot use a value it did not check.
//
// The steps of the function are written above it. Cost: O(statements in the op block) for find_arg,
// plus at most five evaluations, plus O(count) for the points. Reads its inputs only, so it is safe
// to call concurrently on shared read-only trees.
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <span>
#include <vector>

#include "cad/lang/ast.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/eval.hpp"
#include "cad/model/op_args.hpp"
#include "cad/model/pattern.hpp"
#include "cad/model/units.hpp"

namespace cad::model {

// On success error == none: center and radius in mm, start in radians (0.0 when `start:` is absent),
// count, points (count of them, in index order: points[k - 1] is instance k), stmt the pattern
// statement, expr 0 and eval default. On failure center, radius, start and count are zero and points
// is empty, stmt is as PatternError says (the pattern statement from bad_form on), expr the node it
// names (0 for missing, duplicate and bad_form) and eval evaluate's result for error == eval.
struct CircularResult {
  PatternError error = PatternError::none;
  std::array<double, 2> center{0.0, 0.0};
  double radius = 0.0;
  double start = 0.0;
  std::uint32_t count = 0;
  std::vector<std::array<double, 2>> points;
  cad::lang::StmtId stmt = 0;
  cad::lang::ExprId expr = 0;
  EvalResult eval{};
};

// The op's `pattern circular(center: (u, v), radius: r, count: n, start: a)` — the pattern statement
// of the op block `op`, its components and the instance points they make. Steps, the first failure
// ending the call:
//   1. and 2. exactly read_grid's steps 1 and 2 (find_arg "pattern": missing or duplicate with a.stmt;
//      bad_form unless one argument, no value, no block, a Call whose callee is a Name).
//   3. unknown_pattern (expr = the call) unless the callee's text is "circular" (`grid` too is
//      unknown here).
//   4. For each argument i in order: its name is "center", "radius", "count" or "start", not seen
//      before, and that value is argument i; anything else (another name such as "diameter" or
//      "angle", no name, a repeat): bad_args (expr = the call). Then bad_args (expr = the call)
//      unless center, radius and count were all seen. `start` may be absent.
//   5. The values in the order center, radius, count, start, whatever order they were written in.
//      They stay local until all four pass, so a failure leaves the result zero. Each `evaluate` is
//      r = evaluate(tree.exprs, e, params); on its error: eval with expr e and eval r.
//      center: not_pair (expr = the value) unless it is a Tuple of exactly 2 children; for each child
//        e in order: l = as_length(r.q, file_factor), error not_length (expr e); not_finite (expr e)
//        unless std::isfinite(l.mm).
//      radius: l = as_length(r.q, file_factor), error not_length (expr e); not_positive (expr e)
//        unless std::isfinite(l.mm) && l.mm > 0.0.
//      count: x = r.q.value; not_count (expr e) unless r.q.dim == Dim{0, 0}, x >= 1.0,
//        x <= static_cast<double>(kMaxPatternInstances) and !(std::floor(x) < x); the count is
//        static_cast<std::uint32_t>(x).
//      start, only if it was written: not_angle (expr e) unless r.q.dim == Dim{0, 0} (a plain number:
//        radians) or r.q.dim == Dim{0, 1} (an angle: evaluate already turned `30deg` into radians);
//        start = r.q.value. Not written: start = 0.0.
//   6. points, for k = 0 .. count - 1, exactly the expressions in the loop below.
// Inputs: tree the parsed file and op the op block's statement id; params the parameters visible to
// the op's expressions, as evaluate takes them; file_factor is file_units' factor, the mm-per-unit of
// the file's units statement, applied to a value written without a unit.
// Precondition: op and every id reachable from it index the tree's vectors (the parser guarantees it);
// file_factor is file_units' factor. Not checked.
// Cost: O(statements in the op block) plus at most five evaluations plus O(count). Reads its inputs
// only.
inline CircularResult read_circular(const cad::lang::SyntaxTree& tree, cad::lang::StmtId op,
                                    std::span<const Param> params, double file_factor) {
  CircularResult out;
  // 1. the pattern statement.
  const ArgStmt a = find_arg(tree, op, "pattern");
  if (a.error != ArgError::none) {
    out.error = (a.error == ArgError::duplicate) ? PatternError::duplicate : PatternError::missing;
    out.stmt = a.stmt;
    return out;
  }
  out.stmt = a.stmt;
  const cad::lang::Statement& s = tree.statements[a.stmt];
  // 2. `pattern <Call>` with a Name callee, one argument, no value, no block.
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
  // 3. the callee is `circular`.
  if (tree.exprs[c.children[0]].text != "circular") {
    out.error = PatternError::unknown_pattern;
    out.expr = cid;
    return out;
  }
  // 4. center:, radius: and count: once each and in place, start: at most once and in place.
  std::array<cad::lang::ExprId, 4> vals{0, 0, 0, 0};
  std::array<bool, 4> seen{false, false, false, false};
  for (std::size_t i = 1; i < c.children.size(); ++i) {
    const std::size_t arg = i - 1;
    const bool has_name = arg < c.arg_names.size();
    int slot = -1;
    if (has_name && c.arg_names[arg] == "center") slot = 0;
    else if (has_name && c.arg_names[arg] == "radius") slot = 1;
    else if (has_name && c.arg_names[arg] == "count") slot = 2;
    else if (has_name && c.arg_names[arg] == "start") slot = 3;
    if (slot < 0 || seen[static_cast<std::size_t>(slot)]) {
      out.error = PatternError::bad_args;
      out.expr = cid;
      return out;
    }
    seen[static_cast<std::size_t>(slot)] = true;
    vals[static_cast<std::size_t>(slot)] = c.children[i];
  }
  if (!seen[0] || !seen[1] || !seen[2]) {
    out.error = PatternError::bad_args;
    out.expr = cid;
    return out;
  }
  // 5. center, then radius, then count, then start. The values stay local until all four pass.
  std::array<double, 2> center{};
  double radius = 0.0;
  std::uint32_t count = 0;
  double start = 0.0;
  {
    const cad::lang::Expr& t = tree.exprs[vals[0]];
    if (t.kind != cad::lang::ExprKind::Tuple || t.children.size() != 2) {
      out.error = PatternError::not_pair;
      out.expr = vals[0];
      return out;
    }
    for (std::size_t j = 0; j < 2; ++j) {
      const cad::lang::ExprId e = t.children[j];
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
      center[j] = l.mm;
    }
  }
  {
    const cad::lang::ExprId e = vals[1];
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
    if (!(std::isfinite(l.mm) && l.mm > 0.0)) {
      out.error = PatternError::not_positive;
      out.expr = e;
      return out;
    }
    radius = l.mm;
  }
  {
    const cad::lang::ExprId e = vals[2];
    const EvalResult r = evaluate(tree.exprs, e, params);
    if (r.error != EvalError::none) {
      out.error = PatternError::eval;
      out.expr = e;
      out.eval = r;
      return out;
    }
    const double x = r.q.value;
    if (!(r.q.dim == Dim{0, 0}) || !(x >= 1.0) ||
        !(x <= static_cast<double>(kMaxPatternInstances)) || std::floor(x) < x) {
      out.error = PatternError::not_count;
      out.expr = e;
      return out;
    }
    count = static_cast<std::uint32_t>(x);
  }
  if (seen[3]) {
    const cad::lang::ExprId e = vals[3];
    const EvalResult r = evaluate(tree.exprs, e, params);
    if (r.error != EvalError::none) {
      out.error = PatternError::eval;
      out.expr = e;
      out.eval = r;
      return out;
    }
    if (!(r.q.dim == Dim{0, 0}) && !(r.q.dim == Dim{0, 1})) {
      out.error = PatternError::not_angle;
      out.expr = e;
      return out;
    }
    start = r.q.value;
  }
  out.center = center;
  out.radius = radius;
  out.start = start;
  out.count = count;
  // 6. the points, counter-clockwise from the start angle. Each angle comes from its own index, so no
  // rounding error accumulates along the circle.
  out.points.reserve(static_cast<std::size_t>(count));
  const double step = (2.0 * std::numbers::pi) / static_cast<double>(count);
  for (std::uint32_t k = 0; k < count; ++k) {
    const double ang = start + static_cast<double>(k) * step;
    out.points.push_back({center[0] + radius * std::cos(ang), center[1] + radius * std::sin(ang)});
  }
  return out;
}

}  // namespace cad::model
