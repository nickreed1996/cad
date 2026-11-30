// pattern.hpp — read_grid(): an op's `pattern grid(...)` statement and the points its instances sit
// at. SPEC §0 shows the statement inside the op block of the four holes "mount[1..4]", SPEC §3.4.1
// gives the index order those names are numbered in and SPEC §4.4 the patterns themselves — `grid`
// only in phase 1; every other callee is unknown_pattern until its own task, and skip comes later.
//
// The statement, as it appears among an op block's direct children (SPEC §0):
//
//     op hole "mount[1..4]" {
//       setup top
//       type tapped "M5x0.8"
//       depth 10
//       pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))
//     }
//
// The index order (SPEC §3.4.1): row-major starting at the origin, the first coordinate (u) fastest,
// counted from 1. Instance k is at column i = (k - 1) mod count[0], row j = (k - 1) / count[0], so
//
//     points[k - 1] = {origin[0] + i * pitch[0], origin[1] + j * pitch[1]}
//
// which for the statement above puts mount[1..4] at (10, 10), (90, 10), (10, 50), (90, 50). The two
// coordinates are the profile plane's (u, v) of D-012 — (x, y) under a ±Z setup — and they stay that:
// which way u and v point is the setup's frame, which nothing here knows, so read_grid only reads what
// the file says.
//
// Why the origin may be any finite value but the pitch may not: an origin is a position in the plane,
// and a grid may legitimately start anywhere in it. A pitch is the step from one instance to the next,
// so it must be finite and greater than 0 — 0 would put two instances on one point and a negative step
// would put them on the other side of the origin from where "row-major from the origin, u then v" says
// they are.
//
// Why the counts are whole plain numbers: a count says how many instances there are, so a count with a
// unit on it or a fraction between two whole numbers is a mistake, not a quantity to convert.
// kMaxPatternInstances caps one pattern, so a typo like count: (1000, 1000) reports too_many instead of
// asking for a million holes.
//
// The point formula is written once, in step 7, with static_cast for every count-to-double conversion:
// it uses only correctly rounded operations, so the same inputs give bit-identical points in every
// build (D-004). No tolerance is taken: nothing here compares two doubles for equality.
//
// Why the checks stop at the first failure: one error per call is one diagnostic per problem, and the
// order — the pattern statement, then its form and callee, then the three argument names, then origin,
// pitch and count in that order whatever order they were written in, then the instance limit — is the
// one a person reading the statement left to right reaches. A failure leaves origin, pitch and count
// zero and points empty, so a caller cannot use a value it did not check.
//
// The steps of the function are written above it. Cost: O(statements in the op block) for find_arg,
// plus six evaluations, plus O(instances) for the points. Reads its inputs only, so it is safe to call
// concurrently on shared read-only trees.
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "cad/lang/ast.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/eval.hpp"
#include "cad/model/op_args.hpp"
#include "cad/model/units.hpp"

namespace cad::model {

// The most instances one pattern may make.
inline constexpr std::uint32_t kMaxPatternInstances = 10000;

// Why read_grid failed. none on success.
enum class PatternError : std::uint8_t {
  none,
  missing,          // no pattern statement among the op block's direct children (stmt = the op)
  duplicate,        // a second pattern statement (stmt = the second)
  bad_form,         // not exactly `pattern <Call>` with a Name as callee
  unknown_pattern,  // the callee is not `grid` (expr = the call)
  bad_args,         // not exactly `origin:`, `pitch:` and `count:`, once each (expr = the call)
  not_pair,         // a value is not a Tuple of exactly 2 (expr = that value)
  eval,             // evaluate failed on a component (expr = the component, eval = evaluate's result)
  not_length,       // an origin or pitch component is neither a plain number nor a length (expr = it)
  not_finite,       // an origin component in mm is not finite (expr = it)
  not_positive,     // a pitch component in mm is not finite and > 0 (expr = it)
  not_count,        // a count component is not a whole plain number from 1 to kMaxPatternInstances
  too_many,         // count[0] * count[1] > kMaxPatternInstances (expr = the count pair)
  not_angle,        // a start angle is neither a plain number nor an angle (expr = it)
  not_index,        // a skip element is not a whole plain number in the op name's range (expr = it)
  repeated,         // a skip element names an instance an earlier element named (expr = it)
  all_skipped,      // the skip list names every instance of the range (expr = the list)
  not_sketch,       // along_curve: the first argument is not `sketch(<Name>)` (expr = that argument)
  unknown_sketch,   // along_curve: no sketch of that name above the op (expr = the name)
  sketch_failed,    // along_curve: the sketch does not solve (expr = the name)
  not_a_path,       // along_curve: its elements are not one open chain or one closed loop (expr = the name)
  bad_path,         // along_curve: path_points refuses the path, an element too short or a bad arc (expr = the name)
};

// On success error == none: origin and pitch in mm, count, points (count[0] * count[1] of them, in
// index order: points[k - 1] is instance k), stmt the pattern statement, expr 0 and eval default. On
// failure origin, pitch and count are zero and points is empty, stmt is as PatternError says (the
// pattern statement from bad_form on), expr the node it names (0 for missing, duplicate and bad_form)
// and eval evaluate's result for error == eval.
struct GridResult {
  PatternError error = PatternError::none;
  std::array<double, 2> origin{0.0, 0.0};
  std::array<double, 2> pitch{0.0, 0.0};
  std::array<std::uint32_t, 2> count{0, 0};
  std::vector<std::array<double, 2>> points;
  cad::lang::StmtId stmt = 0;
  cad::lang::ExprId expr = 0;
  EvalResult eval{};
};

// The op's `pattern grid(origin: (u, v), pitch: (pu, pv), count: (nu, nv))` — the pattern statement of
// the op block `op`, its six components and the instance points they make. Steps, the first failure
// ending the call:
//   1. a = find_arg(tree, op, "pattern"); missing or duplicate with a.stmt.
//   2. With s = tree.statements[a.stmt]: bad_form unless s.args.size() == 1, !s.has_value,
//      !s.has_block, the argument c is a Call and c's callee (children[0]) is a Name.
//   3. unknown_pattern (expr = c) unless the callee's text is "grid".
//   4. For each argument i in order: its name is "origin", "pitch" or "count" not seen before, and that
//      value is argument i (c.children[i + 1]); anything else (another name, "", a repeat): bad_args
//      (expr = c). Then bad_args (expr = c) unless all three were seen.
//   5. The origin, then the pitch, then the count value (whatever order they were written in):
//      not_pair (expr = the value) unless it is a Tuple with exactly 2 children. For each child e in
//      order: r = evaluate(tree.exprs, e, params); error: eval with expr e and eval r. Then:
//      origin: l = as_length(r.q, file_factor), error not_length; not_finite unless std::isfinite(l.mm);
//      pitch:  l = as_length(r.q, file_factor), error not_length; not_positive unless
//              std::isfinite(l.mm) && l.mm > 0.0;
//      count:  x = r.q.value; not_count unless r.q.dim == Dim{0, 0}, x >= 1.0,
//              x <= static_cast<double>(kMaxPatternInstances) and !(std::floor(x) < x); the count is
//              static_cast<std::uint32_t>(x).
//      (every error here with expr e).
//   6. too_many (expr = the count pair) when std::uint64_t(count[0]) * count[1] > kMaxPatternInstances.
//   7. points: for j = 0 .. count[1] - 1, for i = 0 .. count[0] - 1 (i fastest):
//      {origin[0] + static_cast<double>(i) * pitch[0], origin[1] + static_cast<double>(j) * pitch[1]}
//      — exactly this expression, so every build gives the same bits (D-004).
// Inputs: tree the parsed file and op the op block's statement id; params the parameters visible to the
// op's expressions, as evaluate takes them; file_factor is file_units' factor, the mm-per-unit of the
// file's units statement, applied to a component written without a unit.
// Precondition: op and every id reachable from it index the tree's vectors (the parser guarantees it);
// file_factor is file_units' factor. Not checked.
// Cost: O(statements in the op block) plus six evaluations plus O(instances). Reads its inputs only.
inline GridResult read_grid(const cad::lang::SyntaxTree& tree, cad::lang::StmtId op,
                            std::span<const Param> params, double file_factor) {
  GridResult out;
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
  // 3. the callee is `grid`.
  if (tree.exprs[c.children[0]].text != "grid") {
    out.error = PatternError::unknown_pattern;
    out.expr = cid;
    return out;
  }
  // 4. exactly origin:, pitch: and count:, once each, each naming its argument.
  cad::lang::ExprId vals[3] = {0, 0, 0};
  bool seen[3] = {false, false, false};
  for (std::size_t i = 1; i < c.children.size(); ++i) {
    const std::size_t arg = i - 1;
    const bool has_name = arg < c.arg_names.size();
    int slot = -1;
    if (has_name && c.arg_names[arg] == "origin") slot = 0;
    else if (has_name && c.arg_names[arg] == "pitch") slot = 1;
    else if (has_name && c.arg_names[arg] == "count") slot = 2;
    if (slot < 0 || seen[slot]) {
      out.error = PatternError::bad_args;
      out.expr = cid;
      return out;
    }
    seen[slot] = true;
    vals[slot] = c.children[i];
  }
  if (!seen[0] || !seen[1] || !seen[2]) {
    out.error = PatternError::bad_args;
    out.expr = cid;
    return out;
  }
  // 5. origin, then pitch, then count: two components each, in that order. The values stay local until
  // step 6 passes, so a failure leaves them zero.
  std::array<double, 2> origin{};
  std::array<double, 2> pitch{};
  std::array<std::uint32_t, 2> count{};
  for (std::size_t k = 0; k < 3; ++k) {
    const cad::lang::Expr& t = tree.exprs[vals[k]];
    if (t.kind != cad::lang::ExprKind::Tuple || t.children.size() != 2) {
      out.error = PatternError::not_pair;
      out.expr = vals[k];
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
      if (k == 2) {
        const double x = r.q.value;
        if (!(r.q.dim == Dim{0, 0}) || !(x >= 1.0) ||
            !(x <= static_cast<double>(kMaxPatternInstances)) || std::floor(x) < x) {
          out.error = PatternError::not_count;
          out.expr = e;
          return out;
        }
        count[j] = static_cast<std::uint32_t>(x);
        continue;
      }
      const LengthResult l = as_length(r.q, file_factor);
      if (l.error != LengthError::none) {
        out.error = PatternError::not_length;
        out.expr = e;
        return out;
      }
      if (k == 0) {
        if (!std::isfinite(l.mm)) {
          out.error = PatternError::not_finite;
          out.expr = e;
          return out;
        }
        origin[j] = l.mm;
      } else {
        if (!(std::isfinite(l.mm) && l.mm > 0.0)) {
          out.error = PatternError::not_positive;
          out.expr = e;
          return out;
        }
        pitch[j] = l.mm;
      }
    }
  }
  // 6. the instance limit.
  if (static_cast<std::uint64_t>(count[0]) * static_cast<std::uint64_t>(count[1]) >
      kMaxPatternInstances) {
    out.error = PatternError::too_many;
    out.expr = vals[2];
    return out;
  }
  out.origin = origin;
  out.pitch = pitch;
  out.count = count;
  // 7. the points, row-major with the first coordinate fastest.
  const std::size_t n = static_cast<std::size_t>(out.count[0]) * static_cast<std::size_t>(out.count[1]);
  out.points.reserve(n);
  for (std::uint32_t j = 0; j < out.count[1]; ++j) {
    for (std::uint32_t i = 0; i < out.count[0]; ++i) {
      out.points.push_back({out.origin[0] + static_cast<double>(i) * out.pitch[0],
                            out.origin[1] + static_cast<double>(j) * out.pitch[1]});
    }
  }
  return out;
}

}  // namespace cad::model
