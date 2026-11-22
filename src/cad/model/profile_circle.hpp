// profile_circle.hpp — read_circle(): the `profile circle(...)` statement of one op block.
// SPEC §4.2.4 allows the simple profiles `rect`, `circle`, `slot` and `polygon` inline in an op;
// this reads `circle`, the second of them. read_rect (T-124, cad/model/profile.hpp) reads `rect`;
// this is the same reader for a round profile, and using it in the pocket op is a later task.
//
// The statement, as it appears among an op block's direct children (SPEC §0 shows the rect form):
//
//     op pocket "boss_seat" {
//       setup top
//       profile circle(center: (50, 30), diameter: 12)
//       depth 8
//     }
//
// What the values mean: a circle whose centre is `center` and whose diameter `diameter`, the three
// numbers as lengths in millimetres. The centre is a point in the coordinates of the setup's plane —
// which way those coordinates point is the setup's frame, which nothing here knows — and it may be
// zero or negative, because the plane's origin is wherever the setup puts it and a negative
// coordinate is a point on the other side of it. A diameter may not: a circle with diameter 0 is not
// a hole and a negative one is not a circle at all. read_circle only reads what the file says.
//
// Why a diameter and not a radius: a round pocket is specified, measured and cut by its diameter — a
// 12 mm bore, a 12 mm cutter — the same way `hole` names its own `diameter`, so the file needs only
// one way to write the circle and stays canonical.
//
// Why `rect` gives unknown_shape here: each reader knows exactly one shape, and a caller that accepts
// several asks each reader in turn until one takes the statement. unknown_shape is how a reader says
// "not mine", so it must reject every callee that is not its own shape, `rect` included.
//
// Why the checks stop at the first failure, and in this order: one error per call keeps one diagnostic
// per problem (D-004 — same input, same build, one result), and the order is the one a person reading
// the statement left to right reaches — the shape, the argument names, the centre's form, then the
// three lengths as center[0], center[1], diameter, whichever order the two arguments were written in.
// A failure leaves center {0, 0} and diameter 0, so a caller cannot use a value it did not check.
//
// The steps of the function are written above it. Cost: O(statements in the op block) for find_arg,
// plus three evaluations — O(nodes in the three components * params.size()) each. Reads its inputs
// only and allocates nothing beyond its own result, so it is safe to call concurrently on shared
// read-only trees. No tolerance: nothing here compares two doubles for equality.
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <span>

#include "cad/lang/ast.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/eval.hpp"
#include "cad/model/op_args.hpp"
#include "cad/model/profile.hpp"
#include "cad/model/units.hpp"

namespace cad::model {

// On success error == none, center the circle's centre and diameter its diameter in mm, stmt the
// profile statement, expr 0 and eval default. On failure center is {0, 0} and diameter 0, stmt is as
// ProfileError says (the profile statement from bad_form on), expr the node it names (0 for missing,
// duplicate and bad_form) and eval evaluate's result for error == eval.
struct CircleResult {
  ProfileError error = ProfileError::none;
  std::array<double, 2> center{0.0, 0.0};
  double diameter = 0.0;
  cad::lang::StmtId stmt = 0;
  cad::lang::ExprId expr = 0;
  EvalResult eval{};
};

// The op's `profile circle(center: (u, v), diameter: d)` — the profile statement of the op block `op`,
// its three components as millimetres. Steps, the first failure ending the call:
//   1. a = find_arg(tree, op, "profile"); missing or duplicate with a.stmt.
//   2. With s = tree.statements[a.stmt]: bad_form unless s.args.size() == 1, !s.has_value,
//      !s.has_block, the argument c is a Call and c's callee (children[0]) is a Name.
//   3. unknown_shape (expr = c) unless the callee's text is "circle".
//   4. For each argument i in order: name "center" seen for the first time: center is argument i;
//      "diameter" seen for the first time: diameter is argument i; anything else (another name such
//      as "radius", "", a second center or diameter): bad_args (expr = c). Then bad_args (expr = c)
//      unless both were seen. (The value of argument i is c.children[i + 1].)
//   5. The center value first, whatever order the two arguments were written in: not_pair (expr = the
//      value) unless it is a Tuple of exactly 2 children. Then one length at a time, in the order
//      center[0], center[1], diameter, each with e its expression (the two Tuple children, then the
//      diameter's value): r = evaluate(tree.exprs, e, params), error: eval with expr e and eval r;
//      l = as_length(r.q, file_factor), error: not_length with expr e; a center component: not_finite
//      with expr e unless std::isfinite(l.mm); the diameter: not_positive with expr e unless
//      std::isfinite(l.mm) && l.mm > 0.0. The three are kept in locals and stored in the result only
//      when all three succeeded.
// Inputs: tree the parsed file and op the op block's statement id; params the parameters visible to
// the op's expressions, as evaluate takes them; file_factor is file_units' factor, the mm-per-unit of
// the file's units statement, applied to a value written without a unit.
// Precondition: op and every id reachable from it index the tree's vectors (the parser guarantees it);
// file_factor is file_units' factor. Not checked.
// Cost: O(statements in the op block) plus three evaluations. Reads its inputs only.
inline CircleResult read_circle(const cad::lang::SyntaxTree& tree, cad::lang::StmtId op,
                                std::span<const Param> params, double file_factor) {
  CircleResult out;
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
  // 3. only `circle` here
  if (tree.exprs[c.children[0]].text != "circle") {
    out.error = ProfileError::unknown_shape;
    out.expr = s.args[0];
    return out;
  }
  // 4. the two named arguments, once each, in either order
  const std::size_t nargs = c.children.size() - 1;
  std::size_t center_idx = 0;
  std::size_t diameter_idx = 0;
  bool center_seen = false;
  bool diameter_seen = false;
  for (std::size_t i = 0; i < nargs; ++i) {
    const bool named = i < c.arg_names.size();
    const bool is_center = named && c.arg_names[i] == "center";
    const bool is_diameter = named && c.arg_names[i] == "diameter";
    if (is_center) {
      if (center_seen) {
        out.error = ProfileError::bad_args;
        out.expr = s.args[0];
        return out;
      }
      center_seen = true;
      center_idx = i;
    } else if (is_diameter) {
      if (diameter_seen) {
        out.error = ProfileError::bad_args;
        out.expr = s.args[0];
        return out;
      }
      diameter_seen = true;
      diameter_idx = i;
    } else {
      out.error = ProfileError::bad_args;
      out.expr = s.args[0];
      return out;
    }
  }
  if (!center_seen || !diameter_seen) {
    out.error = ProfileError::bad_args;
    out.expr = s.args[0];
    return out;
  }
  // 5. the centre pair's form, then the three lengths; locals so a failure leaves the result zeroed
  const cad::lang::Expr& t = tree.exprs[c.children[center_idx + 1]];
  if (t.kind != cad::lang::ExprKind::Tuple || t.children.size() != 2) {
    out.error = ProfileError::not_pair;
    out.expr = c.children[center_idx + 1];
    return out;
  }
  const auto read_length = [&](cad::lang::ExprId e, bool positive, double& dst) -> bool {
    const EvalResult r = evaluate(tree.exprs, e, params);
    if (r.error != EvalError::none) {
      out.error = ProfileError::eval;
      out.expr = e;
      out.eval = r;
      return false;
    }
    const LengthResult l = as_length(r.q, file_factor);
    if (l.error != LengthError::none) {
      out.error = ProfileError::not_length;
      out.expr = e;
      return false;
    }
    if (!std::isfinite(l.mm) || (positive && !(l.mm > 0.0))) {
      out.error = positive ? ProfileError::not_positive : ProfileError::not_finite;
      out.expr = e;
      return false;
    }
    dst = l.mm;
    return true;
  };
  std::array<double, 2> center{0.0, 0.0};
  double diameter = 0.0;
  if (!read_length(t.children[0], false, center[0])) return out;
  if (!read_length(t.children[1], false, center[1])) return out;
  if (!read_length(c.children[diameter_idx + 1], true, diameter)) return out;
  out.center = center;
  out.diameter = diameter;
  return out;
}

}  // namespace cad::model
