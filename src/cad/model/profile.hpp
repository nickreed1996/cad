// profile.hpp — read_rect(): the `profile rect(...)` statement of one op block. SPEC §0 shows
// the statement inside the pocket op that cuts it, SPEC §4.2.4 allows the simple profiles `rect`,
// `circle`, `slot` and `polygon` inline in an op; phase 1 reads `rect` only — every other callee is
// unknown_shape until its own task.
//
// The statement, as it appears among an op block's direct children (SPEC §0):
//
//     op pocket "cable_slot" {
//       setup top
//       profile rect(center: (50, 30), size: (40, 12))
//       depth 8
//     }
//
// What the values mean: a rectangle whose centre is `center` and whose extents are `size`, the four
// numbers as lengths in millimetres. The polygon a pocket cuts from it is centre ± size / 2 in the two
// coordinates of the setup's plane; which way those coordinates point is the setup's frame, which
// nothing here knows, so the pocket op (a later task) is what decides the frame and turns these values
// into points. read_rect only reads what the file says.
//
// Why the arguments are named and may come in either order: the SPEC writes them named, and the names
// are what say which pair is the centre and which the size, so the order they are written in cannot
// change the rectangle. Each name MUST appear exactly once and no other argument is allowed: `center`
// twice would give the rectangle two centres, and a positional pair leaves the file saying only "two
// numbers" — a file that swaps them by accident is then indistinguishable from one that meant it.
//
// Why every component goes through evaluate and then as_length, the way op_length (T-122) does it:
// `size: (40, 12)`, `size: (w, h)` and `center: (u, 30mm - v)` then mean the same as they do anywhere
// else — units written on a number are converted to millimetres, a plain number is in the file's unit,
// and a parameter that changes changes the rectangle. A centre may be zero or negative: it is a
// position in the setup plane, and the plane's origin is wherever the setup puts it, so a negative
// coordinate is a point on the other side of it. A size may not: an extent of 0 gives a rectangle with
// no area and a negative extent is not a rectangle at all — the polygon it describes is inside out.
//
// Why the checks stop at the first failure and check the whole centre before the size's form: one
// error per call is one diagnostic per problem (D-004 — same input, same build, one result), and the
// order is the one a person reading the statement left to right reaches. A failure leaves center and
// size {0, 0}, so a caller cannot use a value it did not check.
//
// The steps of the function are written above it. Cost: O(statements in the op block) for find_arg,
// plus four evaluations — O(nodes in the four components * params.size()) each. Reads its inputs only
// and allocates nothing beyond its own result, so it is safe to call concurrently on shared read-only
// trees. No tolerance: nothing here compares two doubles for equality.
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

// Why read_rect failed. none on success.
enum class ProfileError : std::uint8_t {
  none,
  missing,        // no profile statement among the op block's direct children (stmt = the op)
  duplicate,      // a second profile statement (stmt = the second)
  bad_form,       // not exactly `profile <Call>` with a Name as callee
  unknown_shape,  // the callee is not `rect` (expr = the call)
  bad_args,       // the arguments are not exactly `center:` and `size:`, once each (expr = the call)
  not_pair,       // the value of center or size is not a Tuple of exactly 2 (expr = that value)
  eval,           // evaluate failed on a component (expr = the component, eval = evaluate's result)
  not_length,     // a component is neither a plain number nor a length (expr = the component)
  not_finite,     // a center component in mm is not finite (expr = the component)
  not_positive,   // a size component in mm is not finite and > 0 (expr = the component)
};

// On success error == none, center and size the rectangle's values in mm (index 0 the first component
// as written, 1 the second), stmt the profile statement, expr 0 and eval default. On failure center and
// size are {0, 0}, stmt is as ProfileError says (the profile statement from bad_form on), expr the node
// it names (0 for missing, duplicate and bad_form) and eval evaluate's result for error == eval.
struct RectResult {
  ProfileError error = ProfileError::none;
  std::array<double, 2> center{0.0, 0.0};
  std::array<double, 2> size{0.0, 0.0};
  cad::lang::StmtId stmt = 0;
  cad::lang::ExprId expr = 0;
  EvalResult eval{};
};

// The op's `profile rect(center: (u, v), size: (w, h))` — the profile statement of the op block `op`,
// its four components as millimetres. Steps, the first failure ending the call:
//   1. a = find_arg(tree, op, "profile"); missing or duplicate with a.stmt.
//   2. With s = tree.statements[a.stmt]: bad_form unless s.args.size() == 1, !s.has_value,
//      !s.has_block, the argument c is a Call and c's callee (children[0]) is a Name.
//   3. unknown_shape (expr = c) unless the callee's text is "rect".
//   4. For each argument i in order: name "center" seen for the first time: center is argument i;
//      "size" seen for the first time: size is argument i; anything else (another name, "", a second
//      center or size): bad_args (expr = c). Then bad_args (expr = c) unless both were seen. (The
//      value of argument i is c.children[i + 1].)
//   5. The center value, then the size value (whatever order they were written in): not_pair (expr =
//      the value) unless it is a Tuple of exactly 2 children. For each child e in order:
//      r = evaluate(tree.exprs, e, params), error: eval with expr e and eval r; l = as_length(r.q,
//      file_factor), error: not_length with expr e. Center: not_finite with expr e unless
//      std::isfinite(l.mm). Size: not_positive with expr e unless std::isfinite(l.mm) && l.mm > 0.0.
//      Store l.mm.
// So the whole center is read (form and both components) before the size's form is looked at.
// Inputs: tree the parsed file and op the op block's statement id; params the parameters visible to the
// op's expressions, as evaluate takes them; file_factor is file_units' factor, the mm-per-unit of the
// file's units statement, applied to a component written without a unit.
// Precondition: op and every id reachable from it index the tree's vectors (the parser guarantees it);
// file_factor is file_units' factor. Not checked.
// Cost: O(statements in the op block) plus four evaluations. Reads its inputs only.
inline RectResult read_rect(const cad::lang::SyntaxTree& tree, cad::lang::StmtId op,
                            std::span<const Param> params, double file_factor) {
  RectResult out;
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
  // 3. only `rect` for now
  if (tree.exprs[c.children[0]].text != "rect") {
    out.error = ProfileError::unknown_shape;
    out.expr = s.args[0];
    return out;
  }
  // 4. the two named arguments, once each, in either order
  const std::size_t nargs = c.children.size() - 1;
  std::size_t center_idx = 0;
  std::size_t size_idx = 0;
  bool center_seen = false;
  bool size_seen = false;
  for (std::size_t i = 0; i < nargs; ++i) {
    const bool named = i < c.arg_names.size();
    const bool is_center = named && c.arg_names[i] == "center";
    const bool is_size = named && c.arg_names[i] == "size";
    if (is_center) {
      if (center_seen) {
        out.error = ProfileError::bad_args;
        out.expr = s.args[0];
        return out;
      }
      center_seen = true;
      center_idx = i;
    } else if (is_size) {
      if (size_seen) {
        out.error = ProfileError::bad_args;
        out.expr = s.args[0];
        return out;
      }
      size_seen = true;
      size_idx = i;
    } else {
      out.error = ProfileError::bad_args;
      out.expr = s.args[0];
      return out;
    }
  }
  if (!center_seen || !size_seen) {
    out.error = ProfileError::bad_args;
    out.expr = s.args[0];
    return out;
  }
  // 5. the two pairs, center first; a local array so a failure leaves {0, 0}
  const auto read_pair = [&](cad::lang::ExprId value, bool positive,
                             std::array<double, 2>& dst) -> bool {
    const cad::lang::Expr& t = tree.exprs[value];
    if (t.kind != cad::lang::ExprKind::Tuple || t.children.size() != 2) {
      out.error = ProfileError::not_pair;
      out.expr = value;
      return false;
    }
    for (std::size_t j = 0; j < 2; ++j) {
      const cad::lang::ExprId e = t.children[j];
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
      dst[j] = l.mm;
    }
    return true;
  };
  std::array<double, 2> center{0.0, 0.0};
  std::array<double, 2> size{0.0, 0.0};
  if (!read_pair(c.children[center_idx + 1], false, center)) return out;
  if (!read_pair(c.children[size_idx + 1], true, size)) return out;
  out.center = center;
  out.size = size;
  return out;
}

}  // namespace cad::model
