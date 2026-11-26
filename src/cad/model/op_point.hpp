// op_point.hpp — reads the one argument of an op statement when that argument is a pair of lengths.
// `op slot` (D-028) is written with two points:
//
//     op slot "channel" {
//       start (30, 30)
//       end (70, 30)
//     }
//
// A point is two lengths in the setup's profile axes (D-012). A coordinate may be negative or zero, so
// unlike op_length nothing asks for > 0. What comes back is always millimetres, the kernel's only length
// unit: a coordinate written without a unit is a plain number in the file's unit and file_factor turns it
// into millimetres; a coordinate with a length unit is already in millimetres.
//
// The form is judged before any coordinate is evaluated. bad_form covers every shape that is not one
// pair: no argument, two arguments, a single value, a triple, a list `[1, 2]`, a call. `!s.has_value` is
// a guard, as in op_length: the parser gives a statement written `start = ...` no args, so the size test
// already refuses it. Only direct children of the op block are searched (find_arg).
//
// A coordinate that is finite in the file's unit can be infinite in millimetres (`1e308` in a file with
// `units in`). That is reported as not_length — it is not a usable length — and not with a new
// enumerator, so ArgError and every table of its names stay as they are.
//
// The first failure ends the call and is the only error reported. Cost: O(statements in the op block) for
// find_arg plus two evaluations. Reads its inputs only, so it is safe to call concurrently on shared
// read-only trees. No tolerance: nothing here compares two doubles for equality.
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <span>
#include <string_view>

#include "cad/lang/ast.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/eval.hpp"
#include "cad/model/op_args.hpp"
#include "cad/model/params.hpp"
#include "cad/model/units.hpp"

namespace cad::model {

// On success error == none, mm the two coordinates in millimetres (index 0 the first as
// written), stmt the keyword's statement, expr 0 and eval default. On failure mm is {0, 0},
// stmt as below, expr the coordinate that is wrong for eval and not_length (0 otherwise) and
// eval evaluate's result for error == eval (default otherwise).
struct PointArg {
  ArgError error = ArgError::none;
  std::array<double, 2> mm{0.0, 0.0};
  cad::lang::StmtId stmt = 0;
  cad::lang::ExprId expr = 0;
  EvalResult eval{};
};

// The direct child of tree.statements[op].body whose keyword is `keyword`, read as a pair of lengths.
// Inputs: tree and op a statement of it, keyword the statement's keyword, params the parameters an
// expression may name, file_factor file_units' factor. Steps, the first failure ending the call:
//   1. a = find_arg(tree, op, keyword); stmt = a.stmt from here on; its error (missing, duplicate).
//   2. With s = tree.statements[a.stmt]: bad_form unless s.args.size() == 1, !s.has_value and
//      !s.has_block.
//   3. With t = tree.exprs[s.args[0]]: bad_form unless t is a Tuple with exactly 2 children.
//   4. For each child e, the first then the second: r = evaluate(tree.exprs, e, params); error: eval
//      with expr e and eval r. l = as_length(r.q, file_factor); error, or !std::isfinite(l.mm):
//      not_length with expr e.
//   5. Only when both were read: mm = the two values.
// Precondition: op and every id reachable from it index the tree's vectors (the parser guarantees it);
// file_factor is file_units' factor. Not checked.
inline PointArg op_point(const cad::lang::SyntaxTree& tree, cad::lang::StmtId op,
                         std::string_view keyword, std::span<const Param> params,
                         double file_factor) {
  const ArgStmt a = find_arg(tree, op, keyword);
  PointArg out;
  out.stmt = a.stmt;
  if (a.error != ArgError::none) {
    out.error = a.error;
    return out;
  }
  const cad::lang::Statement& s = tree.statements[a.stmt];
  if (s.args.size() != 1 || s.has_value || s.has_block) {
    out.error = ArgError::bad_form;
    return out;
  }
  const cad::lang::Expr& t = tree.exprs[s.args[0]];
  if (t.kind != cad::lang::ExprKind::Tuple || t.children.size() != 2) {
    out.error = ArgError::bad_form;
    return out;
  }
  std::array<double, 2> values{0.0, 0.0};
  for (std::size_t i = 0; i < values.size(); ++i) {
    const cad::lang::ExprId e = t.children[i];
    const EvalResult r = evaluate(tree.exprs, e, params);
    if (r.error != EvalError::none) {
      out.error = ArgError::eval;
      out.expr = e;
      out.eval = r;
      return out;
    }
    const LengthResult l = as_length(r.q, file_factor);
    if (l.error != LengthError::none || !std::isfinite(l.mm)) {
      out.error = ArgError::not_length;
      out.expr = e;
      return out;
    }
    values[i] = l.mm;
  }
  out.mm = values;
  return out;
}

}  // namespace cad::model
