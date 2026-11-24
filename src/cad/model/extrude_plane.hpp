// Reads the `plane` and `offset` statements of `op extrude` (D-015).
//
// struct PlaneArg; inline read_plane().
//
// A plane is the axis of the extrusion's normal: 0 = YZ (normal +X), 1 = XZ (normal +Y),
// 2 = XY (normal +Z). A profile's two coordinates map onto the other two part axes in x, y, z
// order: XY takes x, y; XZ takes x, z; YZ takes y, z.
//
// XY is the default: with no `plane` statement the axis stays 2, so both statements are optional.
// The plane is a Name from a closed list and the comparison is exact, so "ZX" and "xy" are
// errors rather than synonyms of "XZ" and "XY": one spelling per plane, so two files that mean
// the same plane read the same.
//
// An offset may be negative: it places the plane along its normal, on either side of the part
// origin. A depth or a height is a size and must be positive, which is why op_length tests > 0
// and this does not.
//
// The checks run in the order of the numbered steps below; the first failure ends the call, so a
// file with a bad plane and a bad offset reports the plane. Cost: two scans of the op's
// statements and one evaluation. Reads its inputs only.

#pragma once

#include <cmath>
#include <cstdint>
#include <span>
#include <string_view>

#include "cad/lang/ast.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/eval.hpp"
#include "cad/model/op_args.hpp"
#include "cad/model/params.hpp"

namespace cad::model {

// The `plane` and `offset` statements of one `op extrude`.
// On success error == none, axis the plane's normal, offset the position in millimetres, stmt and
// expr 0 and eval default. On failure axis and offset keep the value reached before the failing
// step (0.0 and axis 2 if the step never set one), stmt the statement to blame, expr the
// expression where a step names one, and eval evaluate's result for error == eval.
struct PlaneArg {
  ArgError error = ArgError::none;
  std::uint8_t axis = 2;
  double offset = 0.0;
  cad::lang::StmtId stmt = 0;
  cad::lang::ExprId expr = 0;
  EvalResult eval{};
};

// The plane and offset of tree.statements[op]. Steps, the first failure ending the call:
//   1. a = find_arg(tree, op, "plane"); duplicate: error duplicate with stmt = a.stmt. missing:
//      no plane statement, the axis stays 2, go to step 2.
//   2. With s = tree.statements[a.stmt]: bad_form (stmt = a.stmt, expr 0) unless
//      s.args.size() == 1, !s.has_value, !s.has_block and the argument is a Name. With
//      name = that Name's text, compared exactly: "XY" gives axis 2, "XZ" axis 1, "YZ" axis 0;
//      any other name is bad_form with stmt = a.stmt and expr = s.args[0].
//   3. o = find_arg(tree, op, "offset"); duplicate: error duplicate with stmt = o.stmt. missing:
//      the offset stays 0.0.
//   4. With s = tree.statements[o.stmt]: bad_form (stmt = o.stmt) unless s.args.size() == 1,
//      !s.has_value and !s.has_block.
//   5. e = s.args[0]; r = evaluate(tree.exprs, e, params): error eval with stmt = o.stmt, expr = e
//      and eval = r.
//   6. l = as_length(r.q, file_factor); if l.error != LengthError::none or !std::isfinite(l.mm):
//      not_length with stmt = o.stmt and expr = e. Otherwise offset = l.mm.
// Steps 4 to 6 are how op_length reads a length, without its "> 0" test.
// Precondition (as in op_length): op and every id reachable from it index the tree's vectors (the
// parser guarantees it) and file_factor is the file units' factor. Not checked.
// Reads tree, params and file_factor only; safe to call from several threads at once.
inline PlaneArg read_plane(const cad::lang::SyntaxTree& tree, cad::lang::StmtId op,
                           std::span<const Param> params, double file_factor) {
  PlaneArg out;
  const ArgStmt a = find_arg(tree, op, "plane");
  if (a.error == ArgError::duplicate) {
    out.error = ArgError::duplicate;
    out.stmt = a.stmt;
    return out;
  }
  if (a.error == ArgError::none) {
    const cad::lang::Statement& s = tree.statements[a.stmt];
    if (s.args.size() != 1 || s.has_value || s.has_block ||
        tree.exprs[s.args[0]].kind != cad::lang::ExprKind::Name) {
      out.error = ArgError::bad_form;
      out.stmt = a.stmt;
      return out;
    }
    const std::string_view name = tree.exprs[s.args[0]].text;
    if (name == "XY") {
      out.axis = 2;
    } else if (name == "XZ") {
      out.axis = 1;
    } else if (name == "YZ") {
      out.axis = 0;
    } else {
      out.error = ArgError::bad_form;
      out.stmt = a.stmt;
      out.expr = s.args[0];
      return out;
    }
  }
  const ArgStmt o = find_arg(tree, op, "offset");
  if (o.error == ArgError::duplicate) {
    out.error = ArgError::duplicate;
    out.stmt = o.stmt;
    return out;
  }
  if (o.error == ArgError::none) {
    const cad::lang::Statement& s = tree.statements[o.stmt];
    if (s.args.size() != 1 || s.has_value || s.has_block) {
      out.error = ArgError::bad_form;
      out.stmt = o.stmt;
      return out;
    }
    const cad::lang::ExprId e = s.args[0];
    const EvalResult r = evaluate(tree.exprs, e, params);
    if (r.error != EvalError::none) {
      out.error = ArgError::eval;
      out.stmt = o.stmt;
      out.expr = e;
      out.eval = r;
      return out;
    }
    const LengthResult l = as_length(r.q, file_factor);
    if (l.error != LengthError::none || !std::isfinite(l.mm)) {
      out.error = ArgError::not_length;
      out.stmt = o.stmt;
      out.expr = e;
      return out;
    }
    out.offset = l.mm;
  }
  return out;
}

}  // namespace cad::model
