// run_fillet.hpp — the runner of `op fillet`: it reads the `edge` and `radius` statements of one op,
// finds the edge the reference names, cuts the round with add_edge_fillet and names the new face
// (D-048, SPEC §0 and §4.3.2). It is run_chamfer (run_edge_break.hpp) with a radius in place of a
// size and no round-rim branch, in a file of its own. The build is wired to it in the next task.
//
//     op fillet "soft" {
//       edge stock.top & stock.side[-Y]
//       radius 5
//     }
//     on a block 100 x 60 x 20: a seventh face "soft.fillet" on a cylinder of radius 5.
//
// The steps. The first failure returns and leaves `state` exactly as it was.
//   1. op.pattern: RunError::count at the op's own statement. The count check belongs to the caller
//      that knows the op name's range; this op has no pattern handling of its own.
//   2. find_arg for `edge`, which must be exactly `edge <expr>` — one argument, no value, no block;
//      RunError::argument.
//   3. op_length for `radius`, in millimetres; RunError::argument.
//   4. resolve_edge on the reference, against the part as it is now; FilletError 1..5.
//   5. add_edge_fillet on a COPY of the body; FilletError 6..12.
//   6. nothing: a fillet carries no process setup, so there is no setup read and no access check.
//   7. wedge_clear on the wedge of material the cut removes, asked of the body as it was BEFORE the
//      cut, with the radius as its size; FilletError::blocked.
//   8. the new face's name at the end of the names, then the body: the copy becomes the part.
//
// What is refused, and where each error points (RunResult::error == RunError::op, op_error = the
// FilletError below): 1..5 from the reference, at the `edge` statement with the failing expression;
// 6..12 from the cut, at the `edge` statement and the reference too, except bad_radius and too_big,
// which point at the `radius` statement and its first argument (0 when it has none) because that is
// the statement the author changes; blocked at the `edge` statement. A patterned op is the one
// refusal under RunError::count, at the op statement; a missing, repeated or misformed `edge` or a
// `radius` that does not read as a length is under RunError::argument, at the statement at fault.
//
// Why one edge, one radius and no setup: `fillet` says what shape the part has, not how a tool made
// it, so it is a neutral op like `chamfer` (D-048, D-033). Nothing indexes ctx.setups here.
//
// Why the chamfer's clearance test: the wedge a chamfer of size `radius` removes contains everything
// the fillet of that radius removes, so a wedge that is clear of every other face makes the fillet
// clear too. It can refuse a fillet that would just have fitted beside a hole; that errs on the safe
// side, since the alternative is cutting into a neighbour.
//
// Why the cut runs on a copy: `blocked` is found in step 7, after the cut, and wedge_clear needs the
// edge as it was before the cut. Working on a copy means a refusal at step 7 leaves the part as it
// was, which is what every runner here promises.
//
// Why the error numbers continue the edge reference's: 1..5 are EdgeRefError's own values, 6..12 are
// EdgeFilletError's values plus 5 (bad_edge 1 -> 6, ..., too_big 7 -> 12) and 13 is this runner's
// own, so one enum names every refusal the build has to print.
//
// The name. add_edge_fillet's fillet is a NEW last face of the copy's `faces`, so step 8 pushes
// "<op name>.fillet" at the end of the names and no other name moves: names.size() grows by one with
// faces.size() and the names stay in face order.
//
// Cost: one copy of the body, plus resolve_edge's edge lookup, add_edge_fillet's cut on the copy and
// one wedge_clear.
//
// Thread safety: reads ctx, op and *ctx.tree, changes only `state`; so one caller at a time per
// PartState, and two builds of different parts may run in parallel.
//
// No hidden tolerance: the only tolerance used is ctx.tol, in millimetres, passed to resolve_edge,
// add_edge_fillet and wedge_clear; no two doubles are compared here (AGENTS.md rule 4).
//
// Includes: <cstdint>, <string>, <utility> and the project headers cad/model/edge_ref.hpp,
// cad/model/op_args.hpp, cad/model/op_list.hpp, cad/model/run_ops.hpp, cad/ops/edge_fillet.hpp,
// cad/ops/wedge_clear.hpp.
#pragma once

#include <cstdint>
#include <string>
#include <utility>

#include "cad/model/edge_ref.hpp"
#include "cad/model/op_args.hpp"
#include "cad/model/op_list.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/ops/edge_fillet.hpp"
#include "cad/ops/wedge_clear.hpp"

namespace cad::model {

// Why `op fillet` was refused (RunResult::op_error under RunError::op). The values are fixed: 1..5
// are EdgeRefError's own values, 6..12 are EdgeFilletError's values plus 5, 13 is this runner's own.
enum class FilletError : std::uint8_t {
  none,          // 0
  not_edge,      // 1  the edge statement's argument is not `a & b`
  unknown_face,  // 2  a side is not the name of a face
  same_face,     // 3  both sides name the same face
  no_edge,       // 4  the two faces do not meet
  many_edges,    // 5  they meet in more than one edge
  bad_edge,      // 6  the edge is not a straight edge
  bad_radius,    // 7  the radius is not greater than the tolerance
  not_planes,    // 8  the edge's two faces are not two plane faces
  not_square,    // 9  the two faces are not at a right angle
  concave,       // 10 an inside corner
  bad_corner,    // 11 an end of the edge is not a plain corner square to the edge
  too_big,       // 12 the radius would use up an end edge
  blocked,       // 13 another face is in the material the fillet removes
};

// Run one `op fillet` (D-048): the steps of this file's header, in that order.
// In: state, the part so far, changed only on success; ctx, the tree (ctx.tree), parameters, file
// factor and tolerance — ctx.tol in millimetres is the only tolerance used, and ctx.setups is not
// read; op, the op record, whose op.name prefixes the new face's name and whose op.stmt is the op's
// own statement. The radius comes from the op's `radius` statement, in millimetres.
// Out: a default RunResult when the fillet was cut — state.body then has one more face, the last one,
// and state.names one more name at the end, op.name + ".fillet". Otherwise RunError::count for a
// patterned op, RunError::argument for a bad `edge` or `radius`, and RunError::op with op_error the
// FilletError and stmt/expr as the header lists. `state` is unchanged on every failure.
// Cost: one copy of the body and one pass over its edges for the lookup, the cut and the clearance
// test. Thread safety: changes only `state`.
inline RunResult run_fillet(PartState& state, const OpContext& ctx, const OpRecord& op) {
  const auto fail = [](FilletError e, cad::lang::StmtId stmt, cad::lang::ExprId expr) {
    RunResult out;
    out.error = RunError::op;
    out.op_error = static_cast<std::uint8_t>(e);
    out.stmt = stmt;
    out.expr = expr;
    return out;
  };

  if (op.pattern) {
    RunResult out;
    out.error = RunError::count;
    out.stmt = op.stmt;
    return out;
  }

  const ArgStmt ea = find_arg(*ctx.tree, op.stmt, "edge");
  if (ea.error != ArgError::none) {
    RunResult out;
    out.error = RunError::argument;
    out.arg = ea.error;
    out.stmt = ea.stmt;
    return out;
  }
  const cad::lang::Statement& es = ctx.tree->statements[ea.stmt];
  if (es.args.size() != 1 || es.has_value || es.has_block) {
    RunResult out;
    out.error = RunError::argument;
    out.arg = ArgError::bad_form;
    out.stmt = ea.stmt;
    return out;
  }
  const cad::lang::ExprId ref_expr = es.args[0];

  const LengthArg radius = op_length(*ctx.tree, op.stmt, "radius", ctx.params, ctx.file_factor);
  if (radius.error != ArgError::none) {
    RunResult out;
    out.error = RunError::argument;
    out.arg = radius.error;
    out.stmt = radius.stmt;
    out.expr = radius.expr;
    return out;
  }

  const EdgeRef ref = resolve_edge(ctx.tree->exprs, ref_expr, state.names, state.body);
  if (ref.error != EdgeRefError::none) {
    return fail(static_cast<FilletError>(static_cast<std::uint8_t>(ref.error)), ea.stmt, ref.expr);
  }

  cad::topo::Body cut = state.body;

  const cad::ops::EdgeFilletBuild fb =
      cad::ops::add_edge_fillet(cut, ref.edge, radius.mm, ctx.tol);
  if (fb.error != cad::ops::EdgeFilletError::none) {
    const auto e = static_cast<FilletError>(static_cast<std::uint8_t>(fb.error) + 5);
    const bool radius_to_blame = fb.error == cad::ops::EdgeFilletError::bad_radius ||
                                 fb.error == cad::ops::EdgeFilletError::too_big;
    if (radius_to_blame) {
      const cad::lang::Statement& rs = ctx.tree->statements[radius.stmt];
      return fail(e, radius.stmt, rs.args.empty() ? 0 : rs.args[0]);
    }
    return fail(e, ea.stmt, ref_expr);
  }

  if (cad::ops::wedge_clear(state.body, ref.edge, radius.mm, ctx.tol).error !=
      cad::ops::WedgeClearError::none) {
    return fail(FilletError::blocked, ea.stmt, ref_expr);
  }

  state.names.push_back(op.name + ".fillet");
  state.body = std::move(cut);
  return RunResult{};
}

}  // namespace cad::model
