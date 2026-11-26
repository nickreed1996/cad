// run_slot.hpp — run_slot(), the runner for the `op slot` statement: D-028's slot. A slot is cut the way
// it is made — one pass of a round tool of `width` across the part — so the file gives the two points the
// tool's axis runs between instead of a profile:
//
//   op slot "cable" {
//     setup top
//     start (30, 30)
//     end (70, 30)
//     width 6
//     depth 8
//   }
//
// The build dispatches on OpKind::slot and calls this once per op; that build task comes later.
//
// `start` and `end` are the centres of the slot's two round ends — where the tool's axis starts and stops
// — and `width` the tool's diameter. They are read in the setup's profile axes (D-012), start and end by
// op_point and width and depth by op_length, so every length used below is in millimetres. What the op
// leaves is the flat-bottomed pocket slot_pocket already cuts: a straight part between the two points
// closed by a half circle of radius width / 2 at each end.
//
//   start (30, 30) to end (70, 30) with width 6, along the first profile axis:
//
//        .----------------------.        du = |70 - 30| = 40, dv = 0, so along_u
//       /                        \       center = {50, 30}, the midpoint of the two points,
//      |                          |      size   = {46, 6}: the pocket's length is measured over its
//       \                        /                          ends, so it is du + width; its width is
//        `----------------------'                           width, the tool's diameter.
//
// The order of the two points does not matter: the axis test takes std::fabs of the difference and the
// centre is the midpoint, both symmetric in the two points.
//
// The body and the face names are therefore those of the pocket with the equivalent slot profile —
// run_pocket cuts the same recess from the same center and size. A slot named cable appends cable.floor
// first, then one face per wall of the profile: the two planar walls as cable.wall[<side>] and the two
// half-cylinder ends as cable.end[<side>], each <side> the side of the profile it faces. Those are
// slot_roles' roles joined to the op name by recess_names, so every check that reads a slot pocket's
// roles reads a slot's, and the old faces keep their names (the recess appends its faces after them).
//
// Nine steps, the first failure ending the call with the state unchanged; they are written out on the
// function below. Their order — the pattern, the setup, start, end, width, depth, the axis test,
// slot_pocket, the names — is fixed, so a file with two wrong statements always reports the same one.
//
// What is refused, and where each error points:
//   - a patterned op: RunError::count at the op statement;
//   - a setup or an argument the readers refuse: RunError::setup or RunError::argument, with that reader's
//     ArgError, statement and expression;
//   - start and end the same point: RunError::op with op_error = SlotError::no_length. A slot of no length
//     is a hole, not a slot;
//   - a slot running along neither profile axis: RunError::op with op_error = SlotError::skew. This first
//     version cuts a slot along one profile axis only; one at an angle waits for the recess ops to take a
//     skew ring. Both of these point at the `end` statement: the second point is the one that makes the
//     pair wrong;
//   - anything slot_pocket refuses: RunError::recess with its RecessOpError as an integer, at the op
//     statement.
//
// A difference of ctx.tol or less along an axis counts as none: the body's tolerance decides what "the
// same coordinate" is, and the runner keeps no epsilon of its own. The centre is still the midpoint of
// both coordinates as written, so a slot 2 mm off the axis of a part with tol 1e-6 is skew, not along_u.
//
// Cost: slot_pocket's and one copy of the body; the names are the old ones copied with the new appended.
//
// Thread safety: the runner reads the OpContext and the OpRecord and writes only the PartState it is
// given, so one call at a time per part, and two builds of different parts may run in parallel.
#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include "cad/model/op_args.hpp"
#include "cad/model/op_list.hpp"
#include "cad/model/op_point.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/model/run_pocket.hpp"
#include "cad/ops/recess_op.hpp"
#include "cad/ops/roles.hpp"

namespace cad::model {

// Why a slot was refused before the cut (RunResult::op_error under RunError::op). Values fixed.
enum class SlotError : std::uint8_t {
  none,       // 0
  no_length,  // 1  start and end are the same point: that is a hole
  skew,       // 2  the slot runs along neither profile axis (not built yet)
};

// Run a slot op. Inputs: state the part so far, ctx the tree, parameters, file unit factor, setups and
// body tolerance, op the op record (its name the base name of the new faces). start, end, width and
// depth are in the setup's profile axes; every length this returns or passes on is in millimetres. On
// success error == none and state holds the new body and names; on failure error says which step failed
// and state is unchanged. Steps, the first failure ending the call:
//   1. op.pattern: count (stmt = op.stmt).
//   2. s = op_setup(*ctx.tree, op.stmt, ctx.setups); setup (arg = s.error, stmt = s.stmt).
//   3. a = op_point(*ctx.tree, op.stmt, "start", ctx.params, ctx.file_factor); argument (arg, stmt,
//      expr from a).
//   4. b = op_point(..., "end", ...); argument the same way.
//   5. w = op_length(..., "width", ...); argument the same way.
//   6. d = op_length(..., "depth", ...); argument the same way.
//   7. du = std::fabs(b.mm[0] - a.mm[0]), dv = std::fabs(b.mm[1] - a.mm[1]); along_u = du > ctx.tol,
//      along_v = dv > ctx.tol. Neither: op with op_error = SlotError::no_length, stmt = b.stmt. Both:
//      op with op_error = SlotError::skew, stmt = b.stmt.
//   8. center = {0.5 * (a.mm[0] + b.mm[0]), 0.5 * (a.mm[1] + b.mm[1])} and size = {du + w.mm, w.mm}
//      when along_u, {w.mm, dv + w.mm} when along_v;
//      rs = cad::ops::slot_pocket(state.body, ctx.setups[s.index].access, center, size, d.mm, ctx.tol);
//      recess (op_error = static_cast<std::uint8_t>(rs.error), stmt = op.stmt).
//   9. names = recess_names(state.names, op.name, cad::ops::slot_roles(rs.body, rs.topo));
//      state.body = std::move(rs.body), state.names = std::move(names).
// Fields not named above keep their defaults.
inline RunResult run_slot(PartState& state, const OpContext& ctx, const OpRecord& op) {
  RunResult out;
  if (op.pattern) {
    out.error = RunError::count;
    out.stmt = op.stmt;
    return out;
  }
  const SetupRef s = op_setup(*ctx.tree, op.stmt, ctx.setups);
  if (s.error != ArgError::none) {
    out.error = RunError::setup;
    out.arg = s.error;
    out.stmt = s.stmt;
    return out;
  }
  const PointArg a = op_point(*ctx.tree, op.stmt, "start", ctx.params, ctx.file_factor);
  if (a.error != ArgError::none) {
    out.error = RunError::argument;
    out.arg = a.error;
    out.stmt = a.stmt;
    out.expr = a.expr;
    return out;
  }
  const PointArg b = op_point(*ctx.tree, op.stmt, "end", ctx.params, ctx.file_factor);
  if (b.error != ArgError::none) {
    out.error = RunError::argument;
    out.arg = b.error;
    out.stmt = b.stmt;
    out.expr = b.expr;
    return out;
  }
  const LengthArg w = op_length(*ctx.tree, op.stmt, "width", ctx.params, ctx.file_factor);
  if (w.error != ArgError::none) {
    out.error = RunError::argument;
    out.arg = w.error;
    out.stmt = w.stmt;
    out.expr = w.expr;
    return out;
  }
  const LengthArg d = op_length(*ctx.tree, op.stmt, "depth", ctx.params, ctx.file_factor);
  if (d.error != ArgError::none) {
    out.error = RunError::argument;
    out.arg = d.error;
    out.stmt = d.stmt;
    out.expr = d.expr;
    return out;
  }
  const double du = std::fabs(b.mm[0] - a.mm[0]);
  const double dv = std::fabs(b.mm[1] - a.mm[1]);
  const bool along_u = du > ctx.tol;
  const bool along_v = dv > ctx.tol;
  if (!along_u && !along_v) {
    out.error = RunError::op;
    out.op_error = static_cast<std::uint8_t>(SlotError::no_length);
    out.stmt = b.stmt;
    return out;
  }
  if (along_u && along_v) {
    out.error = RunError::op;
    out.op_error = static_cast<std::uint8_t>(SlotError::skew);
    out.stmt = b.stmt;
    return out;
  }
  // The pocket of the equivalent slot profile: the midpoint of the two tool positions, long enough to
  // cover the ends the tool leaves (D-004's fixed formula).
  const std::array<double, 2> center{0.5 * (a.mm[0] + b.mm[0]), 0.5 * (a.mm[1] + b.mm[1])};
  const std::array<double, 2> size{along_u ? du + w.mm : w.mm, along_u ? w.mm : dv + w.mm};
  const cad::ops::RecessOpResult rs =
      cad::ops::slot_pocket(state.body, ctx.setups[s.index].access, center, size, d.mm, ctx.tol);
  if (rs.error != cad::ops::RecessOpError::none) {
    out.error = RunError::recess;
    out.op_error = static_cast<std::uint8_t>(rs.error);
    out.stmt = op.stmt;
    return out;
  }
  std::vector<std::string> names =
      recess_names(state.names, op.name, cad::ops::slot_roles(rs.body, rs.topo));
  state.body = std::move(rs.body);
  state.names = std::move(names);
  return out;
}

}  // namespace cad::model
