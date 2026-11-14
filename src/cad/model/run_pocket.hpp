// run_pocket.hpp — run_pocket(), the runner for the pocket op: SPEC §0's cable_slot and SPEC §4's
// pocket. The op block:
//
//   op pocket "cable_slot" {
//     setup top
//     profile rect(center: (50, 30), size: (40, 12))
//     depth 8
//     corner_radius 3
//   }
//
// The build dispatches on OpKind::pocket and calls this once per op; that build task comes later.
//
// Two paths, because the corners decide the method. Without corner_radius the pocket has square
// corners: pocket (T-125) subtracts a box tool with the planar boolean, and its result is named like
// any boolean op — carry_names and split_names through name_boolean_result (run_ops.hpp). With
// corner_radius the two corner walls of each corner are cylindrical, which the planar boolean cannot
// cut, so rounded_pocket (T-133) builds the faces with the Euler operators instead. That is a recess,
// and a recess works only for a profile lying strictly inside one planar face of the body
// (docs/algorithms/recess.md): a rounded pocket that would cross an edge is refused, not approximated.
//
// Why `corner_radius 0` is an error rather than a way to write square corners: op_length accepts only
// a finite length > 0, so there is one way to say square corners — leave the statement out. Only a
// missing corner_radius statement selects the square path; every other corner_radius error is
// reported.
//
// The arguments are read in a fixed order — setup, profile, depth, corner_radius — and the first
// failure ends the call with the state unchanged, reported with the statement that caused it (and the
// expression, for a profile component or an argument). The op's own failure is reported against the
// op statement, with its error enum as an integer: PocketError for the square path under
// RunError::op, RecessOpError for the rounded one under RunError::recess.
//
// Why a recess's names need no carry or split step: the Euler operators append the recess's faces
// after the body's old ones, so every old face keeps its index and therefore its name, and the face
// cut into gains a hole loop but is not cut into pieces, which is the one case where a face keeps its
// name unchanged (docs/algorithms/naming.md, "Splits"). The new faces are named
// <op name> + "." + <role> from recess_roles (T-135), whose entries for the appended faces come after
// the old faces' indices.
//
// On the bracket, after top_face, a pocket named cable_slot leaves the six names of the milled stock
// and appends cable_slot.floor, cable_slot.wall[-Y], cable_slot.corner[+X-Y], cable_slot.wall[+X], ...
// (the role table of docs/algorithms/naming.md, SPEC §3.1).
//
// Cost: the op's own (pocket's or rounded_pocket's) plus recess_roles' one pass over the op's floor
// and wall lists, with one curve point per cylindrical wall. The square path adds
// name_boolean_result's cost — two face_neighbours calls and the two naming passes (run_ops.hpp);
// the rounded path only copies the old names and appends the new ones.
//
// Thread safety: reads the OpContext and the OpRecord and writes only the PartState it is given, and
// the naming helpers read their inputs only, so two builds of different parts may run in parallel.
#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "cad/math/vec3.hpp"
#include "cad/model/op_args.hpp"
#include "cad/model/op_list.hpp"
#include "cad/model/profile.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/ops/face_mill.hpp"
#include "cad/ops/pocket.hpp"
#include "cad/ops/recess_op.hpp"
#include "cad/ops/roles.hpp"

namespace cad::model {

// The names after a recess: out = before (copied, in order), then for f = before.size(), ...,
// roles.size() - 1: out.push_back(op_name + "." + roles[f]). (Roles of the old faces, f <
// before.size(), are ignored; roles shorter than before gives before unchanged.)
//
// before is the part's names before the op and roles recess_roles' list for the body after it, so
// the entries at f >= before.size() are the roles of the appended faces. Reads its inputs only.
inline std::vector<std::string> recess_names(std::span<const std::string> before,
                                             std::string_view op_name,
                                             std::span<const std::string> roles) {
  std::vector<std::string> out(before.begin(), before.end());
  for (std::size_t f = out.size(); f < roles.size(); ++f) {
    std::string name;
    name += op_name;
    name += '.';
    name += roles[f];
    out.push_back(std::move(name));
  }
  return out;
}

// Run a pocket op: the boolean pocket with square corners when the op has no corner_radius statement,
// rounded_pocket when it has one. Inputs: state the part so far, ctx the tree, parameters, file unit
// factor, setups and body tolerance, op the op record (its name the base name of the new faces). On
// success error == none and state holds the new body and the new names; on failure error says which
// step failed and state is unchanged. Steps, the first failure ending the call:
//   1. s = op_setup(*ctx.tree, op.stmt, ctx.setups); setup unless none (arg = s.error, stmt = s.stmt).
//   2. rect = read_rect(*ctx.tree, op.stmt, ctx.params, ctx.file_factor); profile unless none
//      (profile = rect.error, stmt = rect.stmt, expr = rect.expr).
//   3. d = op_length(*ctx.tree, op.stmt, "depth", ctx.params, ctx.file_factor); argument unless none
//      (arg, stmt, expr from d).
//   4. cr = op_length(*ctx.tree, op.stmt, "corner_radius", ctx.params, ctx.file_factor); argument
//      unless cr.error is none or missing (arg, stmt, expr from cr). (So `corner_radius 0` is an
//      error: leave the statement out for square corners.)
//   5. access = ctx.setups[s.index].access.
//   6. cr.error == missing (square corners):
//        r = cad::ops::pocket(state.body, access, rect.center, rect.size, d.mm, ctx.tol); op unless
//        none (op_error = static_cast<std::uint8_t>(r.error), stmt = op.stmt);
//        c = name_boolean_result(state, r.body, r.source, prefixed(op.name, pocket_tool_names(r)));
//        names unless c.error == none (carry = c.error, stmt = op.stmt);
//        state.body = std::move(r.body); state.names = std::move(c.names).
//   7. Otherwise (rounded corners):
//        r = cad::ops::rounded_pocket(state.body, access, rect.center, rect.size, cr.mm, d.mm,
//        ctx.tol); recess unless none (op_error = static_cast<std::uint8_t>(r.error), stmt = op.stmt);
//        axis from cad::ops::detail::access_axis(access, axis, positive) (it holds: rounded_pocket
//        checked it); names = recess_names(state.names, op.name, recess_roles(r.body, r.topo, axis,
//        false)); state.body = std::move(r.body); state.names = std::move(names).
// Fields not named above keep their defaults.
inline RunResult run_pocket(PartState& state, const OpContext& ctx, const OpRecord& op) {
  RunResult out;
  // 1. the setup.
  const SetupRef s = op_setup(*ctx.tree, op.stmt, ctx.setups);
  if (s.error != ArgError::none) {
    out.error = RunError::setup;
    out.arg = s.error;
    out.stmt = s.stmt;
    return out;
  }
  // 2. the profile.
  const RectResult rect = read_rect(*ctx.tree, op.stmt, ctx.params, ctx.file_factor);
  if (rect.error != ProfileError::none) {
    out.error = RunError::profile;
    out.profile = rect.error;
    out.stmt = rect.stmt;
    out.expr = rect.expr;
    return out;
  }
  // 3. the depth.
  const LengthArg d = op_length(*ctx.tree, op.stmt, "depth", ctx.params, ctx.file_factor);
  if (d.error != ArgError::none) {
    out.error = RunError::argument;
    out.arg = d.error;
    out.stmt = d.stmt;
    out.expr = d.expr;
    return out;
  }
  // 4. the corner radius: only a missing statement means square corners.
  const LengthArg cr = op_length(*ctx.tree, op.stmt, "corner_radius", ctx.params, ctx.file_factor);
  if (cr.error != ArgError::none && cr.error != ArgError::missing) {
    out.error = RunError::argument;
    out.arg = cr.error;
    out.stmt = cr.stmt;
    out.expr = cr.expr;
    return out;
  }
  // 5. the access direction of the op's setup.
  const cad::math::Vec3 access = ctx.setups[s.index].access;
  if (cr.error == ArgError::missing) {
    // 6. square corners: the boolean pocket, named like a boolean op.
    const cad::ops::PocketResult r =
        cad::ops::pocket(state.body, access, rect.center, rect.size, d.mm, ctx.tol);
    if (r.error != cad::ops::PocketError::none) {
      out.error = RunError::op;
      out.op_error = static_cast<std::uint8_t>(r.error);
      out.stmt = op.stmt;
      return out;
    }
    cad::naming::CarryResult c =
        name_boolean_result(state, r.body, r.source,
                            prefixed(op.name, cad::ops::pocket_tool_names(r)));
    if (c.error != cad::naming::CarryError::none) {
      out.error = RunError::names;
      out.carry = c.error;
      out.stmt = op.stmt;
      return out;
    }
    state.body = std::move(r.body);
    state.names = std::move(c.names);
    return out;
  }
  // 7. rounded corners: the recess, whose old faces keep their names.
  const cad::ops::RecessOpResult r = cad::ops::rounded_pocket(state.body, access, rect.center,
                                                              rect.size, cr.mm, d.mm, ctx.tol);
  if (r.error != cad::ops::RecessOpError::none) {
    out.error = RunError::recess;
    out.op_error = static_cast<std::uint8_t>(r.error);
    out.stmt = op.stmt;
    return out;
  }
  std::uint8_t axis = 0;
  bool positive = false;
  (void)cad::ops::detail::access_axis(access, axis, positive);
  std::vector<std::string> names = recess_names(
      state.names, op.name, cad::ops::recess_roles(r.body, r.topo, axis, false));
  state.body = std::move(r.body);
  state.names = std::move(names);
  return out;
}

}  // namespace cad::model
