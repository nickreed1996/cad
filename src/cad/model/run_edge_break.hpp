// run_edge_break.hpp — the runner of `op edge_break`: it reads one edge_break op's statements and
// chamfers the round edge the op names (D-027, SPEC §0 and §4.3.2).
//
// What the op does. One statement of a part file:
//
//     op edge_break "deburr" {
//       setup top
//       edge m.bore & stock.top
//       size 0.5
//     }
//
// cuts a 45 degree chamfer with `size` long legs into the one edge that the two face names in the
// `edge` statement stand for — the mouth of a hole, the end of a boss, the outer rim of a shoulder.
// The three parts are already there: resolve_edge finds the edge a reference names (edge_ref.hpp),
// add_rim_chamfer cuts the chamfer (rim_chamfer.hpp) and ring_clear says whether the material the
// chamfer removes is clear of every other face (ring_clear.hpp). This file is the runner that reads
// the statements and calls them in the order below; the first failure returns and leaves `state`
// exactly as it was.
//
// The steps:
//   1. a patterned edge_break is refused with RunError::count: the count check belongs to the caller
//      that knows the op name's range, and this op has no pattern handling of its own.
//   2. op_setup for `setup <name>`; RunError::setup.
//   3. find_arg for `edge`, which must be exactly `edge <expr>`; RunError::argument.
//   4. op_length for `size`, in millimetres; RunError::argument.
//   5. resolve_edge on the reference, against the part as it is now; EdgeBreakError 1..5.
//   6. add_rim_chamfer on a COPY of the body; EdgeBreakError 6..11.
//   7. the rim as it was, read from state.body: the plane's outward normal, the rim's circle (centre
//      and radius) and whether the wall's face was reversed (a hole).
//   8. the setup must look straight at the plane face; EdgeBreakError::wrong_side.
//   9. ring_clear on the ring of material the chamfer removes, skipping the two faces it changes;
//      EdgeBreakError::blocked.
//  10. the names, then the body: the copy becomes the part.
//
// Why the cut is tried on a copy: add_rim_chamfer is what proves the edge is a rim at all, and the
// clearance test needs the rim as it was before the cut — after it, the circle has the chamfer's new
// radius and the wall has moved. A refusal after step 6 therefore leaves the part untouched, which
// is what every runner here promises.
//
// The names. add_rim_chamfer keeps the rim on the cylinder's old face, so that face index becomes the
// chamfer's cone and takes the name "<op name>.chamfer"; the wall is a new face at the end of
// `faces` and takes the name the wall had, because it is still the same wall, shorter by `size`.
// names.size() == body.faces.size() still holds after the push_back, one name per face.
//
// What is refused, and where each error points (RunResult::error == RunError::op, op_error = the
// EdgeBreakError below): 1..5 from the reference, at the `edge` statement, with the failing
// expression; 6..11 from the cut, at the `edge` statement too, except bad_size and too_big, which
// point at `size` and its expression because that is the statement the author changes; wrong_side at
// the `setup` statement, because looking at the part from the other end is what fixes it; blocked at
// the `edge` statement. The setup must look at the plane face from the same side as its outward
// normal: that is the side a chamfer tool comes from, so a shaft's far end needs a setup from that
// end. The ring is tested as a full square section (`size` by `size`) though the chamfer removes only
// a triangle of it: conservative, it can refuse a chamfer that would have fitted, never cut into a
// neighbour.
//
// First version: one full-circle edge between a plane face and a coaxial cylinder. A straight edge is
// refused with bad_edge; a chamfer is cut on one edge per op, and a pattern of them is refused with
// RunError::count.
//
// Cost: one copy of the body, plus resolve_edge's O(names + edges) and ring_clear's O(faces + their
// edges); add_rim_chamfer adds faces and edges to the copy.
//
// Thread safety: reads ctx, op, *ctx.tree and ctx.setups, writes `state` (step 10), so one caller at
// a time per PartState; two builds of different parts may run in parallel.
//
// No hidden tolerance: every comparison uses ctx.tol, and no two doubles are compared with ==
// (AGENTS.md rule 4) — step 8 compares the axis and sign access_axis reports, not coordinates.
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <utility>

#include "cad/geom/circle.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/model/edge_ref.hpp"
#include "cad/model/op_args.hpp"
#include "cad/model/op_list.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/ops/face_mill.hpp"
#include "cad/ops/rim_chamfer.hpp"
#include "cad/ops/ring_clear.hpp"
#include "cad/topo/body.hpp"

namespace cad::model {

// Why an edge_break was refused (RunResult::op_error under RunError::op). The values are fixed.
// 1..5 are EdgeRefError's own values, copied straight over; 6..11 are RimChamferError's values plus 5
// (RimChamferError::bad_edge = 1 -> 6, ..., too_big = 7 -> 11); 12 and 13 are this runner's own.
enum class EdgeBreakError : std::uint8_t {
  none,          // 0
  not_edge,      // 1  the edge statement's argument is not `a & b`
  unknown_face,  // 2  a side is not the name of a face
  same_face,     // 3  both sides name the same face
  no_edge,       // 4  the two faces do not meet
  many_edges,    // 5  they meet in more than one edge
  bad_edge,      // 6  the edge is not a full circle (a straight edge: not built yet)
  bad_size,      // 7  the size is not greater than the tolerance
  not_rim,       // 8  the circle is not between a plane face and a coaxial cylinder
  bad_wall,      // 9  the cylinder's face has not the shape the cut needs
  concave,       // 10 an inside corner: a chamfer there would add material
  too_big,       // 11 the chamfer would use up the wall or the end face
  wrong_side,    // 12 the setup does not look at the plane face
  blocked,       // 13 another face is in the material the chamfer removes
};

// Run one edge_break op on `state` (the ten steps of this file's header).
// In: state, the part so far, changed only on success; ctx, the tree, parameters, file factor, setups
// and tolerance (ctx.tol, in millimetres, is the only tolerance used); op, the op record, whose
// op.name prefixes the new face's name and whose op.stmt is the op's statement.
// Out: a default RunResult when the chamfer was cut; otherwise error = RunError::op with op_error the
// EdgeBreakError and stmt/expr as the header lists, or RunError::setup / RunError::argument /
// RunError::count for steps 1..4. `state` is unchanged on every failure.
inline RunResult run_edge_break(PartState& state, const OpContext& ctx, const OpRecord& op) {
  const auto fail = [](EdgeBreakError e, cad::lang::StmtId stmt, cad::lang::ExprId expr) {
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

  const SetupRef s = op_setup(*ctx.tree, op.stmt, ctx.setups);
  if (s.error != ArgError::none) {
    RunResult out;
    out.error = RunError::setup;
    out.arg = s.error;
    out.stmt = s.stmt;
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

  const LengthArg size = op_length(*ctx.tree, op.stmt, "size", ctx.params, ctx.file_factor);
  if (size.error != ArgError::none) {
    RunResult out;
    out.error = RunError::argument;
    out.arg = size.error;
    out.stmt = size.stmt;
    out.expr = size.expr;
    return out;
  }

  const EdgeRef ref = resolve_edge(ctx.tree->exprs, ref_expr, state.names, state.body);
  if (ref.error != EdgeRefError::none) {
    return fail(static_cast<EdgeBreakError>(static_cast<std::uint8_t>(ref.error)), ea.stmt, ref.expr);
  }

  cad::topo::Body cut = state.body;
  const cad::ops::RimChamferBuild rb = cad::ops::add_rim_chamfer(cut, ref.edge, size.mm, ctx.tol);
  if (rb.error != cad::ops::RimChamferError::none) {
    const auto e = static_cast<EdgeBreakError>(static_cast<std::uint8_t>(rb.error) + 5);
    const bool size_to_blame = rb.error == cad::ops::RimChamferError::bad_size ||
                               rb.error == cad::ops::RimChamferError::too_big;
    if (size_to_blame) {
      const cad::lang::Statement& ss = ctx.tree->statements[size.stmt];
      return fail(e, size.stmt, ss.args.empty() ? 0 : ss.args[0]);
    }
    return fail(e, ea.stmt, ref_expr);
  }

  // The rim as it was, before the cut. wf is the wall's old face index — the one that became the
  // cone — and pf the plane face the other side of the reference names.
  const cad::topo::FaceId wf = rb.chamfer;
  const std::uint32_t pf_index = (ref.face_a == wf.index) ? ref.face_b : ref.face_a;
  const cad::topo::Face& plane_face = state.body.faces[pf_index];
  const cad::math::Vec3 plane_normal = state.body.planes[plane_face.surface.index].normal;
  const cad::math::Vec3 n = plane_face.reversed ? -plane_normal : plane_normal;
  const cad::geom::Circle& rim_circle = state.body.circles[cad::topo::at(state.body, ref.edge).curve.index];
  const cad::math::Point3 c = rim_circle.frame.origin;
  const double r = rim_circle.radius;
  const bool hole = state.body.faces[wf.index].reversed;

  std::uint8_t plane_axis = 0;
  std::uint8_t setup_axis = 0;
  bool plane_positive = false;
  bool setup_positive = false;
  const bool same_side = cad::ops::detail::access_axis(n, plane_axis, plane_positive) &&
                         cad::ops::detail::access_axis(ctx.setups[s.index].access, setup_axis,
                                                       setup_positive) &&
                         plane_axis == setup_axis && plane_positive == setup_positive;
  if (!same_side) {
    return fail(EdgeBreakError::wrong_side, s.stmt, 0);
  }

  const double r_lo = hole ? r : r - size.mm;
  const double r_hi = hole ? r + size.mm : r;
  const std::array<cad::topo::FaceId, 2> skip{cad::topo::make_handle<cad::topo::FaceTag>(pf_index),
                                              wf};
  if (cad::ops::ring_clear(state.body, c, n, r_lo, r_hi, size.mm, skip, ctx.tol).error !=
      cad::ops::RingClearError::none) {
    return fail(EdgeBreakError::blocked, ea.stmt, ref_expr);
  }

  std::string wall_name = std::move(state.names[wf.index]);
  state.names[wf.index] = op.name + ".chamfer";
  state.names.push_back(std::move(wall_name));
  state.body = std::move(cut);
  return RunResult{};
}

}  // namespace cad::model
