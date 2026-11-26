// run_edge_break.hpp — the runners of BOTH `op edge_break` and `op chamfer`: they read one op's
// statements and chamfer the edge the op names, a round rim or a straight edge between two plane
// faces (D-027, D-030, D-033, SPEC §0 and §4.3.2). The two share one cut, detail::run_edge_cut, and
// differ in one thing: edge_break is a machining step, read against the `setup` it names and refused
// when that setup looks at the part from the wrong end; chamfer is design intent, has no setup, and
// is never refused with wrong_side (D-033).
//
//     op chamfer "c" {
//       edge stock.side[-Y] & stock.side[+X]   // an upright edge: edge_break would need a side setup
//       size 3
//     }
//
// on a block 100 x 60 x 20 gives a seventh face "c.chamfer" and a volume of 120000 - 90. Without a
// setup the side tests are skipped, so an upright edge of a plate and a part with no process at all
// can be chamfered; the neighbour test (blocked) stays, because it protects the body, not a tool.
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
// `size` is the setback in each of the two faces, measured square to the edge (D-030). A straight
// edge between two plane faces is chamfered the same way:
//
//     op edge_break "c" {
//       setup top
//       edge stock.top & stock.side[-Y]
//       size 2
//     }
//
// on a block 100 x 60 x 20 gives a part with a seventh face named "c.chamfer".
// The parts are already there: resolve_edge finds the edge a reference names (edge_ref.hpp),
// add_rim_chamfer cuts a rim and ring_clear says whether the material the rim chamfer removes is
// clear of every other face (rim_chamfer.hpp, ring_clear.hpp), add_edge_chamfer cuts a straight edge
// and wedge_clear says the same about the wedge it removes (edge_chamfer.hpp, wedge_clear.hpp). This
// file is the runner that reads the statements and calls them in the order below; the first failure
// returns and leaves `state` exactly as it was.
//
// The steps:
//   1. a patterned edge_break is refused with RunError::count: the count check belongs to the caller
//      that knows the op name's range, and this op has no pattern handling of its own.
//   2. op_setup for `setup <name>`; RunError::setup. edge_break only.
//   3. find_arg for `edge`, which must be exactly `edge <expr>`; RunError::argument.
//   4. op_length for `size`, in millimetres; RunError::argument.
//   5. resolve_edge on the reference, against the part as it is now; EdgeBreakError 1..5.
//   6. the branch: an edge whose curve is a line takes steps 6a..6d, every other edge steps 7..11.
//      Both work on a COPY of the body.
//  6a. add_edge_chamfer on the copy; EdgeBreakError 6, 7, 10, 11, 14, 15.
//  6b. the setup must look straight at one of the chamfer's two plane faces, read from state.body;
//      EdgeBreakError::wrong_side. edge_break only.
//  6c. wedge_clear on the wedge of material the chamfer removes, asked of the body as it was before
//      the cut; EdgeBreakError::blocked.
//  6d. the new face's name at the end of the names, then the body: the copy becomes the part.
//   7. add_rim_chamfer on the copy; EdgeBreakError 6..11.
//   8. the rim as it was, read from state.body: the plane's outward normal, the rim's circle (centre
//      and radius) and whether the wall's face was reversed (a hole).
//   9. the setup must look straight at the plane face; EdgeBreakError::wrong_side. edge_break only.
//  10. ring_clear on the ring of material the chamfer removes, skipping the two faces it changes;
//      EdgeBreakError::blocked.
//  11. the names, then the body: the copy becomes the part.
//
// Why the cut is tried on a copy: add_rim_chamfer is what proves the edge is a rim at all, and the
// clearance test needs the edge as it was before the cut — after it, the circle has the chamfer's new
// radius and the wall has moved, and wedge_clear needs the body of step 6a's cut too. A refusal after
// step 6 therefore leaves the part untouched, which is what every runner here promises.
//
// The names. add_rim_chamfer keeps the rim on the cylinder's old face, so that face index becomes the
// chamfer's cone and takes the name "<op name>.chamfer"; the wall is a new face at the end of
// `faces` and takes the name the wall had, because it is still the same wall, shorter by `size`.
// add_edge_chamfer is the other way round: its chamfer is a NEW last face of `faces`, so the straight
// branch pushes "<op name>.chamfer" at the end and no other name moves.
// names.size() == body.faces.size() still holds after the push_back, one name per face.
//
// What is refused, and where each error points (RunResult::error == RunError::op, op_error = the
// EdgeBreakError below): 1..5 from the reference, at the `edge` statement, with the failing
// expression; 6..11 from the cut, at the `edge` statement too, except bad_size and too_big, which
// point at `size` and its expression because that is the statement the author changes; wrong_side at
// the `setup` statement, because looking at the part from the other end is what fixes it; blocked at
// the `edge` statement. The setup must look at the plane face from the same side as its outward
// normal: that is the side a chamfer tool comes from, so a shaft's far end needs a setup from that
// end. A straight edge follows the same rule, with two values of its own: 14 not_planes and
// 15 bad_corner point at the `edge` statement like 6 and 10, 7 bad_size and 11 too_big at `size`,
// 13 blocked at the `edge` statement when wedge_clear reports the wedge is not clear. There the
// setup must look straight at one of the edge's two plane faces: a chamfer cutter runs along the edge
// with its axis square to one of them, so an upright edge of a plate is chamfered from a side setup,
// not from the top (D-030). The ring is tested as a full square section (`size` by `size`) though the
// chamfer removes only a triangle of it: conservative, it can refuse a chamfer that would have fitted,
// never cut into a neighbour. A chamfer is never refused with wrong_side: with no setup there is
// nothing to look at the part from, so steps 2, 6b and 9 do not run for it (D-033).
//
// First version: a chamfer is cut on one edge per op, either a full-circle rim between a plane face
// and a coaxial cylinder or a straight edge between two plane faces. Still refused are an arc that is
// not a full circle (bad_edge), a corner of the straight edge where an arc or more than three edges
// meet (bad_corner), and a pattern of edges, refused with RunError::count.
//
// Cost: one copy of the body, plus resolve_edge's O(names + edges) and ring_clear's or wedge_clear's
// O(faces + their edges); add_rim_chamfer or add_edge_chamfer adds faces and edges to the copy.
//
// Thread safety: reads ctx, op, *ctx.tree and ctx.setups, writes `state` (steps 6d and 11), so one caller at
// a time per PartState; two builds of different parts may run in parallel.
//
// No hidden tolerance: every comparison uses ctx.tol, and no two doubles are compared with ==
// (AGENTS.md rule 4) — steps 6b and 9 compare the axis and sign access_axis reports, not coordinates.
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
#include "cad/ops/edge_chamfer.hpp"
#include "cad/ops/face_mill.hpp"
#include "cad/ops/rim_chamfer.hpp"
#include "cad/ops/ring_clear.hpp"
#include "cad/ops/wedge_clear.hpp"
#include "cad/topo/body.hpp"

namespace cad::model {

// Why an edge_break was refused (RunResult::op_error under RunError::op). The values are fixed.
// 1..5 are EdgeRefError's own values, copied straight over; 6..11 are RimChamferError's values plus 5
// (RimChamferError::bad_edge = 1 -> 6, ..., too_big = 7 -> 11); 12 and 13 are this runner's own; 14 and
// 15 are the straight edge's own, named the same as the EdgeChamferError they come from.
enum class EdgeBreakError : std::uint8_t {
  none,          // 0
  not_edge,      // 1  the edge statement's argument is not `a & b`
  unknown_face,  // 2  a side is not the name of a face
  same_face,     // 3  both sides name the same face
  no_edge,       // 4  the two faces do not meet
  many_edges,    // 5  they meet in more than one edge
  bad_edge,      // 6  the edge is neither a full circle nor a straight edge
  bad_size,      // 7  the size is not greater than the tolerance
  not_rim,       // 8  the circle is not between a plane face and a coaxial cylinder
  bad_wall,      // 9  the cylinder's face has not the shape the cut needs
  concave,       // 10 an inside corner: a chamfer there would add material
  too_big,       // 11 the chamfer would use up the wall or the end face
  wrong_side,    // 12 the setup does not look at the plane face
  blocked,       // 13 another face is in the material the chamfer removes
  not_planes,    // 14 a straight edge whose two faces are not two plane faces
  bad_corner,    // 15 a straight edge with an end that is not a plain corner of three straight edges
};

namespace detail {

// Run one edge cut on `state` (the steps of this file's header) — the body both ops share.
// with_setup says whether the op carries a process setup: true for edge_break, which reads the
// `setup` statement (step 2) and checks the setup's access against the face the cut opens (steps 6b
// and 9); false for chamfer, which has no setup, so steps 2, 6b and 9 are skipped and ctx.setups may
// be empty — nothing indexes it then. A chamfer is never refused with wrong_side (D-033).
// In: state, the part so far, changed only on success; ctx, the tree, parameters, file factor, setups
// and tolerance (ctx.tol, in millimetres, is the only tolerance used); op, the op record, whose
// op.name prefixes the new face's name and whose op.stmt is the op's statement.
// Out: a default RunResult when the chamfer was cut; otherwise error = RunError::op with op_error the
// EdgeBreakError and stmt/expr as the header lists, or RunError::setup / RunError::argument /
// RunError::count for steps 1..4. `state` is unchanged on every failure.
inline RunResult run_edge_cut(PartState& state, const OpContext& ctx, const OpRecord& op,
                              bool with_setup) {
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

  SetupRef s{};
  if (with_setup) {
    s = op_setup(*ctx.tree, op.stmt, ctx.setups);
    if (s.error != ArgError::none) {
      RunResult out;
      out.error = RunError::setup;
      out.arg = s.error;
      out.stmt = s.stmt;
      return out;
    }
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

  // A straight edge goes down its own branch: add_edge_chamfer cuts it and wedge_clear tests the
  // wedge of material it removes (D-030). Every other edge is the rim handled below.
  if (cad::topo::at(state.body, ref.edge).curve.kind == cad::topo::CurveKind::line) {
    const cad::ops::EdgeChamferBuild eb =
        cad::ops::add_edge_chamfer(cut, ref.edge, size.mm, ctx.tol);
    if (eb.error != cad::ops::EdgeChamferError::none) {
      EdgeBreakError e = EdgeBreakError::bad_edge;
      switch (eb.error) {
        case cad::ops::EdgeChamferError::bad_size:
          e = EdgeBreakError::bad_size;
          break;
        case cad::ops::EdgeChamferError::not_planes:
          e = EdgeBreakError::not_planes;
          break;
        case cad::ops::EdgeChamferError::concave:
          e = EdgeBreakError::concave;
          break;
        case cad::ops::EdgeChamferError::bad_corner:
          e = EdgeBreakError::bad_corner;
          break;
        case cad::ops::EdgeChamferError::too_big:
          e = EdgeBreakError::too_big;
          break;
        default:
          break;
      }
      const bool size_to_blame = eb.error == cad::ops::EdgeChamferError::bad_size ||
                                 eb.error == cad::ops::EdgeChamferError::too_big;
      if (size_to_blame) {
        const cad::lang::Statement& ss = ctx.tree->statements[size.stmt];
        return fail(e, size.stmt, ss.args.empty() ? 0 : ss.args[0]);
      }
      return fail(e, ea.stmt, ref_expr);
    }

    // The outward normal of one of the chamfer's two faces, as it was before the cut.
    const auto face_normal = [&state](cad::topo::FaceId f) {
      const cad::topo::Face& face = state.body.faces[f.index];
      const cad::math::Vec3 normal = state.body.planes[face.surface.index].normal;
      return face.reversed ? -normal : normal;
    };
    std::uint8_t acc_axis = 0;
    bool acc_positive = false;
    const bool acc_ok = with_setup && cad::ops::detail::access_axis(
        ctx.setups[s.index].access, acc_axis, acc_positive);
    const auto looks_at = [acc_ok, acc_axis, acc_positive](const cad::math::Vec3& n) {
      std::uint8_t axis = 0;
      bool positive = false;
      return acc_ok && cad::ops::detail::access_axis(n, axis, positive) && axis == acc_axis &&
             positive == acc_positive;
    };
    if (with_setup && !looks_at(face_normal(eb.face_a)) && !looks_at(face_normal(eb.face_b))) {
      return fail(EdgeBreakError::wrong_side, s.stmt, 0);
    }

    if (cad::ops::wedge_clear(state.body, ref.edge, size.mm, ctx.tol).error !=
        cad::ops::WedgeClearError::none) {
      return fail(EdgeBreakError::blocked, ea.stmt, ref_expr);
    }

    state.names.push_back(op.name + ".chamfer");
    state.body = std::move(cut);
    return RunResult{};
  }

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
  const bool same_side = !with_setup || (cad::ops::detail::access_axis(n, plane_axis, plane_positive) &&
                         cad::ops::detail::access_axis(ctx.setups[s.index].access, setup_axis,
                                                       setup_positive) &&
                         plane_axis == setup_axis && plane_positive == setup_positive);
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

}  // namespace detail

// Run one `op edge_break` (D-027, D-030): the shared cut of this file's header with its setup read
// and checked, so the op stays a machining step that must be approached the way its setup says.
inline RunResult run_edge_break(PartState& state, const OpContext& ctx, const OpRecord& op) {
  return detail::run_edge_cut(state, ctx, op, true);
}

// Run one `op chamfer` (D-033): the same cut with no setup, the process-neutral twin of edge_break.
// The side tests are skipped, so an upright edge of a plate and a part with no process are cuttable;
// the neighbour test stays.
inline RunResult run_chamfer(PartState& state, const OpContext& ctx, const OpRecord& op) {
  return detail::run_edge_cut(state, ctx, op, false);
}

}  // namespace cad::model
