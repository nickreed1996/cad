// run_contour.hpp — run_contour(), the runner for the contour op (D-019). The op cuts around the
// outside of a block, through the whole part along the setup's access axis, and leaves the solid of
// the profile:
//
//   op contour "outline" {
//     setup top
//     profile rect(center: (50, 30), size: (90, 50))
//     corner_radius 5
//   }
//
// On the stock 100 x 60 x 20 with setup top (access +Z) this leaves the rounded plate 90 x 50 x 20
// with the faces stock.top, stock.bottom, outline.wall[-Y], outline.corner[+X-Y],
// outline.wall[+X], ...
//
// Why the result is built as the profile's solid and not cut with a boolean: what is left is exactly
// that solid, so profile_solid builds it and the block is only measured — its box for the offset and
// the height of the extrusion, and its two faces across the cut for their names. No face of the
// block survives the cut except those two, so there is nothing for the carry and split naming of a
// boolean result to do.
//
// Why the two faces across the cut keep their names and the four sides do not: what remains of one
// of the block's faces on the access axis is the profile's face lying in the same plane, the piece
// of that face the cut does not remove, so it keeps the name it had — stock.top and stock.bottom in
// the example above. The four sides are new surfaces, cut through material that was inside the
// block, and only the profile names them: wall[side] under each straight side, corner[corner] at
// each rounded corner, from contour_roles.
//
// Why the access direction's sign plays no part: the cut goes through the whole part, so the solid
// spans the block from the box's low corner to its high corner along the access axis whichever way
// the access points, and both signs give the same body.
//
// What outside protects against: a profile that reaches a side of the block would leave part of that
// side of the stock standing — a different cut, whose result is not the profile's solid alone and
// whose faces are not the ones contour_roles names. The check therefore asks for a clear gap of more
// than the tolerance on both sides of both axes across the cut; a profile that touches or crosses a
// side is refused.
//
// Why the fit uses the faces' boxes and not the vertices: face_box counts an arc by where it
// reaches, not only by its endpoints, because a circle's only vertex is one point of it. A box built
// from vertices alone would miss where the arc actually reaches and let a profile that crosses a side
// through the check.
//
// The checks run in a fixed order, the first failure ending the call with the state exactly as it
// was: a name with a range (a contour is one cut, so there is nothing to count); the setup; the
// profile shape, returned as the reader reported it; the access, which must be one of the six axis
// directions; the part, which must be an axis-aligned block; the solid of the profile; the fit. The
// op's own failure is reported against the op statement with its ContourError as an integer.
//
// Cost: profile_solid's, plus one pass over the solid's faces for the fit and one for the names.
//
// Thread safety: reads the OpContext and the OpRecord and writes only the PartState it is given, so
// two builds of different parts may run in parallel.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include "cad/math/box3.hpp"
#include "cad/model/op_args.hpp"
#include "cad/model/op_list.hpp"
#include "cad/model/profile_shape.hpp"
#include "cad/model/profile_solid.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/ops/block_box.hpp"
#include "cad/ops/contour_roles.hpp"
#include "cad/ops/extrude.hpp"
#include "cad/ops/face_mill.hpp"
#include "cad/ops/recess_check.hpp"
#include "cad/topo/body.hpp"

namespace cad::model {

// Why the contour op itself refused (RunResult::op_error under RunError::op). The values are fixed.
enum class ContourError : std::uint8_t {
  none,
  not_block,  // the body is not an axis-aligned block, or the setup's access is no axis direction
  solid,      // the profile's solid cannot be built (profile_solid failed)
  outside,    // the profile does not lie strictly inside the block's cross-section
};

// Run a contour op: cut around the outside of the part, through the whole of it along the setup's
// access axis, and leave the solid of the profile. Inputs: state the part so far, ctx the tree, the
// parameters, the file's unit factor, the setups and the body tolerance (ctx.tol, in the model's
// length unit — the same tolerance the block test, the solid and the fit use), and op the op record,
// whose name is the base name of the cut faces. On success error == none and state holds the plate's
// body and one name per face of it; on failure state is exactly as it was and the result says which
// step refused, against the statement that caused it. Edge cases: a name with a range is refused
// under RunError::count; a bad setup under RunError::setup; anything the profile reader reports is
// returned as it came; the op's own refusals are under RunError::op with a ContourError.
//
// Steps, the first failure ending the call:
//   1. op.pattern: count (stmt = op.stmt).
//   2. s = op_setup(*ctx.tree, op.stmt, ctx.setups): setup unless none (arg = s.error,
//      stmt = s.stmt).
//   3. shape = read_profile_shape(ctx, op): shape.run as it is unless none.
//   4. access_axis(ctx.setups[s.index].access, axis, positive): not_block when it does not hold.
//      (positive plays no part: the cut goes through, so both signs give the same solid.)
//   5. bb = block_box(state.body, ctx.tol): not_block unless none.
//   6. solid = profile_solid(shape, axis, lo[axis], hi[axis] - lo[axis], ctx.tol), lo and hi the
//      box's corners: solid unless none.
//   7. the fit, over the two axes k other than axis, with sb the merge of face_box over every face
//      of the solid: outside unless sb.lo[k] - lo[k] > ctx.tol and hi[k] - sb.hi[k] > ctx.tol.
//   8. the names, from the old ones before the new body is moved in: roles =
//      contour_roles(solid.roles); for each face f, roles[f] non-empty gives op.name + "." +
//      roles[f], solid.roles[f] == "end" the name of the block's face on the +axis side, and the
//      rest (it is "start") the name of the block's face on the -axis side.
//   9. state.body and state.names become the solid's body and those names.
// Fields of the result not named above keep their defaults.
inline RunResult run_contour(PartState& state, const OpContext& ctx, const OpRecord& op) {
  RunResult out;
  const auto fail = [&op](const ContourError e) {
    RunResult r;
    r.error = RunError::op;
    r.op_error = static_cast<std::uint8_t>(e);
    r.stmt = op.stmt;
    return r;
  };
  // 1. a contour is one cut.
  if (op.pattern) {
    out.error = RunError::count;
    out.stmt = op.stmt;
    return out;
  }
  // 2. the setup.
  const SetupRef s = op_setup(*ctx.tree, op.stmt, ctx.setups);
  if (s.error != ArgError::none) {
    out.error = RunError::setup;
    out.arg = s.error;
    out.stmt = s.stmt;
    return out;
  }
  // 3. the profile shape.
  const ProfileShape shape = read_profile_shape(ctx, op);
  if (shape.run.error != RunError::none)
    return shape.run;
  // 4. the access direction: an axis, either way round.
  std::uint8_t axis = 0;
  bool positive = false;
  if (!cad::ops::detail::access_axis(ctx.setups[s.index].access, axis, positive))
    return fail(ContourError::not_block);
  // 5. the part must be a block.
  const cad::ops::BlockBox bb = cad::ops::block_box(state.body, ctx.tol);
  if (bb.error != cad::ops::BlockBoxError::none)
    return fail(ContourError::not_block);
  const std::array<double, 3> lo{bb.box.lo.x, bb.box.lo.y, bb.box.lo.z};
  const std::array<double, 3> hi{bb.box.hi.x, bb.box.hi.y, bb.box.hi.z};
  // 6. the solid of the profile, through the whole block.
  ProfileSolid solid = profile_solid(shape, axis, lo[axis], hi[axis] - lo[axis], ctx.tol);
  if (solid.error != cad::ops::ExtrudeError::none)
    return fail(ContourError::solid);
  // 7. the fit: strictly inside the block on the two axes across the cut.
  cad::math::Box3 sb = cad::math::empty_box();
  for (std::size_t f = 0; f < solid.roles.size(); ++f) {
    const cad::topo::FaceId face =
        cad::topo::make_handle<cad::topo::FaceTag>(static_cast<std::uint32_t>(f));
    sb = cad::math::merged(sb, cad::ops::detail::face_box(solid.body, face));
  }
  const std::array<double, 3> slo{sb.lo.x, sb.lo.y, sb.lo.z};
  const std::array<double, 3> shi{sb.hi.x, sb.hi.y, sb.hi.z};
  const std::size_t a = axis;
  for (std::size_t k = 0; k < 3; ++k) {
    if (k == a)
      continue;
    if (!(slo[k] - lo[k] > ctx.tol) || !(hi[k] - shi[k] > ctx.tol))
      return fail(ContourError::outside);
  }
  // 8. the names, built from the old names before the new body replaces them.
  const std::vector<std::string> roles = cad::ops::contour_roles(solid.roles);
  std::vector<std::string> names;
  names.reserve(solid.roles.size());
  const std::size_t minus_side = 2 * a;
  for (std::size_t f = 0; f < solid.roles.size(); ++f) {
    if (!roles[f].empty()) {
      std::string name;
      name += op.name;
      name += '.';
      name += roles[f];
      names.push_back(std::move(name));
    } else if (solid.roles[f] == "end") {
      names.push_back(state.names[bb.face[minus_side + 1]]);
    } else {
      names.push_back(state.names[bb.face[minus_side]]);
    }
  }
  // 9. the part is the solid.
  state.body = std::move(solid.body);
  state.names = std::move(names);
  return out;
}

}  // namespace cad::model
