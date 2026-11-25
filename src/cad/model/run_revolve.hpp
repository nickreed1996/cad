// run_revolve.hpp — the runner of `op revolve` (D-021). It reads a stair profile and builds the
// stepped shaft made by revolving it about an axis. The profile is a polygon of (r, z) points: r
// the radius, z the position along the axis. The axis runs through the part's origin and z is the
// part coordinate along it — axis X maps z to the part's x, axis Y to y, axis Z to z — so a profile
// that starts at z = -15 makes a shaft that starts there.
//
//   op revolve "shaft" {
//     axis Z
//     profile polygon((0, 0), (10, 0), (10, 20), (6, 20), (6, 50), (0, 50))
//   }
//
// builds radius 10 from z = 0 to 20 and radius 6 from 20 to 50, with the faces shaft.side[1],
// shaft.start, shaft.shoulder[1], shaft.side[2], shaft.end, in the order shaft_roles gives them.
//
// The axis defaults to Z when the op does not give one. Its name is compared exactly, as an
// extrude's plane name is, so that one spelling means one axis. A profile that is no stair is
// reported at the profile statement with the rule it broke: the point list is what has to be
// fixed, not the op.
//
// Not built yet: tapers, hollow profiles, an axis off the origin, a partial turn.
//
// The checks run in this order, and the first failure returns with `state` exactly as it was: a
// body the part already has, a name with a range, the axis, the profile, the stair rule, the
// solid, then the names.
//
// Cost O(points). Reads the context, writes only `state`.

#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "cad/geom/plane.hpp"
#include "cad/lang/ast.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/op_args.hpp"
#include "cad/model/op_list.hpp"
#include "cad/model/profile.hpp"
#include "cad/model/profile_polygon.hpp"
#include "cad/model/profile_stair.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/ops/shaft_roles.hpp"
#include "cad/ops/shaft_solid.hpp"

namespace cad::model {

// Why the revolve op itself refused (RunResult::op_error under RunError::op). The values are
// fixed, 0 to 10; too_few .. bad_radius have the values of the same names in StairError.
enum class RevolveError : std::uint8_t {
  none,
  onto_body,  // the part already has a body: a revolve starts a part (a union is a later task)
  too_few, bad_point, off_axis, no_length, taper, not_stair, backwards, bad_radius,
  // the profile is no stair: stair_steps' error of the same name
  solid,  // make_shaft_solid failed (not expected after stair_steps), or stair_steps reported
          // bad_tolerance
};

// Runs `op revolve` on an empty part. Reads the op's axis (X, Y or Z, Z when the op gives none)
// and its polygon profile of (r, z) points, and writes the stepped shaft those steps make when
// revolved about the axis through the part's origin into `state`: the solid in state.body and, in
// state.names, op.name + "." + role for every role of shaft_roles, in face order. ctx.tol is the
// comparison tolerance passed to the stair rule and the solid builder. Returns RunError::none on
// success; the first failed check returns with `state` exactly as it was — see the order in the
// file header. Cost O(points). Reads the context, writes only `state`.
inline RunResult run_revolve(PartState& state, const OpContext& ctx, const OpRecord& op) {
  RunResult out{};
  if (!state.body.faces.empty()) {
    out.error = RunError::op;
    out.op_error = static_cast<std::uint8_t>(RevolveError::onto_body);
    out.stmt = op.stmt;
    return out;
  }
  if (op.pattern) {
    out.error = RunError::count;
    out.stmt = op.stmt;
    return out;
  }

  std::uint8_t axis = 2;
  const ArgStmt a = find_arg(*ctx.tree, op.stmt, "axis");
  if (a.error == ArgError::duplicate) {
    out.error = RunError::argument;
    out.arg = ArgError::duplicate;
    out.stmt = a.stmt;
    return out;
  }
  if (a.error != ArgError::missing) {
    const auto& s = ctx.tree->statements[a.stmt];
    if (s.args.size() != 1u || s.has_value || s.has_block ||
        ctx.tree->exprs[s.args[0]].kind != cad::lang::ExprKind::Name) {
      out.error = RunError::argument;
      out.arg = ArgError::bad_form;
      out.stmt = a.stmt;
      return out;
    }
    const auto& text = ctx.tree->exprs[s.args[0]].text;
    if (text == "X")
      axis = 0;
    else if (text == "Y")
      axis = 1;
    else if (text == "Z")
      axis = 2;
    else {
      out.error = RunError::argument;
      out.arg = ArgError::bad_form;
      out.stmt = a.stmt;
      out.expr = s.args[0];
      return out;
    }
  }

  const PolygonResult poly = read_polygon(*ctx.tree, op.stmt, ctx.params, ctx.file_factor);
  if (poly.error != ProfileError::none) {
    out.error = RunError::profile;
    out.profile = poly.error;
    out.stmt = poly.stmt;
    out.expr = poly.expr;
    return out;
  }

  const StairResult st = stair_steps(poly.points, ctx.tol);
  if (st.error != StairError::none) {
    out.error = RunError::op;
    out.op_error = (st.error == StairError::bad_tolerance)
                       ? static_cast<std::uint8_t>(RevolveError::solid)
                       : static_cast<std::uint8_t>(st.error);
    out.stmt = poly.stmt;
    return out;
  }

  cad::geom::Plane base{{0.0, 0.0, st.z0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};
  if (axis == 0)
    base = cad::geom::Plane{
        {st.z0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}, {1.0, 0.0, 0.0}};
  else if (axis == 1)
    base = cad::geom::Plane{
        {0.0, st.z0, 0.0}, {0.0, 0.0, 1.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}};

  cad::ops::ShaftSolidBuild sb = cad::ops::make_shaft_solid(base, 0.0, 0.0, st.steps, ctx.tol);
  if (sb.error != cad::ops::ShaftSolidError::none) {
    out.error = RunError::op;
    out.op_error = static_cast<std::uint8_t>(RevolveError::solid);
    out.stmt = op.stmt;
    return out;
  }

  const std::vector<std::string> roles = cad::ops::shaft_roles(st.steps.size());
  std::vector<std::string> names;
  names.reserve(roles.size());
  for (const std::string& role : roles)
    names.push_back(op.name + "." + role);

  state.body = std::move(sb.body);
  state.names = std::move(names);
  return out;
}

}  // namespace cad::model
