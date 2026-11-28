// run_revolve.hpp — the runner of `op revolve` (D-021). It reads a turned profile and builds the
// solid made by revolving it about an axis. The profile is a polygon of (r, z) points: r
// the radius, z the position along the axis. It may also be `profile sketch(<name>)` (D-050): the
// solved sketch's points are read as the (r, z) points, in the order sketch_loop walks the sketch's
// lines starting from the first line, and everything that follows — the turn rule, the faces and
// their names — applies to it as to an inline polygon. The axis runs through the part's origin and
// z is the part coordinate along it — axis X maps z to the part's x, axis Y to y, axis Z to z — so
// a profile that starts at z = -15 makes a shaft that starts there.
//
//   op revolve "shaft" {
//     axis Z
//     profile polygon((0, 0), (10, 0), (10, 20), (6, 20), (6, 50), (0, 50))
//   }
//
// builds radius 10 from z = 0 to 20 and radius 6 from 20 to 50, with the faces shaft.side[1],
// shaft.start, shaft.shoulder[1], shaft.side[2], shaft.end, in the order turned_roles gives them.
//
// The edges of the profile do not have to be steps (D-022, D-023): an edge that changes both r and
// z is a taper between the shoulders it joins, or a chamfer where two walls meet with no shoulder.
//
//   op revolve "shaft" {
//     profile polygon((0, -1), (9, -1), (10, 0), (10, 20), (9, 21), (0, 21))
//   }
//
// builds radius 10 from z = 0 to 20 with a chamfer at each end, with the faces shaft.side[1],
// shaft.start, shaft.side[2], shaft.side[3], shaft.end.
//
// The axis defaults to Z when the op does not give one. Its name is compared exactly, as an
// extrude's plane name is, so that one spelling means one axis. A profile that cannot be turned is
// reported at the profile statement with the rule it broke: the point list is what has to be
// fixed, not the op.
//
// Not built yet: hollow profiles, an axis off the origin, a partial turn, a wall that reaches the
// axis (a point), an undercut.
//
// The checks run in this order, and the first failure returns with `state` exactly as it was: a
// body the part already has, a name with a range, the axis, the profile, the turn rule, the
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
#include "cad/model/profile_sketch.hpp"
#include "cad/model/profile_turn.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/ops/turned_roles.hpp"
#include "cad/ops/turned_solid.hpp"

namespace cad::model {

// Why the revolve op itself refused (RunResult::op_error under RunError::op). The values are
// fixed, 0 to 11, because the report prints them from a table. They are not TurnError's values:
// what turn_sections reports is mapped to these by name, never by number.
enum class RevolveError : std::uint8_t {
  none,
  onto_body,  // the part already has a body: a revolve starts a part (a union is a later task)
  // too_few .. bad_radius and no_corner are the rules of turn_sections that have this name.
  // taper and not_stair are never returned — a slanted edge is built as a taper or a chamfer and
  // a point that is no corner comes back as no_corner — but they stay so that the value of every
  // other enumerator does not move.
  too_few, bad_point, off_axis, no_length, taper, not_stair, backwards, bad_radius,
  solid,  // make_turned_solid failed (not expected after turn_sections), or turn_sections
          // reported bad_tolerance
  no_corner,  // a point on the line through its two neighbours
};

// Runs `op revolve` on an empty part. Reads the op's axis (X, Y or Z, Z when the op gives none)
// and its profile of (r, z) points — an inline polygon or `sketch(<name>)`, whose solved points are
// read the same way — and writes the solid its profile makes when revolved about the axis through
// the part's origin into `state`: the solid in state.body and, in state.names, op.name + "." + role
// for every role of turned_roles, in face order. ctx.tol is the
// comparison tolerance passed to turn_sections and to make_turned_solid. Returns RunError::none on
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

  const PolygonResult poly = read_polygon_or_sketch(ctx, op.stmt);
  if (poly.error != ProfileError::none) {
    out.error = RunError::profile;
    out.profile = poly.error;
    out.stmt = poly.stmt;
    out.expr = poly.expr;
    return out;
  }

  const TurnProfile st = turn_sections(poly.points, ctx.tol);
  if (st.error != TurnError::none) {
    RevolveError re = RevolveError::solid;
    switch (st.error) {
    case TurnError::too_few:
      re = RevolveError::too_few;
      break;
    case TurnError::bad_point:
      re = RevolveError::bad_point;
      break;
    case TurnError::off_axis:
      re = RevolveError::off_axis;
      break;
    case TurnError::no_length:
      re = RevolveError::no_length;
      break;
    case TurnError::no_corner:
      re = RevolveError::no_corner;
      break;
    case TurnError::backwards:
      re = RevolveError::backwards;
      break;
    case TurnError::bad_radius:
      re = RevolveError::bad_radius;
      break;
    case TurnError::bad_tolerance:
      re = RevolveError::solid;
      break;
    case TurnError::none:
      // unreachable: the guard above rules it out. It is listed so the switch names every
      // enumerator; the value it gives is never reported.
      re = RevolveError::solid;
      break;
    }
    out.error = RunError::op;
    out.op_error = static_cast<std::uint8_t>(re);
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

  cad::ops::TurnedSolidBuild sb =
      cad::ops::make_turned_solid(base, 0.0, 0.0, st.sections, ctx.tol);
  if (sb.error != cad::ops::TurnedSolidError::none) {
    out.error = RunError::op;
    out.op_error = static_cast<std::uint8_t>(RevolveError::solid);
    out.stmt = op.stmt;
    return out;
  }

  const std::vector<std::string> roles = cad::ops::turned_roles(sb.faces);
  std::vector<std::string> names;
  names.reserve(roles.size());
  for (const std::string& role : roles)
    names.push_back(op.name + "." + role);

  state.body = std::move(sb.body);
  state.names = std::move(names);
  return out;
}

}  // namespace cad::model
