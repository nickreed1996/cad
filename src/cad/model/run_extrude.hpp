// run_extrude.hpp — the runner of `op extrude`: the first op of a part with no body makes that body
// (D-015, SPEC §4). It reads plane and offset (read_plane), the profile (read_rect, or read_polygon
// when the profile is not a rect), height (op_length) and corner_radius (find_arg), extrudes the
// profile points with extrude_polygon, and names the faces op.name + "." + role.
//
//     op extrude "body" {
//       plane XZ
//       offset 5
//       profile rect(center: (50, 10), size: (100, 20))
//       height 7
//     }
//
// builds the box x 0..100, y 5..12, z 0..20 with the faces body.end, body.start, body.side[-X],
// body.side[+Z], body.side[+X], body.side[-Z].
//
// The statements are read in a fixed order — plane, profile, height, corner_radius — never in the
// order they happen to appear in the file. Only the first failure is reported, so the order in the
// file must not change which failure a given file reports.
//
// An extrude onto a part that already has a body is refused with ExtrudeError::onto_body: this op
// makes the part's first body, and merging a second solid into an existing one is a later task.
// corner_radius is refused (ArgError::bad_form) rather than ignored: rounded corners are not cut
// yet, and ignoring the statement would build a part that is not the one the file asked for.
//
// A profile written as `rect` gets its sides named by direction (extrude_rect_roles), one written as
// `polygon` by number (extrude_polygon_roles): the name follows what the file says. A `polygon`
// profile with arcs is read by neither reader; read_polygon reports it as an unknown shape, and
// profiles with arcs are a later task.
//
// Cost: read_plane, read_rect (plus read_polygon for a polygon profile), op_length and find_arg, then
// extrude_polygon's — polygon_ring's O(n^2) crossing test plus make_prism's checks.
//
// Thread safety: reads *ctx.tree, ctx.params, ctx.file_factor, ctx.tol and op, and writes only the
// PartState it is given, so two builds of different parts may run in parallel.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include "cad/model/extrude_plane.hpp"
#include "cad/model/op_args.hpp"
#include "cad/model/op_list.hpp"
#include "cad/model/profile.hpp"
#include "cad/model/profile_polygon.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/ops/extrude.hpp"
#include "cad/ops/extrude_roles.hpp"

namespace cad::model {

// Runs `op extrude` on `state`, which it writes only on success. The steps, in order; the first
// failure ends the call with state unchanged and RunResult's other fields at their defaults:
// 1. a part that already has a body: RunError::op with op_error = ExtrudeError::onto_body.
// 2. a patterned op name ("body[1..2]"): RunError::count.
// 3. read_plane: RunError::argument with arg = its error and its stmt and expr.
// 4. read_rect. unknown_shape means the profile is not a rect, so read_polygon reads it: its error
//    gives RunError::profile (a circle or a slot stays unknown_shape there). Any other rect error
//    gives RunError::profile with rect's error, stmt and expr.
// 5. op_length of "height": RunError::argument with h's error, stmt and expr.
// 6. find_arg of "corner_radius": anything but missing (the statement is there, once or twice) is
//    RunError::argument with arg = ArgError::bad_form and stmt = the statement found.
// 7. the points: a rect's four corners (u0, v0), (u1, v0), (u1, v1), (u0, v1) from its center and
//    size, or the polygon's points.
// 8. extrude_polygon with the points, pl.axis, pl.offset, the height in mm and ctx.tol: a failure is
//    RunError::op with op_error = its error as an integer and stmt = the op.
// 9. the names: op.name + "." + role for every face, the roles from extrude_rect_roles for a rect
//    and extrude_polygon_roles for a polygon; the body moves in and state.names with it.
inline RunResult run_extrude(PartState& state, const OpContext& ctx, const OpRecord& op) {
  RunResult out;
  if (!state.body.faces.empty()) {
    out.error = RunError::op;
    out.op_error = static_cast<std::uint8_t>(cad::ops::ExtrudeError::onto_body);
    out.stmt = op.stmt;
    return out;
  }
  if (op.pattern) {
    out.error = RunError::count;
    out.stmt = op.stmt;
    return out;
  }
  PlaneArg pl = read_plane(*ctx.tree, op.stmt, ctx.params, ctx.file_factor);
  if (pl.error != ArgError::none) {
    out.error = RunError::argument;
    out.arg = pl.error;
    out.stmt = pl.stmt;
    out.expr = pl.expr;
    return out;
  }
  RectResult rect = read_rect(*ctx.tree, op.stmt, ctx.params, ctx.file_factor);
  PolygonResult poly;
  if (rect.error == ProfileError::unknown_shape) {
    poly = read_polygon(*ctx.tree, op.stmt, ctx.params, ctx.file_factor);
    if (poly.error != ProfileError::none) {
      out.error = RunError::profile;
      out.profile = poly.error;
      out.stmt = poly.stmt;
      out.expr = poly.expr;
      return out;
    }
  } else if (rect.error != ProfileError::none) {
    out.error = RunError::profile;
    out.profile = rect.error;
    out.stmt = rect.stmt;
    out.expr = rect.expr;
    return out;
  }
  LengthArg h = op_length(*ctx.tree, op.stmt, "height", ctx.params, ctx.file_factor);
  if (h.error != ArgError::none) {
    out.error = RunError::argument;
    out.arg = h.error;
    out.stmt = h.stmt;
    out.expr = h.expr;
    return out;
  }
  ArgStmt cr = find_arg(*ctx.tree, op.stmt, "corner_radius");
  if (cr.error != ArgError::missing) {
    out.error = RunError::argument;
    out.arg = ArgError::bad_form;
    out.stmt = cr.stmt;
    return out;
  }
  std::vector<std::array<double, 2>> points;
  if (rect.error == ProfileError::none) {
    const double u0 = rect.center[0] - rect.size[0] / 2.0;
    const double u1 = rect.center[0] + rect.size[0] / 2.0;
    const double v0 = rect.center[1] - rect.size[1] / 2.0;
    const double v1 = rect.center[1] + rect.size[1] / 2.0;
    points = {{u0, v0}, {u1, v0}, {u1, v1}, {u0, v1}};
  } else {
    points = std::move(poly.points);
  }
  cad::ops::ExtrudeResult ex =
      cad::ops::extrude_polygon(points, pl.axis, pl.offset, h.mm, ctx.tol);
  if (ex.error != cad::ops::ExtrudeError::none) {
    out.error = RunError::op;
    out.op_error = static_cast<std::uint8_t>(ex.error);
    out.stmt = op.stmt;
    return out;
  }
  std::vector<std::string> roles = (rect.error == ProfileError::none)
                                       ? cad::ops::extrude_rect_roles(ex.body)
                                       : cad::ops::extrude_polygon_roles(ex.side_edge);
  std::vector<std::string> names;
  names.reserve(roles.size());
  for (const std::string& role : roles) {
    names.push_back(op.name + "." + role);
  }
  state.body = std::move(ex.body);
  state.names = std::move(names);
  return out;
}

}  // namespace cad::model
