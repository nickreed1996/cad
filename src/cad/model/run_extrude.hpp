// run_extrude.hpp — the runner of `op extrude`: the first op of a part with no body makes that body
// (D-015, SPEC §4). It reads plane and offset (read_plane), the profile (read_rect, or read_polygon
// when the profile is not a rect), height and corner_radius (op_length), extrudes the profile points
// with extrude_polygon, a rect with corner_radius with extrude_rounded_rect, or a polygon with
// corner_radius with extrude_rounded_polygon, and names the faces op.name + "." + role.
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
//     op extrude "body" {
//       profile rect(center: (50, 30), size: (100, 60))
//       height 20
//       corner_radius 5
//     }
//
// builds the plate with four rounded corners and the faces body.end, body.start, body.side[-Y],
// body.corner[+X-Y], body.side[+X], body.corner[+X+Y], body.side[+Y], body.corner[-X+Y],
// body.side[-X], body.corner[-X-Y].
//
//     op extrude "wing" {
//       profile polygon((0, 0), (60, 0), (60, 20), (20, 20), (20, 50), (0, 50))
//       height 5
//       corner_radius 4
//     }
//
// builds the L with its five convex corners rounded and the faces wing.end, wing.start,
// wing.corner[1], wing.side[1], wing.corner[2], wing.side[2], wing.corner[3], wing.side[3],
// wing.side[4], wing.corner[5], wing.side[5], wing.corner[6], wing.side[6].
//
// The statements are read in a fixed order — plane, profile, height, corner_radius — never in the
// order they happen to appear in the file. Only the first failure is reported, so the order in the
// file must not change which failure a given file reports.
//
// An extrude onto a part that already has a body is refused with ExtrudeError::onto_body: this op
// makes the part's first body, and merging a second solid into an existing one is a later task.
// corner_radius on a rect cuts its four corners (extrude_rounded_rect); a radius too large for the
// rectangle fails there as ExtrudeError::ring. corner_radius on a polygon profile rounds its convex
// corners (extrude_rounded_polygon); a reflex corner stays sharp, and a radius too large for one of
// the polygon's sides fails there as ExtrudeError::ring.
//
// A profile written as `rect` gets its sides named by direction (extrude_rect_roles), one written as
// `polygon` by number (extrude_polygon_roles): the name follows what the file says. A rect with
// corner_radius gets the roles of extrude_ring_roles, which names each corner as well as each side.
// A polygon with corner_radius gets the roles extrude_rounded_polygon returns, one per face of the
// body in face order, as in the `wing` example above.
// A `polygon` profile with arcs is read by neither reader; read_polygon reports it as an unknown
// shape, and profiles with arcs are a later task.
//
// Cost: read_plane, read_rect (plus read_polygon for a polygon profile), op_length twice, then
// extrude_polygon's — polygon_ring's O(n^2) crossing test plus make_prism's checks — or, for a rect
// with corner_radius, extrude_rounded_rect and extrude_ring_roles, or, for a polygon with
// corner_radius, extrude_rounded_polygon.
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
#include "cad/ops/extrude_rect.hpp"
#include "cad/ops/extrude_roles.hpp"
#include "cad/ops/extrude_rounded_polygon.hpp"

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
// 6. op_length of "corner_radius". missing means there is no corner_radius and steps 7 to 9 run.
//    Any other error than none gives RunError::argument with cr's error, stmt and expr (corner_radius
//    0 is not_positive at its statement, a statement written twice duplicate, one with no value
//    bad_form). An error-free corner_radius runs extrude_rounded_rect with the rect, cr.mm, pl.axis,
//    pl.offset, the height in mm and ctx.tol on a rect profile, or extrude_rounded_polygon with the
//    polygon's points and the same four values on a polygon profile: a failure is RunError::op with
//    op_error = its error as an integer and stmt = the op (a radius too large for the rectangle, or
//    for one of the polygon's sides, arrives as ExtrudeError::ring), on success the names are
//    op.name + "." + role for every role of extrude_ring_roles (rect) or the result's roles
//    (polygon), the body moves in and steps 7 to 9 are not run.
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
  LengthArg cr = op_length(*ctx.tree, op.stmt, "corner_radius", ctx.params, ctx.file_factor);
  if (cr.error != ArgError::none && cr.error != ArgError::missing) {
    out.error = RunError::argument;
    out.arg = cr.error;
    out.stmt = cr.stmt;
    out.expr = cr.expr;
    return out;
  }
  if (cr.error == ArgError::none) {
    if (rect.error != ProfileError::none) {
      cad::ops::ExtrudeRoundedPolygonResult ep = cad::ops::extrude_rounded_polygon(
          poly.points, cr.mm, pl.axis, pl.offset, h.mm, ctx.tol);
      if (ep.error != cad::ops::ExtrudeError::none) {
        out.error = RunError::op;
        out.op_error = static_cast<std::uint8_t>(ep.error);
        out.stmt = op.stmt;
        return out;
      }
      std::vector<std::string> rounded_names;
      rounded_names.reserve(ep.roles.size());
      for (const std::string& role : ep.roles) {
        rounded_names.push_back(op.name + "." + role);
      }
      state.body = std::move(ep.body);
      state.names = std::move(rounded_names);
      return out;
    }
    cad::ops::ExtrudeRectResult er = cad::ops::extrude_rounded_rect(
        rect.center, rect.size, cr.mm, pl.axis, pl.offset, h.mm, ctx.tol);
    if (er.error != cad::ops::ExtrudeError::none) {
      out.error = RunError::op;
      out.op_error = static_cast<std::uint8_t>(er.error);
      out.stmt = op.stmt;
      return out;
    }
    std::vector<std::string> roles = cad::ops::extrude_ring_roles(er.body, pl.axis);
    std::vector<std::string> names;
    names.reserve(roles.size());
    for (const std::string& role : roles) {
      names.push_back(op.name + "." + role);
    }
    state.body = std::move(er.body);
    state.names = std::move(names);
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
