// run_extrude.hpp — the runner of `op extrude`: the first op of a part with no body makes that body
// (D-015, SPEC §4). It reads plane and offset (read_plane), the profile (read_rect, or read_slot
// when the profile is not a rect, or read_circle when it is neither, or read_polygon_or_sketch when it
// is none of those, or read_sketch_outline for a sketch whose loop holds an arc), height and
// corner_radius (op_length), extrudes the profile points with
// extrude_polygon, a rect with corner_radius with extrude_rounded_rect, a polygon with
// corner_radius with extrude_rounded_polygon, a slot with extrude_slot, a circle with
// extrude_circle, or the outline of a sketch whose loop holds an arc with extrude_outline, and names
// the faces op.name + "." + role.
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
//     op extrude "link" {
//       profile slot(center: (50, 30), size: (40, 12))
//       height 5
//     }
//
// builds the slot-shaped link with the faces link.end, link.start, link.side[-Y], link.round[+X],
// link.side[+Y], link.round[-X].
//
//     op extrude "post" {
//       profile circle(center: (50, 30), diameter: 40)
//       height 20
//     }
//
// builds the cylinder with the faces post.side, post.start, post.end.
//
//     op sketch "d" {
//       point a(0, 0)
//       point b(40, 0)
//       point m(20, 0)
//       line a b
//       arc b a m
//       fix a
//       fix b
//       fix m
//     }
//     op extrude "body" {
//       plane XY
//       offset 0
//       profile sketch(d)
//       height 10
//     }
//
// builds the prism over the half disc with the faces body.end, body.start, body.side[1] — the plane
// under the sketch's line a b — and body.side[2] — the cylinder under its arc b a m.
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
// the polygon's sides fails there as ExtrudeError::ring. corner_radius with a slot profile is
// refused with ArgError::bad_form at the corner_radius statement: a slot's ends are round by
// definition, so a corner radius has nothing to round, and ignoring the statement would hide a
// mistake. corner_radius with a circle profile is refused the same way: a circle has no corners.
//
// A profile written as `rect` gets its sides named by direction (extrude_rect_roles), one written as
// `polygon` by number (extrude_polygon_roles): the name follows what the file says. A rect with
// corner_radius gets the roles of extrude_ring_roles, which names each corner as well as each side.
// A polygon with corner_radius gets the roles extrude_rounded_polygon returns, one per face of the
// body in face order, as in the `wing` example above. A slot gets the roles extrude_slot returns,
// one per face of the body in face order, as in the `link` example above. A circle gets the roles
// extrude_circle returns, one per face of the body in face order: side, start, end, because the
// cylinder's first face is its wall.
// `profile sketch(<name>)` is such a polygon profile too: read_polygon_or_sketch answers it with the
// polygon of the solved sketch of that name, written above this op in the same block (D-050), and
// everything above applies to that outline as to an inline polygon — corner_radius rounds its convex
// corners, the sides are numbered along it, and the checks of the polygon builder are its checks. For a
// sketch the outline runs as its lines are walked from the first line (sketch_loop), so side[1] is the
// side under the sketch's first line.
// A sketch whose loop holds an arc is not a polygon: read_polygon_or_sketch answers it with
// ProfileError::sketch_arc, and the op then reads the same sketch with read_sketch_outline and builds
// its edges with extrude_outline (D-056 point 4) — the prism over the outline, named end, start and
// side[k] for the face over the loop's k-th edge, a plane under a line and a cylinder under an arc.
// corner_radius with such a profile is refused with ProfileError::sketch_arc at the profile statement,
// naming the sketch: a corner between a line and an arc is a fillet no ring constructor makes yet, and
// ignoring the statement would build a different part with no error. A sketch of lines only stays a
// polygon, so its names and its corner_radius are as above. Pocket, contour and revolve read their
// profile with read_polygon_or_sketch too and still refuse a loop that holds an arc.
// A `polygon` profile with arcs is read by none of the four readers; read_polygon_or_sketch answers it
// from read_polygon, which reports an unknown shape.
//
// Cost: read_plane, read_rect (plus read_slot for a profile that is not a rect, plus read_circle for
// one that is neither, plus read_polygon_or_sketch for one that is none of those, plus
// read_sketch_outline once for a sketch whose loop holds an arc), op_length twice, then
// extrude_polygon's — polygon_ring's O(n^2) crossing test plus make_prism's checks — or, for a rect
// with corner_radius, extrude_rounded_rect and extrude_ring_roles, or, for a polygon with
// corner_radius, extrude_rounded_polygon, or, for a slot, extrude_slot, or, for a circle,
// extrude_circle, or, for an outline built from such a sketch, extrude_outline.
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
#include "cad/model/profile_circle.hpp"
#include "cad/model/profile_polygon.hpp"
#include "cad/model/profile_sketch.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/ops/extrude.hpp"
#include "cad/ops/extrude_circle.hpp"
#include "cad/ops/extrude_outline.hpp"
#include "cad/ops/extrude_rect.hpp"
#include "cad/ops/extrude_roles.hpp"
#include "cad/ops/extrude_rounded_polygon.hpp"
#include "cad/ops/extrude_slot.hpp"

namespace cad::model {

// Runs `op extrude` on `state`, which it writes only on success. The steps, in order; the first
// failure ends the call with state unchanged and RunResult's other fields at their defaults:
// 1. a part that already has a body: RunError::op with op_error = ExtrudeError::onto_body.
// 2. a patterned op name ("body[1..2]"): RunError::count.
// 3. read_plane: RunError::argument with arg = its error and its stmt and expr.
// 4. read_rect. unknown_shape means the profile is not a rect, so read_slot reads it: a slot is
//    remembered and built at step 8. read_slot's error other than none gives RunError::profile with
//    slot's error, stmt and expr; its unknown_shape means read_circle reads the profile: a circle is
//    remembered and built at step 7, and circle's error other than none gives RunError::profile with
//    circle's error, stmt and expr; its unknown_shape means read_polygon_or_sketch reads a polygon:
//    its error gives RunError::profile; its sketch_arc means the sketch's loop holds an arc, so
//    read_sketch_outline reads the same sketch: an outline is remembered and built at step 6a, and
//    outline's error other than none gives RunError::profile with outline's error, stmt and expr.
//    Any other rect error gives RunError::profile with rect's error, stmt and expr.
// 5. op_length of "height": RunError::argument with h's error, stmt and expr.
// 6. op_length of "corner_radius". missing means there is no corner_radius; step 7 then builds a
//    circle, step 8 a slot, steps 9 to 11 a rect or a polygon. Any other error than none gives
//    RunError::argument with cr's error, stmt and expr (corner_radius 0 is not_positive at its
//    statement, a statement written twice duplicate, one with no value bad_form). On a slot or a
//    circle profile an error-free corner_radius gives RunError::argument with arg = bad_form and
//    stmt = cr's statement. On a rect or a polygon profile an error-free corner_radius runs
//    extrude_rounded_rect with the rect, cr.mm, pl.axis, pl.offset, the height in mm and ctx.tol on
//    a rect profile, or extrude_rounded_polygon with the polygon's points and the same four values
//    on a polygon profile: a failure is RunError::op with op_error = its error as an integer and
//    stmt = the op (a radius too large for the rectangle, or for one of the polygon's sides, arrives
//    as ExtrudeError::ring), on success the names are op.name + "." + role for every role of
//    extrude_ring_roles (rect) or the result's roles (polygon), the body moves in and steps 9 to 11
//    are not run.
// 6a. an outline profile (the sketch_arc of step 4). Runs before step 7. An error-free
//     corner_radius gives RunError::profile with profile = sketch_arc, stmt = poly.stmt and
//     expr = poly.expr. Otherwise extrude_outline with outline.edges, pl.axis, pl.offset, the height
//     in mm and ctx.tol: a failure is RunError::op with op_error = its error as an integer and
//     stmt = the op (an outline that crosses itself arrives as ExtrudeError::ring); on success the
//     names are op.name + "." + role for every role of the result, the body moves in, and no later
//     step runs.
// 7. a circle profile: extrude_circle with the circle's center and diameter, pl.axis, pl.offset, the
//    height in mm and ctx.tol. A failure is RunError::op with op_error = its error as an integer and
//    stmt = the op; on success the names are op.name + "." + role for every role the result returns,
//    the body moves in, and steps 9 to 11 are not run.
// 8. a slot profile: extrude_slot with the slot's center and size, pl.axis, pl.offset, the height in
//    mm and ctx.tol. A failure is RunError::op with op_error = its error as an integer and stmt = the
//    op (a square slot arrives as ExtrudeError::ring); on success the names are
//    op.name + "." + role for every role the result returns, the body moves in, and steps 9 to 11
//    are not run.
// 9. the points: a rect's four corners (u0, v0), (u1, v0), (u1, v1), (u0, v1) from its center and
//    size, or the polygon's points.
// 10. extrude_polygon with the points, pl.axis, pl.offset, the height in mm and ctx.tol: a failure is
//     RunError::op with op_error = its error as an integer and stmt = the op.
// 11. the names: op.name + "." + role for every face, the roles from extrude_rect_roles for a rect
//     and extrude_polygon_roles for a polygon; the body moves in and state.names with it.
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
  RectResult slot;
  bool is_slot = false;
  CircleResult circle;
  bool is_circle = false;
  OutlineResult outline;
  bool is_outline = false;
  if (rect.error == ProfileError::unknown_shape) {
    slot = read_slot(*ctx.tree, op.stmt, ctx.params, ctx.file_factor);
    if (slot.error == ProfileError::none) {
      is_slot = true;
    } else if (slot.error != ProfileError::unknown_shape) {
      out.error = RunError::profile;
      out.profile = slot.error;
      out.stmt = slot.stmt;
      out.expr = slot.expr;
      return out;
    } else {
      circle = read_circle(*ctx.tree, op.stmt, ctx.params, ctx.file_factor);
      if (circle.error == ProfileError::none) {
        is_circle = true;
      } else if (circle.error != ProfileError::unknown_shape) {
        out.error = RunError::profile;
        out.profile = circle.error;
        out.stmt = circle.stmt;
        out.expr = circle.expr;
        return out;
      } else {
        poly = read_polygon_or_sketch(ctx, op.stmt);
        if (poly.error == ProfileError::sketch_arc) {
          // The loop holds an arc, so it is not a polygon; the outline is what gets built.
          outline = read_sketch_outline(ctx, op.stmt);
          if (outline.error != ProfileError::none) {
            out.error = RunError::profile;
            out.profile = outline.error;
            out.stmt = outline.stmt;
            out.expr = outline.expr;
            return out;
          }
          is_outline = true;
        } else if (poly.error != ProfileError::none) {
          out.error = RunError::profile;
          out.profile = poly.error;
          out.stmt = poly.stmt;
          out.expr = poly.expr;
          return out;
        }
      }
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
  if (is_outline) {
    if (cr.error == ArgError::none) {
      out.error = RunError::profile;
      out.profile = ProfileError::sketch_arc;
      out.stmt = poly.stmt;
      out.expr = poly.expr;
      return out;
    }
    cad::ops::ExtrudeOutlineResult eo =
        cad::ops::extrude_outline(outline.edges, pl.axis, pl.offset, h.mm, ctx.tol);
    if (eo.error != cad::ops::ExtrudeError::none) {
      out.error = RunError::op;
      out.op_error = static_cast<std::uint8_t>(eo.error);
      out.stmt = op.stmt;
      return out;
    }
    std::vector<std::string> outline_names;
    outline_names.reserve(eo.roles.size());
    for (const std::string& role : eo.roles) {
      outline_names.push_back(op.name + "." + role);
    }
    state.body = std::move(eo.body);
    state.names = std::move(outline_names);
    return out;
  }
  if (is_circle) {
    if (cr.error == ArgError::none) {
      out.error = RunError::argument;
      out.arg = ArgError::bad_form;
      out.stmt = cr.stmt;
      return out;
    }
    cad::ops::ExtrudeCircleResult ec = cad::ops::extrude_circle(
        circle.center, circle.diameter, pl.axis, pl.offset, h.mm, ctx.tol);
    if (ec.error != cad::ops::ExtrudeError::none) {
      out.error = RunError::op;
      out.op_error = static_cast<std::uint8_t>(ec.error);
      out.stmt = op.stmt;
      return out;
    }
    std::vector<std::string> circle_names;
    circle_names.reserve(ec.roles.size());
    for (const std::string& role : ec.roles) {
      circle_names.push_back(op.name + "." + role);
    }
    state.body = std::move(ec.body);
    state.names = std::move(circle_names);
    return out;
  }
  if (is_slot) {
    if (cr.error == ArgError::none) {
      out.error = RunError::argument;
      out.arg = ArgError::bad_form;
      out.stmt = cr.stmt;
      return out;
    }
    cad::ops::ExtrudeSlotResult es =
        cad::ops::extrude_slot(slot.center, slot.size, pl.axis, pl.offset, h.mm, ctx.tol);
    if (es.error != cad::ops::ExtrudeError::none) {
      out.error = RunError::op;
      out.op_error = static_cast<std::uint8_t>(es.error);
      out.stmt = op.stmt;
      return out;
    }
    std::vector<std::string> slot_names;
    slot_names.reserve(es.roles.size());
    for (const std::string& role : es.roles) {
      slot_names.push_back(op.name + "." + role);
    }
    state.body = std::move(es.body);
    state.names = std::move(slot_names);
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
