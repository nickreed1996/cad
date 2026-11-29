// profile_shape.hpp — one reading of an op's `profile` and `corner_radius` statements, as one
// record.
//
// The ops that build a solid from a profile all need the same two answers: which shape the
// profile asks for, and that shape's numbers. `op extrude` and `op contour` (D-019) share this
// reading instead of each reading the statements itself.
//
//   op contour "c" { profile rect(center: (50, 30), size: (40, 12)); corner_radius 3 }
//   // kind rounded_rect, center (50, 30), size (40, 12), radius 3
//
// On success run.error == RunError::none and the fields of `kind` are set, every length in
// millimetres. Every other field keeps its default.
//
//   kind             fields set
//   rect             center, size
//   rounded_rect     center, size, radius
//   polygon          points
//   rounded_polygon  points, radius
//   slot             center, size
//   circle           center, diameter
//
// The readers are asked in a fixed order: rect, slot, circle, polygon or sketch. A reader answers
// ProfileError::unknown_shape when the profile is another shape, and that alone moves on to the
// next reader; any other answer is the failure, so a `slot(...)` with a bad size is reported by
// the slot reader rather than surfacing as "unknown shape" from the polygon reader after it.
// The last reader is read_polygon_or_sketch, which answers for `profile polygon(...)` and for
// `profile sketch(<name>)`: the latter gives kind polygon, or rounded_polygon when the op gives a
// corner_radius, with the points of the solved sketch of that name written above the op (D-050).
// It is last, so its unknown_shape is a failure like any other: no reader is left to ask.
//
// corner_radius is refused on a slot and a circle. A slot's ends and a circle are round by
// definition, so the statement has nothing to round, and ignoring it would hide a mistake.
//
// Not checked here: whether the shape can be built (a radius too large for the rect, a polygon
// that crosses itself). That is the solid builder's business.
//
// Cost: the readers' own, O(statements in the op block) each. Reads its inputs only.

#pragma once

#include <array>
#include <cstdint>
#include <utility>
#include <vector>

#include "cad/model/op_args.hpp"
#include "cad/model/op_list.hpp"
#include "cad/model/profile.hpp"
#include "cad/model/profile_circle.hpp"
#include "cad/model/profile_polygon.hpp"
#include "cad/model/profile_sketch.hpp"
#include "cad/model/run_ops.hpp"

namespace cad::model {

// Which of the six shapes an op's profile asks for. A rect or a polygon that gives a
// corner_radius becomes the rounded kind; a slot or a circle never does.
enum class ProfileKind : std::uint8_t {
  rect,
  rounded_rect,
  polygon,
  rounded_polygon,
  slot,
  circle,
};

// One op's profile and corner radius. On success run.error == RunError::none and only the fields
// of kind are set, as in the table at the top of this file. On failure run says why and where and
// everything else is default: kind rect, zeros, no points.
struct ProfileShape {
  RunResult run;
  ProfileKind kind = ProfileKind::rect;
  std::array<double, 2> center{0.0, 0.0};
  std::array<double, 2> size{0.0, 0.0};
  double diameter = 0.0;
  double radius = 0.0;
  std::vector<std::array<double, 2>> points;
};

// Reads the `profile` and `corner_radius` statements of one op.
// Inputs: ctx, of which ctx.tree, ctx.params and ctx.file_factor are used, and op, whose op.stmt
// is the op block the statements are read from. All lengths of the result are in millimetres, the
// readers having applied the file's factor.
// Returns the shape as in the table at the top of this file. A profile no reader accepts, or one
// that its own reader refuses, gives run.error == RunError::profile with run.profile, run.stmt and
// run.expr from that reader and no later reader asked. A corner_radius that cannot be read as a
// length gives run.error == RunError::argument with run.arg, run.stmt and run.expr from the
// argument; a missing one is not an error and leaves radius at 0. A corner_radius on a slot or a
// circle gives run.error == RunError::argument with run.arg == ArgError::bad_form, run.stmt from
// the argument and run.expr left 0. Whether the shape can be built is not checked.
// Thread safety: reads its inputs only.
inline ProfileShape read_profile_shape(const OpContext& ctx, const OpRecord& op) {
  // A failure always carries a fresh record, never one holding part of a shape.
  const auto fail_profile = [](ProfileError err, cad::lang::StmtId stmt,
                               cad::lang::ExprId expr) {
    ProfileShape out;
    out.run.error = RunError::profile;
    out.run.profile = err;
    out.run.stmt = stmt;
    out.run.expr = expr;
    return out;
  };
  const auto fail_arg = [](ArgError err, cad::lang::StmtId stmt, cad::lang::ExprId expr) {
    ProfileShape out;
    out.run.error = RunError::argument;
    out.run.arg = err;
    out.run.stmt = stmt;
    out.run.expr = expr;
    return out;
  };

  ProfileShape shape;
  ProfileKind kind = ProfileKind::rect;
  bool found = false;

  {
    RectResult r = read_rect(*ctx.tree, op.stmt, ctx.params, ctx.file_factor);
    if (r.error == ProfileError::none) {
      kind = ProfileKind::rect;
      shape.center = r.center;
      shape.size = r.size;
      found = true;
    } else if (r.error != ProfileError::unknown_shape) {
      return fail_profile(r.error, r.stmt, r.expr);
    }
  }
  if (!found) {
    RectResult s = read_slot(*ctx.tree, op.stmt, ctx.params, ctx.file_factor);
    if (s.error == ProfileError::none) {
      kind = ProfileKind::slot;
      shape.center = s.center;
      shape.size = s.size;
      found = true;
    } else if (s.error != ProfileError::unknown_shape) {
      return fail_profile(s.error, s.stmt, s.expr);
    }
  }
  if (!found) {
    CircleResult c = read_circle(*ctx.tree, op.stmt, ctx.params, ctx.file_factor);
    if (c.error == ProfileError::none) {
      kind = ProfileKind::circle;
      shape.center = c.center;
      shape.diameter = c.diameter;
      found = true;
    } else if (c.error != ProfileError::unknown_shape) {
      return fail_profile(c.error, c.stmt, c.expr);
    }
  }
  if (!found) {
    PolygonResult p = read_polygon_or_sketch(ctx, op.stmt);
    if (p.error != ProfileError::none) {
      return fail_profile(p.error, p.stmt, p.expr);
    }
    kind = ProfileKind::polygon;
    shape.points = std::move(p.points);
  }

  LengthArg cr = op_length(*ctx.tree, op.stmt, "corner_radius", ctx.params, ctx.file_factor);
  if (cr.error == ArgError::missing) {
    shape.kind = kind;
    return shape;
  }
  if (cr.error != ArgError::none) {
    return fail_arg(cr.error, cr.stmt, cr.expr);
  }
  if (kind == ProfileKind::slot || kind == ProfileKind::circle) {
    ProfileShape out;
    out.run.error = RunError::argument;
    out.run.arg = ArgError::bad_form;
    out.run.stmt = cr.stmt;
    return out;
  }

  shape.radius = cr.mm;
  shape.kind = kind;
  if (kind == ProfileKind::rect) {
    shape.kind = ProfileKind::rounded_rect;
  } else if (kind == ProfileKind::polygon) {
    shape.kind = ProfileKind::rounded_polygon;
  }
  return shape;
}

}  // namespace cad::model
