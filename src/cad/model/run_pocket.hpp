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
//   op pocket "boss_seat" {
//     setup top
//     profile circle(center: (50, 30), diameter: 12)
//     depth 8
//   }
//
//   op pocket "key_slot" {
//     setup top
//     profile slot(center: (50, 30), size: (40, 12))
//     depth 8
//   }
//
//   op pocket "wedge" {
//     setup top
//     profile polygon((30, 20), (70, 20), (50, 45))
//     depth 8
//   }
//
// The build dispatches on OpKind::pocket and calls this once per op; that build task comes later.
//
// Six paths. The profile shape decides first: the four readers are asked in turn — read_rect answers
// unknown_shape for a profile that is not a rect, read_circle then takes the statement and answers
// unknown_shape for a profile that is not a circle, then read_slot and then read_polygon_or_sketch
// each answer unknown_shape the same way for a shape that is not their own — and a shape none of them
// takes is reported at the profile statement. A `circle` is a flat-bottomed round pocket cut by
// round_hole, a `slot` a flat-bottomed slot cut by slot_pocket and a `polygon` a flat-bottomed pocket
// whose outline is the points the file lists — or, for `profile sketch(<name>)`, the outline of the
// sketch named there (see below) — cut by polygon_pocket, or by rounded_polygon_pocket when the op has
// a corner_radius statement; a `rect` is cut by one of two methods, and
// corner_radius decides which. A sixth path opens when the sketch's loop holds an arc: the profile
// reader answers sketch_arc, read_sketch_outline reads the loop's edges of lines and arcs instead,
// and outline_pocket cuts them and polygon_roles names the faces the cut makes (see below).
// Without corner_radius the pocket has square corners:
// pocket (T-125) subtracts a box tool with the planar boolean, and its result is named like any
// boolean op — carry_names and split_names through
// name_boolean_result (run_ops.hpp). With corner_radius the two corner walls of each corner are
// cylindrical, which the planar boolean cannot cut, so rounded_pocket (T-133) builds the faces with
// the Euler operators instead. round_hole, rounded_pocket, slot_pocket, polygon_pocket and
// rounded_polygon_pocket are all recesses, and a recess works only for a profile lying strictly inside
// one planar face of the body
// (docs/algorithms/recess.md): a rounded, a round, a slot or a polygon pocket that would cross an edge
// is refused, not approximated, and the body's old faces keep their names.
//
// Why a circle's cylinder is `wall` and not `bore`: the role names belong to the op type, so a rule
// that asks for a pocket's walls finds them. A hole is drilled and its cylinder is a bore — it carries
// the thread or the fit — while a pocket's cylinder is what the end mill leaves behind, and one wall
// needs no side. Why corner_radius on a circle is an error rather than a statement to ignore: a
// statement that changes nothing lets two files that differ mean the same part.
//
// Why corner_radius on a slot is refused for the same reason, and why a slot is not written as a rect
// with corner_radius: a slot's ends are half circles of its width, so the statement could only repeat
// that size or contradict it. A rounded rectangle is not a slot either: it needs a straight part on all
// four sides, and a slot is what the drawing says, so the file says slot.
//
// Why corner_radius on a polygon rounds the outline: a cutter cannot leave the convex corners of the
// outline — the pocket's inside corners — sharp, so the one radius rounds all of them; the reflex
// corners stay sharp. rounded_polygon_pocket (T-236) cuts the rounded outline and
// rounded_polygon_roles (T-238) names its faces: wall[<edge>] for the wall under each edge of the
// file's list and corner[<point>] for the rounded face at each convex point, both numbered by the
// file's order. The op of the example above named p — `profile polygon((20, 10), (60, 10), (40, 40))`
// with `corner_radius 3` — gives p.floor, p.wall[1], p.wall[2], p.wall[3], p.corner[1], p.corner[2],
// p.corner[3]. A radius too large for the outline is refused by the ring (RecessOpError::ring),
// reported at the op like any other outline the recess refuses.
//
// Why a polygon's walls are numbered and not named by the side they face: the walls may face any way and
// two of them may face the same way, so only the file's edge order tells them apart. wall[k] is the wall
// under the file's edge from point k to point k + 1, the closing edge last, and the numbers follow the
// file whichever way round its points are listed and whichever side of the part is cut.
//
// Why `profile sketch(<name>)` needs no path of its own while its loop holds no arc:
// read_polygon_or_sketch answers it with the polygon of the solved sketch of that name, written above
// this op in the same block (D-050), and everything above applies to that outline as to an inline
// polygon — corner_radius rounds it, the walls are numbered along it, and the checks of the polygon
// builder are its checks. For a sketch the outline runs as its lines are walked from the first line
// (sketch_loop), so wall[1] is the wall under the sketch's first line.
//
// Why a loop that holds an arc goes to outline_pocket: a polygon's corners cannot carry an arc, so
// read_polygon_or_sketch answers sketch_arc and read_sketch_outline reads the loop's edges instead —
// every line and arc, with each arc's center and the way the loop passes it (D-056 point 1). Such a
// pocket is the recess of that outline when every arc bulges out of the pocket: floor `floor`, and the
// walls wall[k] along the loop, a plane under a line and a cylinder under an arc, wall[k] under the
// loop's k-th edge (D-056 point 5). corner_radius with such a profile is refused as sketch_arc, not
// ignored: this op has no fillet between a line and an arc yet. An arc that turns into the pocket is
// outline_pocket's own refusal, clockwise_arc, reported at the op. The polygon reader stays first, so a
// sketch of lines only stays the polygon it was — the same names and the same corner_radius as the
// inline polygon listing the same points — and only sketch_arc sends the op to the outline.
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
// RunError::op, RecessOpError for the rounded, the round, the slot and the polygon one under
// RunError::recess.
//
// Why a recess's names need no carry or split step: the Euler operators append the recess's faces
// after the body's old ones, so every old face keeps its index and therefore its name, and the face
// cut into gains a hole loop but is not cut into pieces, which is the one case where a face keeps its
// name unchanged (docs/algorithms/naming.md, "Splits"). The new faces are named
// <op name> + "." + <role>, from recess_roles (T-135) or, for a slot, slot_roles (T-213) or, for a
// polygon, polygon_roles (T-221) or rounded_polygon_roles (T-238), whose entries for the appended
// faces come after the old faces'
// indices.
//
// On the bracket, after top_face, a pocket named cable_slot leaves the six names of the milled stock
// and appends cable_slot.floor, cable_slot.wall[-Y], cable_slot.corner[+X-Y], cable_slot.wall[+X], ...
// (the role table of docs/algorithms/naming.md, SPEC §3.1). A round pocket named boss_seat appends
// boss_seat.wall, boss_seat.floor, in that order. A slot pocket named key_slot appends key_slot.floor
// first, then its four walls, each named by where it is: the two planar walls as key_slot.wall[-Y] and
// key_slot.wall[+Y], the two half-cylinder ends as key_slot.end[+X] and key_slot.end[-X]. A polygon
// pocket named wedge appends wedge.floor first, then one wedge.wall[k] per edge of the outline, k from 1
// in the file's edge order — for the example above wedge.floor, wedge.wall[1], wedge.wall[2],
// wedge.wall[3].
//
// Cost: the op's own (pocket's, rounded_pocket's, round_hole's, slot_pocket's, polygon_pocket's or
// rounded_polygon_pocket's) plus
// the roles function's one pass over the op's floor and wall lists — recess_roles for the rounded and
// the round pocket, slot_roles for a slot, polygon_roles for a polygon or rounded_polygon_roles for a
// rounded polygon — with one curve point per
// cylindrical wall.
// The square path adds name_boolean_result's cost — two face_neighbours calls and the two naming
// passes (run_ops.hpp); the rounded, the round, the slot and the polygon path only copy the old names
// and append the new ones.
//
// Thread safety: reads the OpContext and the OpRecord and writes only the PartState it is given, and
// the naming helpers read their inputs only, so two builds of different parts may run in parallel.
#pragma once

#include <array>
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
#include "cad/model/profile_circle.hpp"
#include "cad/model/profile_polygon.hpp"
#include "cad/model/profile_sketch.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/ops/face_mill.hpp"
#include "cad/ops/outline_pocket.hpp"
#include "cad/ops/pocket.hpp"
#include "cad/ops/polygon_pocket.hpp"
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

// Run a pocket op: for a `circle` profile the recess of round_hole; for a `slot` profile the recess
// of slot_pocket; for a `polygon` profile the recess of polygon_pocket, or of rounded_polygon_pocket
// when the op has a corner_radius statement; for a `rect` profile the
// boolean pocket with square corners when the op has no corner_radius statement, rounded_pocket when it
// has one. Inputs: state the part so far, ctx the
// tree, parameters, file unit factor, setups and body tolerance, op the op record (its name the base
// name of the new faces). On success error == none and state holds the new body and the new names; on
// failure error says which step failed and state is unchanged. Steps, the first failure ending the
// call:
//   1. s = op_setup(*ctx.tree, op.stmt, ctx.setups); setup unless none (arg = s.error, stmt = s.stmt).
//   2. rect = read_rect(*ctx.tree, op.stmt, ctx.params, ctx.file_factor). When rect.error ==
//      ProfileError::unknown_shape the profile is not a rect, so circle = read_circle(*ctx.tree,
//      op.stmt, ctx.params, ctx.file_factor); when circle.error == unknown_shape it is not a circle
//      either, so slot = read_slot(*ctx.tree, op.stmt, ctx.params, ctx.file_factor); when slot.error ==
//      unknown_shape it is not a slot either, so poly = read_polygon_or_sketch(ctx, op.stmt) — the
//      polygon of the solved sketch for `profile sketch(<name>)`, else the polygon of the profile
//      statement — and profile unless poly.error is none (profile = poly.error, stmt = poly.stmt,
//      expr = poly.expr) — a shape no reader takes is unknown_shape again, at the same statement and
//      call. Any other slot error is reported the same way from slot, any other circle error from
//      circle, any other rect error from rect. A profile that gets past this step with rect.error,
//      circle.error and slot.error all unknown_shape is a polygon; with rect.error and circle.error
//      unknown_shape and slot.error none it is a slot; with rect.error unknown_shape and circle.error
//      none it is a circle.
//   3. d = op_length(*ctx.tree, op.stmt, "depth", ctx.params, ctx.file_factor); argument unless none
//      (arg, stmt, expr from d).
//   4. cr = op_length(*ctx.tree, op.stmt, "corner_radius", ctx.params, ctx.file_factor); argument
//      unless cr.error is none or missing (arg, stmt, expr from cr). (So `corner_radius 0` is an
//      error: leave the statement out for square corners.)
//   4b. A circle or a slot with cr.error == none: argument (arg = ArgError::bad_form,
//      stmt = cr.stmt, expr 0). (Neither the circle nor the slot has corners this op rounds.)
//   5. access = ctx.setups[s.index].access.
//   5b. A circle:
//        rc = cad::ops::round_hole(state.body, access, circle.center, 0.5 * circle.diameter, d.mm,
//        ctx.tol); recess unless none (op_error = static_cast<std::uint8_t>(rc.error),
//        stmt = op.stmt);
//        axis from cad::ops::detail::access_axis(access, axis, positive) (it holds: round_hole
//        checked it); roles = cad::ops::recess_roles(rc.body, rc.topo, axis, true) with every role
//        equal to "bore" replaced by "wall"; names = recess_names(state.names, op.name, roles);
//        state.body = std::move(rc.body); state.names = std::move(names).
//   5c. A slot:
//        rs = cad::ops::slot_pocket(state.body, access, slot.center, slot.size, d.mm, ctx.tol);
//        recess unless none (op_error = static_cast<std::uint8_t>(rs.error), stmt = op.stmt);
//        names = recess_names(state.names, op.name, cad::ops::slot_roles(rs.body, rs.topo));
//        state.body = std::move(rs.body); state.names = std::move(names).
//   5d. A polygon. cr.error == missing (square corners):
//        rp = cad::ops::polygon_pocket(state.body, access,
//        std::span<const std::array<double, 2>>(poly.points), d.mm, ctx.tol); recess unless none
//        (op_error = static_cast<std::uint8_t>(rp.error), stmt = op.stmt);
//        names = recess_names(state.names, op.name, cad::ops::polygon_roles(rp.body, rp.topo,
//        rp.reversed)); state.body = std::move(rp.body); state.names = std::move(names).
//      cr.error == none (rounded corners):
//        rp = cad::ops::rounded_polygon_pocket(state.body, access,
//        std::span<const std::array<double, 2>>(poly.points), d.mm, cr.mm, ctx.tol); recess unless
//        none the same way; names = recess_names(state.names, op.name,
//        cad::ops::rounded_polygon_roles(rp.body, rp.topo, rp.reversed)); state.body and state.names
//        replaced the same way.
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
  // 2. the profile: a rect, else a circle, else a slot, else a polygon, each reader answering
  // unknown_shape for a shape that is not its own.
  const RectResult rect = read_rect(*ctx.tree, op.stmt, ctx.params, ctx.file_factor);
  CircleResult circle;
  RectResult slot;
  PolygonResult poly;
  OutlineResult outline;
  bool is_outline = false;
  if (rect.error == ProfileError::unknown_shape) {
    circle = read_circle(*ctx.tree, op.stmt, ctx.params, ctx.file_factor);
    if (circle.error == ProfileError::unknown_shape) {
      slot = read_slot(*ctx.tree, op.stmt, ctx.params, ctx.file_factor);
      if (slot.error == ProfileError::unknown_shape) {
        poly = read_polygon_or_sketch(ctx, op.stmt);
        if (poly.error == ProfileError::sketch_arc) {
          // The sketch's loop holds an arc: the polygon reader cannot take it, the outline
          // reader can. Its failure, if any, is reported the way the polygon's was.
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
      } else if (slot.error != ProfileError::none) {
        out.error = RunError::profile;
        out.profile = slot.error;
        out.stmt = slot.stmt;
        out.expr = slot.expr;
        return out;
      }
    } else if (circle.error != ProfileError::none) {
      out.error = RunError::profile;
      out.profile = circle.error;
      out.stmt = circle.stmt;
      out.expr = circle.expr;
      return out;
    }
  } else if (rect.error != ProfileError::none) {
    out.error = RunError::profile;
    out.profile = rect.error;
    out.stmt = rect.stmt;
    out.expr = rect.expr;
    return out;
  }
  // A surviving unknown_shape from the rect, the circle and the slot readers is the one where
  // read_polygon_or_sketch succeeded, since any other outcome returned above: that and nothing else is
  // what makes the profile a polygon. A surviving unknown_shape from the rect and the circle with the
  // slot read fine is what makes it a slot; a surviving unknown_shape with the circle read fine is what
  // makes it a circle.
  const bool is_polygon = rect.error == ProfileError::unknown_shape &&
                          circle.error == ProfileError::unknown_shape &&
                          slot.error == ProfileError::unknown_shape;
  const bool is_slot = rect.error == ProfileError::unknown_shape &&
                       circle.error == ProfileError::unknown_shape &&
                       slot.error == ProfileError::none;
  const bool is_circle = rect.error == ProfileError::unknown_shape &&
                         circle.error == ProfileError::none;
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
  // 4b. a circle and a slot have no corners this op rounds, so a corner_radius that read
  // has no meaning to give.
  if ((is_circle || is_slot) && cr.error == ArgError::none) {
    out.error = RunError::argument;
    out.arg = ArgError::bad_form;
    out.stmt = cr.stmt;
    out.expr = 0;
    return out;
  }
  // 4c. an outline's profile is the sketch's loop; this op has no fillet between a line and an arc,
  // so a corner_radius that read has nothing to round. The refusal is the profile reader's own.
  if (is_outline && cr.error == ArgError::none) {
    out.error = RunError::profile;
    out.profile = ProfileError::sketch_arc;
    out.stmt = poly.stmt;
    out.expr = poly.expr;
    return out;
  }
  // 5. the access direction of the op's setup.
  const cad::math::Vec3 access = ctx.setups[s.index].access;
  if (is_circle) {
    // 5b. the circle: the recess of a round profile. Its cylinder is the wall an end mill leaves,
    // and a pocket's wall is named "wall", not the "bore" recess_roles gives a hole's cylinder.
    const cad::ops::RecessOpResult rc = cad::ops::round_hole(state.body, access, circle.center,
                                                             0.5 * circle.diameter, d.mm, ctx.tol);
    if (rc.error != cad::ops::RecessOpError::none) {
      out.error = RunError::recess;
      out.op_error = static_cast<std::uint8_t>(rc.error);
      out.stmt = op.stmt;
      return out;
    }
    std::uint8_t axis = 0;
    bool positive = false;
    (void)cad::ops::detail::access_axis(access, axis, positive);
    std::vector<std::string> roles = cad::ops::recess_roles(rc.body, rc.topo, axis, true);
    for (std::string& role : roles) {
      if (role == "bore")
        role = "wall";
    }
    std::vector<std::string> names = recess_names(state.names, op.name, roles);
    state.body = std::move(rc.body);
    state.names = std::move(names);
    return out;
  }
  if (is_slot) {
    // 5c. the slot: the recess of a slot profile. Its ends are half cylinders, so slot_roles names
    // them by the one side each has; the size goes over as written.
    const cad::ops::RecessOpResult rs =
        cad::ops::slot_pocket(state.body, access, slot.center, slot.size, d.mm, ctx.tol);
    if (rs.error != cad::ops::RecessOpError::none) {
      out.error = RunError::recess;
      out.op_error = static_cast<std::uint8_t>(rs.error);
      out.stmt = op.stmt;
      return out;
    }
    std::vector<std::string> names =
        recess_names(state.names, op.name, cad::ops::slot_roles(rs.body, rs.topo));
    state.body = std::move(rs.body);
    state.names = std::move(names);
    return out;
  }
  if (is_outline) {
    // 5e. the outline: the recess of the sketch's loop, arc and all. The walls are numbered by the
    // loop's edge order as a polygon's are, wall[k] under the loop's k-th edge, whether that wall is a
    // plane or a cylinder. An arc that turns into the pocket is the recess op's own refusal.
    const cad::ops::RecessOpResult ro =
        cad::ops::outline_pocket(state.body, access,
                                 std::span<const cad::geom::OutlineEdge>(outline.edges), d.mm,
                                 ctx.tol);
    if (ro.error != cad::ops::RecessOpError::none) {
      out.error = RunError::recess;
      out.op_error = static_cast<std::uint8_t>(ro.error);
      out.stmt = op.stmt;
      return out;
    }
    std::vector<std::string> names = recess_names(
        state.names, op.name, cad::ops::polygon_roles(ro.body, ro.topo, ro.reversed));
    state.body = std::move(ro.body);
    state.names = std::move(names);
    return out;
  }
  if (is_polygon) {
    // 5d. the polygon: the recess of the outline the file lists. The walls are numbered by the file's
    // edge order, since a polygon's walls may face any way. With a corner_radius the outline is
    // rounded first: rounded_polygon_pocket rounds its convex corners and rounded_polygon_roles
    // names the wall of each edge and the corner of each point.
    if (cr.error == ArgError::none) {
      const cad::ops::RecessOpResult rp = cad::ops::rounded_polygon_pocket(
          state.body, access, std::span<const std::array<double, 2>>(poly.points), d.mm, cr.mm,
          ctx.tol);
      if (rp.error != cad::ops::RecessOpError::none) {
        out.error = RunError::recess;
        out.op_error = static_cast<std::uint8_t>(rp.error);
        out.stmt = op.stmt;
        return out;
      }
      std::vector<std::string> names = recess_names(
          state.names, op.name, cad::ops::rounded_polygon_roles(rp.body, rp.topo, rp.reversed));
      state.body = std::move(rp.body);
      state.names = std::move(names);
      return out;
    }
    const cad::ops::RecessOpResult rp = cad::ops::polygon_pocket(
        state.body, access, std::span<const std::array<double, 2>>(poly.points), d.mm, ctx.tol);
    if (rp.error != cad::ops::RecessOpError::none) {
      out.error = RunError::recess;
      out.op_error = static_cast<std::uint8_t>(rp.error);
      out.stmt = op.stmt;
      return out;
    }
    std::vector<std::string> names = recess_names(
        state.names, op.name, cad::ops::polygon_roles(rp.body, rp.topo, rp.reversed));
    state.body = std::move(rp.body);
    state.names = std::move(names);
    return out;
  }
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
