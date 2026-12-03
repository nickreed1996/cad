// run_hole.hpp — run_hole(), the runner for the hole op: SPEC §0's mount holes and SPEC §4's hole.
// The op block:
//
//   op hole "mount[1..4]" {
//     setup top
//     type tapped "M5x0.8"
//     depth 10
//     pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))
//   }
//
//   op hole "bolt[1..4]" {
//     setup top
//     type drilled
//     diameter 6
//     depth 10
//     pattern circular(center: (50, 30), radius: 20, count: 4)
//   }
//
//   op hole "pin[1..3]" {
//     setup top
//     type drilled
//     diameter 6
//     pattern points((12, 10), (40, 22), (71, 48))
//     depth 10
//   }
//
//   op sketch "row" {
//     point a(10, 10)
//     point b(90, 10)
//     line a b
//   }
//
//   op hole "rail[1..4]" {
//     setup top
//     type drilled
//     diameter 6
//     depth 10
//     pattern along_curve(sketch(row), count: 4)
//   }
//
//   op hole "mount[1..6]" {
//     setup top
//     type drilled
//     diameter 6
//     pattern grid(origin: (20, 15), pitch: (30, 30), count: (3, 2))
//     depth 10
//     skip [2, 5]
//   }
//
//   op hole "clear[1..4]" {
//     setup top
//     type drilled
//     diameter 6.5
//     depth through
//     pattern grid(origin: (20, 15), pitch: (30, 30), count: (2, 2))
//   }
//
// The build dispatches on OpKind::hole and calls this once per op; that build task comes later.
//
// The `skip` statement lists instances of the pattern that are not made; read_skip (pattern_skip.hpp)
// reads it at step 5b, after the count check and before the first cut, so a bad list — a number
// outside the op's range, a number listed twice, a list of every instance — ends the call with
// RunError::pattern, that reader's error, statement and expression, and the state unchanged. The op
// above makes mount[1], mount[3], mount[4] and mount[6], each at its own pattern point.
//
// Why `skip` does not shorten the count rule: the pattern says where the instances are and the name's
// range numbers them all, skipped or not; step 5 still wants one pattern point per number in the
// range, and `skip` only says which of those are not made. If the range shrank with the list,
// removing a skip would renumber the holes after it — what SPEC §3.4.2 forbids.
//
// A skipped instance is not cut at all: no recess and no names, so a place where the hole could not be
// made (off the part, say) does not fail the op when that instance is skipped.
//
// The diameter the op cuts is read_hole_type's: a `type drilled` hole takes its own `diameter`
// statement, a `type tapped "M5x0.8"` hole takes the thread's tap drill — 4.2 for M5x0.8. The thread
// is an attribute of the hole, not geometry: the cut is the tap-drill cylinder (hole.hpp).
//
// Each drilled, tapped or reamed instance whose depth is a length is its own round_hole (T-133); one
// whose depth is `through` is its own round_hole_through (T-433). A hole's profile is one
// circle strictly inside the access face, which is the one case a recess is built for
// (docs/algorithms/recess.md, "Ops on top"), and the instances do not overlap, so one op's
// placement never sees another's. The points come
// from read_grid, read_circular, read_points or read_along_curve and are cut in that reader's index
// order (SPEC §3.4.1: a grid row-major, a circular pattern counter-clockwise from the start angle, a
// points pattern in the order the points are written, an along_curve pattern along the sketch's path
// from its start (D-057)), one round_hole per point, so the faces the op appends — and with them
// the names — come out in the same order in every build
// (D-004). The new faces of such an instance k are
// named <op>[first + k].bore and .floor, from recess_roles with hole true and recess_names
// (run_pocket.hpp): after the op above the part has mount[1].bore, mount[1].floor, mount[2].bore, ...
// mount[4].floor (SPEC §3.4, docs/algorithms/naming.md).
//
// `depth through` (D-065 points 1 and 5) is the argument-free depth: the Name `through` as the `depth`
// statement's only argument, with no value and no block. It says the hole goes right through the
// material, so the op reads no length; the depth is then the distance to the exit face, which the cut
// finds per instance. That is what the form is for: the name states the intent and does not change when
// the part gets thicker. Such an instance is cut with round_hole_through (T-433), from the access face
// through to the exit face, and named from recess_roles as the others are — the merged floor is dead
// and the build compacts it away (T-436), so a through instance keeps only <op>[first + k].bore, a
// through hole having no floor (D-065 point 5). A failing cut is reported exactly as a blind hole's is,
// and the state unchanged. A `type counterbored` or `type countersunk` hole refuses it with
// HoleError::through_not_supported under RunError::hole_type, at the `depth` statement with its
// `through` expression: the seat or cone and the through bore are a later decision.
//
// Two points of a `points` pattern in the same place do overlap: the second hole cannot be cut — there
// is no face left to cut into — and the op ends with RunError::recess reported with that instance's
// number.
//
// A `type counterbored` hole (D-025) is cut by counterbored_hole (T-300) instead: the counterbore of
// counterbore_diameter and counterbore_depth into the access face first, then the hole of diameter into
// the middle of the counterbore's floor. Both depths are measured from the access face, so the hole's
// own cut is depth - counterbore_depth deep and depth must be greater than counterbore_depth. Its four
// faces are the counterbore's wall, the seat the screw head rests on, the hole's wall and the hole's
// floor, named counterbore, seat, bore and floor in that order, so the op
//
//   op hole "clamp" {
//     setup top
//     type counterbored
//     diameter 5.5
//     depth 15
//     counterbore_diameter 9.5
//     counterbore_depth 5.5
//     pattern grid(origin: (50, 30), pitch: (1, 1), count: (1, 1))
//   }
//
// gives clamp.counterbore, clamp.seat, clamp.bore and clamp.floor. A failure of either cut is reported
// like a plain hole's — RecessOpError under RunError::recess against the op statement with the failing
// instance number — and the state unchanged.
//
// A `type countersunk` hole (D-026) is cut by countersunk_hole (T-306) instead: the mouth is tested as
// a round recess, the hole is cut, and the top of the hole's wall is turned into a cone. The statements
// give a diameter and the cone's INCLUDED angle, the cut takes a radius and the angle of one side, so
// both are halved. Its three faces are the cone, the hole's floor and the hole's wall below the cone,
// named countersink, floor and bore in the order the cut makes them, so the op
//
//   op hole "cover" {
//     setup top
//     type countersunk
//     diameter 5.5
//     depth 15
//     countersink_diameter 10.4
//     countersink_angle 90deg
//     pattern grid(origin: (50, 30), pitch: (1, 1), count: (1, 1))
//   }
//
// gives cover.countersink, cover.floor and cover.bore. A failure is reported like a plain hole's —
// RecessOpError under RunError::recess against the op statement with the failing instance number — and
// the state unchanged.
//
// The floor is flat. The drill point of SPEC §0's mount holes is a cone that would add a `tip` face,
// and that is a later task (docs/algorithms/recess.md, "Ops on top").
//
// Why every hole op needs a `pattern` for now: the instance points are all this reads, so an op whose
// name has no range still needs a pattern — a grid or a circular pattern of exactly one point — and
// its faces are then <op>.bore and <op>.floor. A `center` statement for a single hole is a later task.
//
// Why the four readers are asked in a fixed order — grid, then circular, then points, then
// along_curve: each reader knows one pattern and answers unknown_pattern for a pattern that is not its
// own, which is when the next reader is asked. Any other error is about a pattern the reader did
// recognise, and that is the error the user has to see — a grid with a bad pitch is not an unknown
// pattern. A pattern none of the four readers takes is reported as unknown_pattern by the along_curve
// reader, at the same statement and call.
//
// The arguments are read in a fixed order — setup, type, depth, pattern, the instance count against
// the name's range, then the skip list — and the first failure ends the call with the state
// unchanged, reported with the statement that caused it (and the expression, for an argument, a
// thread or a pattern component). A failing pattern count is reported against the pattern statement.
//
// Why the cut is done on a copy: if instance k fails, the instances before k must not be left in the
// part. The build stops at the failing op and reports it with the instance number, and the body and
// names it reports against are the ones from before the op — so nothing is committed until the whole
// op has cut.
//
// The op's own failure is RecessOpError under RunError::recess, reported against the op statement with
// the failing instance index (op.first + k) in RunResult::instance, 0 for an op with no range.
//
// Cost: one recess op per instance that is not skipped — two for a counterbored hole — each copying
// the body, plus one pass over the result's faces for the roles and one copy of the names per
// instance.
//
// Thread safety: reads the OpContext and the OpRecord and writes only the PartState it is given, and
// the naming helpers read their inputs only, so two builds of different parts may run in parallel.
#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include "cad/math/vec3.hpp"
#include "cad/model/hole.hpp"
#include "cad/model/op_args.hpp"
#include "cad/model/op_list.hpp"
#include "cad/model/pattern.hpp"
#include "cad/model/pattern_along.hpp"
#include "cad/model/pattern_circular.hpp"
#include "cad/model/pattern_points.hpp"
#include "cad/model/pattern_skip.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/model/run_pocket.hpp"
#include "cad/ops/countersunk_hole.hpp"
#include "cad/ops/face_mill.hpp"
#include "cad/ops/recess_op.hpp"
#include "cad/ops/roles.hpp"
#include "cad/ops/stepped_hole.hpp"

namespace cad::model {

// The name of instance k (0-based) of op: op.name with "[" + (op.first + k) + "]" appended when the
// op's name carried a range, op.name alone when it did not. So mount[1] for k = 0 of "mount[1..4]",
// and hole for any op named "hole" with no range.
inline std::string instance_name(const OpRecord& op, std::uint32_t k) {
  if (!op.pattern)
    return op.name;
  std::string out = op.name;
  out += '[';
  out += std::to_string(op.first + k);
  out += ']';
  return out;
}

// Run one hole op on state. Reads the op's arguments from ctx.tree, its access direction from
// ctx.setups, and evaluates its expressions against ctx.params with ctx.file_factor; cuts with
// ctx.tol. Depths and diameters are millimetres, and so are the two coordinates of each pattern point,
// which read_grid, read_circular, read_points or read_along_curve supplies; the points of a `points`
// pattern are cut in the order they are written, and those of an `along_curve` pattern along the
// sketch's path from its start (D-057), so instance k is the k-th place either way.
// The steps are numbered below; the first failure ends the call, reports the RunError with the
// statement (and expression) to blame, and leaves state as it was given. On success error == none and
// state holds every instance the op's skip list does not leave out — step 5b reads that list, and
// step 7 cuts no recess for an instance on it.
inline RunResult run_hole(PartState& state, const OpContext& ctx, const OpRecord& op) {
  RunResult out;
  // 1. the setup.
  const SetupRef s = op_setup(*ctx.tree, op.stmt, ctx.setups);
  if (s.error != ArgError::none) {
    out.error = RunError::setup;
    out.arg = s.error;
    out.stmt = s.stmt;
    return out;
  }
  // 2. the hole type and the diameter it cuts.
  const HoleSpec h = read_hole_type(*ctx.tree, op.stmt, ctx.params, ctx.file_factor);
  if (h.error != HoleError::none) {
    out.error = RunError::hole_type;
    out.hole = h.error;
    out.stmt = h.stmt;
    out.expr = h.expr;
    return out;
  }
  // The depth, read at step 3 only when the hole is not through; mm is 0.0 for a through hole.
  LengthArg d;
  // 3. the depth. `depth through` — the Name `through` as the statement's only argument, with no value
  // and no block — says the hole goes right through the material, so no length is read. Anything else
  // (including a `depth` statement that is not that one argument) is read as a length with the same
  // errors as before; a missing or duplicated `depth` reaches op_length the same way.
  const ArgStmt a = find_arg(*ctx.tree, op.stmt, "depth");
  cad::lang::ExprId through_expr = 0;
  bool through = false;
  if (a.error == ArgError::none) {
    const cad::lang::Statement& ds = ctx.tree->statements[a.stmt];
    if (ds.args.size() == 1U && !ds.has_value && !ds.has_block &&
        ctx.tree->exprs[ds.args[0]].kind == cad::lang::ExprKind::Name &&
        ctx.tree->exprs[ds.args[0]].text == "through") {
      through = true;
      through_expr = ds.args[0];
    }
  }
  if (through) {
    // Only drilled, tapped and reamed holes go through for now; the seat or cone of the other two
    // kinds and the through bore are a later decision.
    if (h.kind == HoleKind::counterbored || h.kind == HoleKind::countersunk) {
      out.error = RunError::hole_type;
      out.hole = HoleError::through_not_supported;
      out.stmt = a.stmt;
      out.expr = through_expr;
      return out;
    }
  } else {
    d = op_length(*ctx.tree, op.stmt, "depth", ctx.params, ctx.file_factor);
    if (d.error != ArgError::none) {
      out.error = RunError::argument;
      out.arg = d.error;
      out.stmt = d.stmt;
      out.expr = d.expr;
      return out;
    }
  }
  // 4. the pattern. Four readers in turn: the grid reader, then the circular reader once the grid
  // reader answered unknown_pattern, then the points reader once the circular reader answered the
  // same way, then the along_curve reader once the points reader answered the same way. Each answers
  // unknown_pattern for a pattern that is not its own. Any other error is about a pattern the reader
  // did recognise, and that is the error the user sees.
  std::vector<std::array<double, 2>> points;
  cad::lang::StmtId pattern_stmt = 0;
  const GridResult g = read_grid(*ctx.tree, op.stmt, ctx.params, ctx.file_factor);
  if (g.error == PatternError::unknown_pattern) {
    const CircularResult c = read_circular(*ctx.tree, op.stmt, ctx.params, ctx.file_factor);
    if (c.error == PatternError::unknown_pattern) {
      const PointsResult pl = read_points(*ctx.tree, op.stmt, ctx.params, ctx.file_factor);
      if (pl.error == PatternError::unknown_pattern) {
        const AlongResult al = read_along_curve(ctx, op.stmt);
        if (al.error != PatternError::none) {
          out.error = RunError::pattern;
          out.pattern = al.error;
          out.stmt = al.stmt;
          out.expr = al.expr;
          return out;
        }
        points = al.points;
        pattern_stmt = al.stmt;
      } else if (pl.error != PatternError::none) {
        out.error = RunError::pattern;
        out.pattern = pl.error;
        out.stmt = pl.stmt;
        out.expr = pl.expr;
        return out;
      } else {
        points = pl.points;
        pattern_stmt = pl.stmt;
      }
    } else if (c.error != PatternError::none) {
      out.error = RunError::pattern;
      out.pattern = c.error;
      out.stmt = c.stmt;
      out.expr = c.expr;
      return out;
    } else {
      points = c.points;
      pattern_stmt = c.stmt;
    }
  } else if (g.error != PatternError::none) {
    out.error = RunError::pattern;
    out.pattern = g.error;
    out.stmt = g.stmt;
    out.expr = g.expr;
    return out;
  } else {
    points = g.points;
    pattern_stmt = g.stmt;
  }
  // 5. the instance count against the name's range.
  const std::uint32_t n = op.pattern ? (op.last - op.first + 1U) : 1U;
  if (points.size() != static_cast<std::size_t>(n)) {
    out.error = RunError::count;
    out.stmt = pattern_stmt;
    return out;
  }
  // 5b. the skip list, over the instance numbers the op makes: base .. base + n - 1. Read before any
  // hole is cut, so a bad list is reported and nothing is committed.
  const std::uint32_t base = op.pattern ? op.first : 1U;
  const SkipResult sk = read_skip(*ctx.tree, op.stmt, ctx.params, base, base + (n - 1U));
  if (sk.error != PatternError::none) {
    out.error = RunError::pattern;
    out.pattern = sk.error;
    out.stmt = sk.stmt;
    out.expr = sk.expr;
    return out;
  }
  // 6. the access direction of the op's setup.
  const cad::math::Vec3 access = ctx.setups[s.index].access;
  std::uint8_t axis = 0;
  bool positive = false;
  (void)cad::ops::detail::access_axis(access, axis, positive);
  // 7. one recess per instance, on a copy of the state: counterbored_hole with the counterbore, seat,
  // bore and floor roles for a `type counterbored` hole, countersunk_hole with the countersink, floor
  // and bore roles for a `type countersunk` hole, round_hole with recess_roles for every other kind
  // whose depth is a length, and round_hole_through with recess_roles for every other kind whose depth
  // is `through` — same errors, same roles, and that cut finds the exit face instead of being told a
  // depth. A skipped instance is not cut at all: no recess and no names, and it keeps its number, so
  // the others keep their places and numbers.
  PartState work = state;
  for (std::uint32_t k = 0; k < n; ++k) {
    if (std::find(sk.skip.begin(), sk.skip.end(), base + k) != sk.skip.end())
      continue;
    if (h.kind == HoleKind::counterbored) {
      const cad::ops::SteppedHoleResult cb =
          cad::ops::counterbored_hole(work.body, access, points[k], h.drill_diameter / 2.0, d.mm,
                                      h.counterbore_diameter / 2.0, h.counterbore_depth, ctx.tol);
      if (cb.error != cad::ops::RecessOpError::none) {
        out.error = RunError::recess;
        out.op_error = static_cast<std::uint8_t>(cb.error);
        out.stmt = op.stmt;
        out.instance = op.pattern ? (op.first + k) : 0U;
        return out;
      }
      std::vector<std::string> roles(cb.body.faces.size());
      roles[cb.counterbore.walls[0].index] = "counterbore";
      roles[cb.counterbore.floor.index] = "seat";
      roles[cb.hole.walls[0].index] = "bore";
      roles[cb.hole.floor.index] = "floor";
      std::vector<std::string> names = recess_names(work.names, instance_name(op, k), roles);
      work.body = std::move(cb.body);
      work.names = std::move(names);
      continue;
    }
    if (h.kind == HoleKind::countersunk) {
      const cad::ops::CountersunkHoleResult cs =
          cad::ops::countersunk_hole(work.body, access, points[k], h.drill_diameter / 2.0, d.mm,
                                     h.countersink_diameter / 2.0, h.countersink_angle / 2.0, ctx.tol);
      if (cs.error != cad::ops::RecessOpError::none) {
        out.error = RunError::recess;
        out.op_error = static_cast<std::uint8_t>(cs.error);
        out.stmt = op.stmt;
        out.instance = op.pattern ? (op.first + k) : 0U;
        return out;
      }
      std::vector<std::string> roles(cs.body.faces.size());
      roles[cs.sink.cone.index] = "countersink";
      roles[cs.hole.floor.index] = "floor";
      roles[cs.sink.bore.index] = "bore";
      std::vector<std::string> names = recess_names(work.names, instance_name(op, k), roles);
      work.body = std::move(cs.body);
      work.names = std::move(names);
      continue;
    }
    const cad::ops::RecessOpResult r =
        through ? cad::ops::round_hole_through(work.body, access, points[k], h.drill_diameter / 2.0,
                                               ctx.tol)
                : cad::ops::round_hole(work.body, access, points[k], h.drill_diameter / 2.0, d.mm,
                                       ctx.tol);
    if (r.error != cad::ops::RecessOpError::none) {
      out.error = RunError::recess;
      out.op_error = static_cast<std::uint8_t>(r.error);
      out.stmt = op.stmt;
      out.instance = op.pattern ? (op.first + k) : 0U;
      return out;
    }
    std::vector<std::string> names =
        recess_names(work.names, instance_name(op, k),
                     cad::ops::recess_roles(r.body, r.topo, axis, true));
    work.body = std::move(r.body);
    work.names = std::move(names);
  }
  // 8. commit.
  state = std::move(work);
  return out;
}

}  // namespace cad::model
