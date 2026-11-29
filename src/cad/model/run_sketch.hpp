// run_sketch.hpp — the runner of `op sketch`: it solves one sketch block with the build's numbers
// and reports the sketch's errors. It changes nothing in the part (D-052 point 1); a sketch is not a
// shape, so the part's state has no new member. The build is wired to it in the next task.
//
// The steps.
//   1. op.pattern: RunError::count at the op's own statement, op_error 0 and expr 0. A sketch with a
//      range in its name (`op sketch "s[1..3]"`) is refused here: a sketch has no instances. Nothing
//      of the block is read.
//   2. solve_op_sketch on the op's statement.
//   3. s.error != none: RunError::op with op_error = sketch_error_value(s), stmt = s.stmt and
//      expr = s.expr — the statement and expression the sketch code named, so the error is reported
//      at the sketch.
//   4. otherwise a default RunResult.
//
// Why running a sketch solves it: the build solves it to report its errors at the sketch, in file
// order; an op that uses the sketch solves it again through solve_op_sketch and gets the same bits,
// so no solved sketch has to be stored (D-052 point 1).
//
// Why the numbers are here and not arguments: kSketchTolFactor, kSketchMaxIterations and
// kSketchPivotTol are the only numbers of the sketch code that are not arguments (AGENTS.md rule 4),
// and they are used through one function so the build and every user of a sketch agree.
//
// Why one list of error numbers: RunResult has one op_error, and the build prints a name for it. The
// points reader's values are kept, the constraints reader's are moved up by 10, so both stay
// readable.
//
// An under-constrained sketch is not an error here; the warning is cad check's (SPEC §4.2.3).
//
// Cost: one solve_sketch.
//
// Thread safety: reads ctx, op and *ctx.tree, changes nothing; any number of callers may run at the
// same time.
//
// Includes: <cstddef>, <cstdint> and the project headers cad/model/op_list.hpp,
// cad/model/run_ops.hpp, cad/model/sketch_solved.hpp.
#pragma once

#include <cstddef>
#include <cstdint>

#include "cad/model/op_list.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/model/sketch_solved.hpp"

namespace cad::model {

// The solve tolerance is the body tolerance times this, in millimetres. A residual is a length, and
// solving a thousand times tighter than the tolerance the kernel compares lengths with keeps the
// solve's error from deciding a geometric comparison.
inline constexpr double kSketchTolFactor = 1e-3;
// How many steps the solver takes at most. A roughly drawn sketch needs 4 to 10; contradictory
// constraints never converge.
inline constexpr std::size_t kSketchMaxIterations = 100;
// The pivot tolerance of the free coordinates. The matrix entries are direction cosines and ±1.
inline constexpr double kSketchPivotTol = 1e-6;

// Why a sketch was refused; the value goes into RunResult::op_error. The values are fixed.
enum class SketchError : std::uint8_t {
  none = 0,
  // A statement that is neither `point <name>(<u>, <v>)` nor `line <name> <name>`.
  point_form = 1,
  // A point named like a line (e1, e2, ...).
  reserved_name = 2,
  // A second point with a name.
  duplicate_point = 3,
  // A coordinate did not evaluate.
  point_eval = 4,
  // A coordinate is not a finite length.
  point_not_length = 5,
  // A line names no point written above it.
  line_unknown_point = 6,
  // A line from a point to itself.
  line_same_point = 7,
  // A statement that is not a statement of a sketch.
  unknown_statement = 11,
  // Wrong arguments for the constraint.
  constraint_form = 12,
  // A constraint names no point.
  unknown_point = 13,
  // A constraint names no line.
  unknown_line = 14,
  // A constraint names the same point twice.
  same_point = 15,
  // A distance did not evaluate.
  length_eval = 16,
  // A distance is not a length.
  not_length = 17,
  // A distance is not finite and > 0.
  not_positive = 18,
  // A constraint names the same line twice.
  same_line = 19,
  // The body tolerance is not usable.
  bad_tolerance = 20,
  // The constraints cannot all be met.
  not_converged = 21,
  // An angle is not an angle.
  not_angle = 22,
  // An angle is not strictly between 0 and 180 degrees.
  bad_angle = 23,
  // Both lines of a constraint are drawn with zero length.
  zero_lines = 24,
  // An arc where a line is needed.
  not_a_line = 25,
  // A line where an arc is needed, or a tangent between two lines.
  not_an_arc = 26,
  // The two elements of a tangent do not share exactly one end.
  not_touching = 27,
  // A tangent between two arcs about the same center.
  same_center = 28,
};

// solve_sketch on the block at `op_stmt` with the build's numbers: the tolerance is ctx.tol scaled by
// kSketchTolFactor, and the iteration count and pivot tolerance are the constants above. Reads
// *ctx.tree and ctx.params; the failure cases are SolvedSketch's own.
inline SolvedSketch solve_op_sketch(const OpContext& ctx, cad::lang::StmtId op_stmt) {
  return solve_sketch(*ctx.tree, op_stmt, ctx.params, ctx.file_factor, ctx.tol * kSketchTolFactor,
                      kSketchMaxIterations, kSketchPivotTol);
}

// The SketchError number of a solved sketch's error: 0 for none, the number of s.points_error (1 to
// 7) for a points error, for a constraints error 10 plus the number of s.constraints_error (11 to 19)
// through same_line and 12 plus that number (22 to 28) from not_angle on — the reader's 10 to 12 cannot
// take 20 and 21, which are the solve's, and its 13 to 16 are 25 to 28 by the same 12 plus v rule —
// 20 for bad_input, 21 for not_converged. Only the field the error names is looked at; the others hold
// whatever solve_sketch left in them.
inline std::uint8_t sketch_error_value(const SolvedSketch& s) noexcept {
  switch (s.error) {
  case SolvedSketchError::none:
    return 0;
  case SolvedSketchError::points:
    return static_cast<std::uint8_t>(s.points_error);
  case SolvedSketchError::constraints:
    return static_cast<std::uint8_t>(
        s.constraints_error <= SketchConstraintsError::same_line
            ? 10 + static_cast<int>(s.constraints_error)
            : 12 + static_cast<int>(s.constraints_error));
  case SolvedSketchError::bad_input:
    return static_cast<std::uint8_t>(SketchError::bad_tolerance);
  case SolvedSketchError::not_converged:
    return static_cast<std::uint8_t>(SketchError::not_converged);
  }
  return 0;
}

// The runner of `op sketch`. Reads `ctx` (its tree, params, file factor and tolerance) and `op`;
// `state` is never read or changed. Returns RunError::count at op.stmt for a patterned op,
// RunError::op with the sketch's own statement, expression and error number for a sketch that does
// not solve, and a default RunResult otherwise.
inline RunResult run_sketch(PartState& state, const OpContext& ctx, const OpRecord& op) {
  (void)state;
  if (op.pattern) {
    RunResult r{};
    r.error = RunError::count;
    r.op_error = 0;
    r.expr = 0;
    r.stmt = op.stmt;
    return r;
  }
  SolvedSketch s = solve_op_sketch(ctx, op.stmt);
  if (s.error != SolvedSketchError::none) {
    RunResult r{};
    r.error = RunError::op;
    r.op_error = sketch_error_value(s);
    r.stmt = s.stmt;
    r.expr = s.expr;
    return r;
  }
  return RunResult{};
}

}  // namespace cad::model
