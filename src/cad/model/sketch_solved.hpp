// sketch_solved.hpp — solve_sketch(): one block of an `op sketch` statement in, its points at their
// solved positions, its lines and its free coordinates out (SPEC §4.2, D-050, docs/algorithms/sketch.md).
// The build and the future `profile sketch(...)` are the callers; nothing else about the sketch is
// decided here.
//
//     op sketch "outline" {
//       point a(0, 0)
//       point b(38, 1)
//       line a b          # e1
//       fix a
//       horizontal e1
//       distance a b 40
//     }
//     -> a at (0, 0) mm, b at (40, 0) mm; no free coordinate
//
// The six steps, in this order:
//   1. collect_sketch_points reads the points and lines. An error: error = points, points_error and
//      stmt/expr/eval from it.
//   2. collect_sketch_constraints reads the constraints, with the points and lines from step 1. An
//      error: error = constraints, constraints_error and stmt/expr/eval from it.
//   3. x = the drawn coordinates, point i at x[2i], x[2i + 1].
//   4. cad::sketch::solve moves x until the constraints are met. bad_input: error = bad_input with
//      stmt = block. not_converged: error = not_converged with iterations, worst and stmt = the
//      statement of the constraint left with the largest residual.
//   5. The degrees of freedom at the solved x: cad::sketch::evaluate for the Jacobian, then
//      cad::sketch::free_columns. Either false: error = bad_input with stmt = block.
//   6. x is written back into the points: points (solved), lines and free are returned with error
//      none, plus the solver's iterations and worst.
//
// Why the inputs are the caller's. `tol` is a length in millimetres applied to every residual, and
// `min_pivot` is a pure number (see cad/sketch/dof.hpp); nothing here picks a tolerance (AGENTS.md
// rule 4). `max_iterations` is the solver's own bound.
//
// Why the points are read before the constraints wherever the statements stand: an error among the
// points is reported first even when a bad constraint is written above it.
//
// Why the matrix for the degrees of freedom is taken at the solved position: at the drawn position a
// constraint's derivatives can be different — a distance between two points drawn far off its line.
//
// Why not_converged names the statement of the constraint with the largest residual left: that is the
// line a person looks at first. A `fix` is a residual like any other, so with contradictory
// constraints a fixed point gives way a little too.
//
// Why nothing is returned on an error: half-solved positions must not reach a profile. points, lines
// and free stay empty on every error path.
//
// A point no constraint mentions keeps exactly the position it was drawn at: the solver's damping
// gives it a step of exactly 0. The drawn positions in the file are never changed — the solved ones
// are build output (SPEC §4.2.2).
//
// Cost: the two readers plus the solver's O(iterations × (m n² + n³)) for m constraints and n = 2 ×
// points coordinates, then one more evaluate and one free_columns at the solved position. Reads its
// inputs only, so it is safe to call concurrently on shared read-only inputs.
#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

#include "cad/lang/ast.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/eval.hpp"
#include "cad/model/sketch_constraints.hpp"
#include "cad/model/sketch_points.hpp"
#include "cad/sketch/constraints.hpp"
#include "cad/sketch/dof.hpp"
#include "cad/sketch/solve.hpp"

namespace cad::model {

// Why solve_sketch stopped. none on success.
enum class SolvedSketchError : std::uint8_t {
  none,          // 0
  points,        // 1  collect_sketch_points refused (points_error says why)
  constraints,   // 2  collect_sketch_constraints refused (constraints_error says why)
  bad_input,     // 3  tol or min_pivot is not usable (stmt = the sketch block)
  not_converged, // 4  the constraints could not all be met (stmt = the worst constraint's)
};

// The result of solve_sketch. On success error == none with the solved points, the lines and the free
// coordinates. On any error error is set and points, lines and free are empty; stmt (and for a
// reader's error expr and eval) say what to fix.
struct SolvedSketch {
  SolvedSketchError error = SolvedSketchError::none;
  SketchPointsError points_error = SketchPointsError::none;                // for error == points
  SketchConstraintsError constraints_error = SketchConstraintsError::none; // for == constraints
  std::vector<SketchPoint> points; // mm = the SOLVED position; empty on error
  std::vector<SketchLine> lines;   // as read; empty on error
  std::vector<std::size_t> free;   // the free coordinates: 2 * point for its u, 2 * point + 1 for
                                   // its v, increasing; empty on error
  std::size_t iterations = 0;      // solver steps tried (none and not_converged)
  double worst = 0.0;              // the largest |residual| left, mm (none and not_converged)
  cad::lang::StmtId stmt = 0;      // the statement at fault; 0 when error is none
  cad::lang::ExprId expr = 0;      // the expression at fault (reader errors); else 0
  EvalResult eval{};               // a reader's eval result; default otherwise
};

// Reads and solves the sketch block `block` of `tree`: its points and lines and its constraints with
// the two readers, `cad::sketch::solve`, then the free coordinates from the Jacobian at the solved
// position. `params` are the parameters visible to a coordinate and `file_factor` the factor of the
// file's units statement, both passed to the readers unchanged. `tol` is the length in millimetres a
// residual must fall under, `max_iterations` the solver's bound on its steps, and `min_pivot` the
// pure number free_columns uses to decide that a direction is free; none of them is chosen here.
// Returns the six steps' result: on success the solved points, the lines as read and the free
// coordinates in increasing order; on failure one error, the statement to blame, and empty points,
// lines and free. A point no constraint mentions keeps its drawn position.
// Precondition: block < tree.statements.size().
// Cost: the two readers plus O(iterations × (m n² + n³)). Reads its inputs only.
inline SolvedSketch solve_sketch(const cad::lang::SyntaxTree& tree, cad::lang::StmtId block,
                                 std::span<const Param> params, double file_factor, double tol,
                                 std::size_t max_iterations, double min_pivot) {
  SolvedSketch out;
  // 1: the points and lines.
  SketchPointsResult g = collect_sketch_points(tree, block, params, file_factor);
  if (g.error != SketchPointsError::none) {
    out.error = SolvedSketchError::points;
    out.points_error = g.error;
    out.stmt = g.stmt;
    out.expr = g.expr;
    out.eval = g.eval;
    return out;
  }
  // 2: the constraints, with the points and lines just read.
  SketchConstraintsResult c =
      collect_sketch_constraints(tree, block, g.points, g.lines, params, file_factor);
  if (c.error != SketchConstraintsError::none) {
    out.error = SolvedSketchError::constraints;
    out.constraints_error = c.error;
    out.stmt = c.stmt;
    out.expr = c.expr;
    out.eval = c.eval;
    return out;
  }
  // 3: the drawn coordinates, point i at x[2i], x[2i + 1].
  std::vector<double> x;
  x.reserve(g.points.size() * 2);
  for (const SketchPoint& p : g.points) {
    x.push_back(p.mm[0]);
    x.push_back(p.mm[1]);
  }
  // 4: solve in place.
  cad::sketch::SolveResult r = cad::sketch::solve(c.constraints, x, tol, max_iterations);
  if (r.status == cad::sketch::SolveStatus::bad_input) {
    out.error = SolvedSketchError::bad_input;
    out.stmt = block;
    return out;
  }
  if (r.status == cad::sketch::SolveStatus::not_converged) {
    out.error = SolvedSketchError::not_converged;
    out.iterations = r.iterations;
    out.worst = r.worst;
    out.stmt = c.stmts[r.worst_constraint];
    return out;
  }
  // 5: the free coordinates at the solved position.
  std::vector<double> res;
  std::vector<double> jac;
  const bool ok_eval = cad::sketch::evaluate(c.constraints, x, res, jac);
  std::vector<std::size_t> free_cols;
  const bool ok_dof =
      ok_eval && cad::sketch::free_columns(jac, res.size(), x.size(), min_pivot, free_cols);
  if (!ok_eval || !ok_dof) {
    out.error = SolvedSketchError::bad_input;
    out.stmt = block;
    return out;
  }
  // 6: the solved positions back onto the points.
  for (std::size_t i = 0; i < g.points.size(); ++i) {
    g.points[i].mm[0] = x[2 * i];
    g.points[i].mm[1] = x[2 * i + 1];
  }
  out.points = std::move(g.points);
  out.lines = std::move(g.lines);
  out.free = std::move(free_cols);
  out.iterations = r.iterations;
  out.worst = r.worst;
  return out;
}

}  // namespace cad::model
