// solve.hpp — moves a sketch's points until every constraint residual is within a tolerance the
// caller passes (SPEC §4.2, docs/algorithms/sketch.md).
//
// Who uses it: the sketch op, which reads the drawn points and the constraints, calls solve once,
// and reports what it returned. Nothing here reads a file or knows what a constraint means:
// cad/sketch/constraints.hpp supplies the residuals and their derivatives, cad/math/dense.hpp the
// linear solve.
//
// The method: damped Gauss-Newton with a fixed damping schedule. From the drawn positions,
// repeatedly
//   * report the largest |residual| and, if it is within tol, stop (solved);
//   * stop if that was already max_iterations steps' worth of work (not_converged);
//   * build the damped normal equations (JᵀJ + lambda I) delta = -Jᵀr and solve them;
//   * keep the step only if it lowers the sum of squares of the residuals. Keeping it divides
//     lambda by 10 (the next step is closer to a Newton step); throwing it away multiplies lambda
//     by 10 (the next is shorter). lambda never goes below kLambdaMin.
//
// Why damped and not plain Newton. An under-constrained sketch has a singular JᵀJ. The damping makes
// the system solvable and the step the smallest one that reduces the residuals, so a point no
// constraint mentions gets a step of exactly 0 and keeps its bits, and the others move as little as
// needed.
//
// Why that schedule. A step that lowers the sum of squares is kept and brings lambda down, so the
// iteration sharpens towards a Newton step as it approaches the solution; a step that does not is
// thrown away and the next is shorter, which is what keeps a badly drawn start from running off.
// kLambdaStart and kLambdaMin are pure numbers that scale the damping, not tolerances on the model.
//
// Why min_pivot is 0.0. The damped matrix is positive definite for lambda > 0, so any failure of
// solve_linear is numerical; it is then handled as a refused step (lambda up, try again) rather than
// reported as an error.
//
// Overflow. A non-finite x_try gives a non-finite sum of squares, and `s_new < s_old` is then false,
// so the step is refused. x is written only where a step is kept, so x stays finite throughout.
//
// Convergence is judged on the largest residual, not on a sum: each residual is a length in mm and
// tol is the caller's tolerance on every one of them, also a length in mm. A residual exactly equal
// to tol is within it.
//
// Known limits.
//   * Two points drawn at exactly the same place and joined by a `distance` do not move: every
//     derivative of that residual is zero there. The solve ends as not_converged and names that
//     constraint.
//   * Contradictory constraints end as not_converged at the least-squares position, naming the
//     constraint with the largest residual, the first one on a tie.
//
// Reproducibility (docs/decisions/D-004). The arithmetic is in the fixed order written in solve:
// the residuals in row order, JᵀJ row by row, the sums un-reassociated, solve_linear's fixed pivot
// rule. No threads, no hash tables, no output ordered by address. The results come only from
// + - * / and std::fabs on doubles (plus solve_linear's sqrt-free elimination), so a given input
// gives bit-identical output in every build. Do not "simplify" an expression here.
//
// Cost: O(m n² + n³) arithmetic per step (m residuals, n coordinates), O(n² + m n) storage.
//
// Thread safety: reads cs, writes only x and its own locals, so two solves over different points
// may run concurrently.
//
// Includes: "cad/math/dense.hpp", "cad/sketch/constraints.hpp", <cmath>, <cstddef>, <cstdint>,
// <span>, <vector>.
#pragma once

#include "cad/math/dense.hpp"
#include "cad/sketch/constraints.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace cad::sketch {

// How a solve ended.
enum class SolveStatus : std::uint8_t {
  solved,         // 0  every residual is within the tolerance
  not_converged,  // 1  max_iterations steps were tried and a residual is still too large
  bad_input,      // 2  nothing was done: see the checks on solve
};

// What a solve reports. The default value is what a refused call returns.
struct SolveResult {
  SolveStatus status = SolveStatus::bad_input;
  std::size_t iterations = 0;        // steps tried (accepted or refused)
  double worst = 0.0;                // the largest |residual| at the returned x, in mm
  std::size_t worst_constraint = 0;  // index in cs of the constraint that residual belongs to
};

inline constexpr double kLambdaStart = 1e-3;  // the damping of the first step
inline constexpr double kLambdaMin = 1e-12;   // the damping never goes below this

// Moves the points of a sketch until every constraint residual is within tol.
//
// In: cs, the constraints, read only; x, the point coordinates, point i at x[2i] and x[2i + 1] — on
//     entry the drawn positions, on return the solved ones;
//     tol, the caller's tolerance on every residual, a length in mm, finite and > 0;
//     max_iterations, the number of steps to try; 0 is allowed and means: only say how it stands.
// Out: the status, the number of steps tried, and the largest residual at the returned x with the
//     constraint it belongs to (0 when there is no residual). x is written only by a step that is
//     kept, so after a refused step or a bad_input return it holds exactly what it held before. A
//     sketch already within tol is `solved` with 0 iterations, even with max_iterations == 0.
//
// Returns status bad_input, iterations 0, worst 0.0, worst_constraint 0 and leaves x untouched when
// anything below is wrong, checked in this order: tol is not finite or not > 0; an entry of x is not
// finite; the constraints are refused by cad::sketch::evaluate at x (an odd number of coordinates, a
// point index out of range, a distance that is not finite and > 0). A coordinate that is finite but
// huge is not refused; a step that would overflow is refused instead, which is what keeps x finite.
//
// Cost: O(max_iterations * (m n² + n³)) arithmetic for m residuals and n = x.size() coordinates,
// O(n² + m n) storage beyond x. Not noexcept: it allocates its work vectors. Thread-safe: reads cs,
// writes only x and those vectors.
inline SolveResult solve(std::span<const Constraint> cs, std::span<double> x, double tol,
                         std::size_t max_iterations) {
  if (!std::isfinite(tol) || !(tol > 0.0)) {
    return {};
  }
  for (const double v : x) {
    if (!std::isfinite(v)) {
      return {};
    }
  }
  std::vector<double> r;
  std::vector<double> jac;
  if (!evaluate(cs, x, r, jac)) {
    return {};
  }

  const std::size_t n = x.size();
  const std::size_t m = r.size();
  double lambda = kLambdaStart;
  std::size_t iterations = 0;
  std::vector<double> x_try(n);
  std::vector<double> r_try;
  std::vector<double> jac_try;
  std::vector<double> a(n * n);
  std::vector<double> b(n);

  for (;;) {
    // A: the largest residual and the constraint it belongs to.
    double worst = 0.0;
    std::size_t worst_row = 0;
    for (std::size_t i = 0; i < m; ++i) {
      if (std::fabs(r[i]) > worst) {
        worst = std::fabs(r[i]);
        worst_row = i;
      }
    }
    std::size_t worst_constraint = 0;
    for (std::size_t row = 0, c = 0; c < cs.size(); ++c) {
      const std::size_t rows =
          (cs[c].kind == ConstraintKind::fixed || cs[c].kind == ConstraintKind::coincident) ? 2u : 1u;
      if (worst_row < row + rows) {
        worst_constraint = c;
        break;
      }
      row += rows;
    }
    // B then C: the checks come before the iteration count, so an already solved sketch is solved
    // with max_iterations == 0.
    if (worst <= tol) {
      return {SolveStatus::solved, iterations, worst, worst_constraint};
    }
    if (iterations == max_iterations) {
      return {SolveStatus::not_converged, iterations, worst, worst_constraint};
    }
    ++iterations;

    // E: the damped normal equations (JᵀJ + λI) δ = -Jᵀr.
    for (std::size_t j = 0; j < n; ++j) {
      for (std::size_t k = 0; k < n; ++k) {
        double s = 0.0;
        for (std::size_t i = 0; i < m; ++i) {
          s = s + jac[i * n + j] * jac[i * n + k];
        }
        a[j * n + k] = s;
      }
      a[j * n + j] = a[j * n + j] + lambda;
      double g = 0.0;
      for (std::size_t i = 0; i < m; ++i) {
        g = g + jac[i * n + j] * r[i];
      }
      b[j] = -g;
    }

    // F: try the step.
    bool better = false;
    if (cad::math::solve_linear(a, b, n, 0.0)) {
      for (std::size_t j = 0; j < n; ++j) {
        x_try[j] = x[j] + b[j];
      }
      if (evaluate(cs, x_try, r_try, jac_try)) {
        double s_old = 0.0;
        for (std::size_t i = 0; i < m; ++i) {
          s_old = s_old + r[i] * r[i];
        }
        double s_new = 0.0;
        for (std::size_t i = 0; i < m; ++i) {
          s_new = s_new + r_try[i] * r_try[i];
        }
        better = s_new < s_old;
      }
    }

    // G: x is written only here, so a refused step never shows in the result.
    if (better) {
      for (std::size_t j = 0; j < n; ++j) {
        x[j] = x_try[j];
      }
      r = r_try;
      jac = jac_try;
      lambda = lambda / 10.0;
      if (lambda < kLambdaMin) {
        lambda = kLambdaMin;
      }
    } else {
      lambda = lambda * 10.0;
    }
  }
}

}  // namespace cad::sketch
