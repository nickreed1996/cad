// constraints.hpp — the residual of every constraint of a sketch and the matrix of their partial
// derivatives: the one arithmetic call a constraint solver makes per iteration (SPEC §4.2,
// docs/algorithms/sketch.md).
//
// Who uses it: the sketch constraint solver (docs/algorithms/sketch.md), which calls evaluate once
// per iteration with the current point coordinates. Nothing here solves anything or reads a file;
// it is pure arithmetic over a plain array of coordinates and a plain list of constraints.
//
// Layout. x holds the point coordinates: point i is (u_i, v_i) = (x[2i], x[2i + 1]), so there are
// n = x.size() coordinates and n / 2 points. r holds the residuals, m = residual_count(cs) of them,
// in the order the constraints are listed; a fixed or coincident constraint takes two rows, every
// other kind one row. jac holds m * n doubles, row-major: jac[i * n + j] is the partial derivative
// of residual i by x[j]. Every length is in mm.
//
// The formulas. `row` is a constraint's first row, p and q its point indices. Every entry of jac
// not listed below is exactly 0.0.
//
//   fixed:       r[row]     = u_p - a                jac(row,     2p)   = 1
//                r[row + 1] = v_p - b                jac(row + 1, 2p+1) = 1
//   coincident:  r[row]     = u_q - u_p              jac(row,     2p)   = -1,  jac(row,     2q)   = 1
//                r[row + 1] = v_q - v_p              jac(row + 1, 2p+1) = -1,  jac(row + 1, 2q+1) = 1
//   horizontal:  r[row]     = v_q - v_p              jac(row, 2p+1) = -1,      jac(row, 2q+1) = 1
//   vertical:    r[row]     = u_q - u_p              jac(row, 2p)   = -1,      jac(row, 2q)   = 1
//   distance:    dx = u_q - u_p;  dy = v_q - v_p
//                r[row] = (dx * dx + dy * dy - a * a) / (2.0 * a)
//                jac(row, 2p) = -dx / a,  jac(row, 2p+1) = -dy / a,
//                jac(row, 2q) =  dx / a,  jac(row, 2q+1) =  dy / a
//
// Why these forms.
//   * Every residual is a length in mm, so the solver can judge them all with one length tolerance.
//   * The distance residual is not sqrt(dx * dx + dy * dy) - a: the square root has no derivative
//     when the two points coincide, which is where a roughly drawn sketch may start. The form above
//     is smooth everywhere the check allows (a > 0, so the divisor is never zero) and near the
//     solution equals the plain distance error to first order.
//   * A distance of 0 is refused: that is `coincident`, and the formula divides by a.
//   * The same point twice is refused: such a constraint says nothing and its row would be all zero.
//   * jac is dense and row-major because sketches are small (tens of unknowns) and
//     cad::math::solve_linear takes dense matrices.
//
// Checks come before any write, so a refused call cannot leave half-written outputs: r and jac are
// then exactly as the caller left them. When the call is accepted both vectors are replaced (resized
// and filled) whatever their size and contents were. What is checked is listed on evaluate; the
// coordinate values themselves are not, so a coordinate that is NaN or infinite reaches every
// residual that reads it.
//
// Reproducibility (docs/decisions/D-004). The results come only from + - * / on doubles, so a given
// input gives bit-identical output in every build. The expressions in evaluate are the formulas
// above in the same shape: do not "simplify" one, reassociate a sum or hoist a common factor, the
// low bits move.
//
// Cost: one pass over the constraints for the checks and one pass to write the rows, plus O(m * n)
// for the zero fill of jac.
//
// Thread safety: reads cs and x, writes only r and jac. Two calls with their own outputs may run
// concurrently.
//
// Includes: <cmath>, <cstddef>, <cstdint>, <span>, <vector>.
#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace cad::sketch {

// What one constraint asks of the sketch. Every kind is a statement about one or two existing
// points; no kind introduces a point or a construction.
enum class ConstraintKind : std::uint8_t {
  fixed,       // point p is at (a, b): two residuals, u_p - a and v_p - b
  coincident,  // points p and q are the same point: two residuals, q - p in u and v
  horizontal,  // points p and q have the same v: one residual, the v difference
  vertical,    // points p and q have the same u: one residual, the u difference
  distance,    // points p and q are a apart (a > 0): one smooth residual, see the file header
};

// One constraint: its kind, the points it refers to, and the numbers it asks for.
struct Constraint {
  ConstraintKind kind = ConstraintKind::fixed;
  std::uint32_t p = 0;  // index of the first point; every kind uses it
  std::uint32_t q = 0;  // index of the second point; every kind but fixed, which does not read it
  double a = 0.0;  // fixed: the u to hold. distance: the length in mm, finite and > 0. Else unused.
  double b = 0.0;  // fixed: the v to hold. Every other kind does not read it.
};

// The number of residuals a list of constraints produces, and so the number of rows of r and jac:
// 2 for each fixed and each coincident, 1 for each other kind. Zero for an empty list.
inline std::size_t residual_count(std::span<const Constraint> cs) noexcept {
  std::size_t m = 0;
  for (const Constraint& c : cs) {
    m += (c.kind == ConstraintKind::fixed || c.kind == ConstraintKind::coincident) ? 2u : 1u;
  }
  return m;
}

// The residuals of cs at the point coordinates x, and their partial derivatives.
//
// On success r holds the m = residual_count(cs) residuals in the order of cs, zero for a constraint
// that holds, and jac holds m * n doubles row-major with jac[i * n + j] the partial derivative of
// residual i by x[j]; n = x.size(). See the file header for the layout of x and the formula of every
// row.
//
// Returns false, leaving r and jac untouched, when anything below is wrong; all the checks run
// before any write:
//   * n is even;
//   * for every constraint in order, p is a point index (< n / 2);
//   * fixed: a and b are finite; its q is not looked at;
//   * every other kind: q is a point index and differs from p;
//   * distance: a is finite and greater than 0.
// With no constraints and an even n the result is true and both outputs are empty. A finite and
// positive a is what keeps the distance formula's divisor away from zero; the coordinates of x are
// not checked, so a NaN or infinite coordinate reaches the residuals that read it.
inline bool evaluate(std::span<const Constraint> cs, std::span<const double> x,
                     std::vector<double>& r, std::vector<double>& jac) {
  const std::size_t n = x.size();
  if (n % 2u != 0u) {
    return false;
  }
  const std::size_t n_points = n / 2u;
  for (const Constraint& c : cs) {
    if (static_cast<std::size_t>(c.p) >= n_points) {
      return false;
    }
    if (c.kind == ConstraintKind::fixed) {
      if (!std::isfinite(c.a) || !std::isfinite(c.b)) {
        return false;
      }
      continue;
    }
    if (static_cast<std::size_t>(c.q) >= n_points || c.q == c.p) {
      return false;
    }
    if (c.kind == ConstraintKind::distance && !(std::isfinite(c.a) && c.a > 0.0)) {
      return false;
    }
  }

  const std::size_t m = residual_count(cs);
  r.assign(m, 0.0);
  jac.assign(m * n, 0.0);
  std::size_t row = 0;
  for (const Constraint& c : cs) {
    const std::size_t p = static_cast<std::size_t>(c.p) * 2u;
    const std::size_t q = static_cast<std::size_t>(c.q) * 2u;
    switch (c.kind) {
      case ConstraintKind::fixed:
        r[row] = x[p] - c.a;
        r[row + 1] = x[p + 1] - c.b;
        jac[row * n + p] = 1.0;
        jac[(row + 1) * n + p + 1] = 1.0;
        row += 2;
        break;
      case ConstraintKind::coincident:
        r[row] = x[q] - x[p];
        r[row + 1] = x[q + 1] - x[p + 1];
        jac[row * n + p] = -1.0;
        jac[row * n + q] = 1.0;
        jac[(row + 1) * n + p + 1] = -1.0;
        jac[(row + 1) * n + q + 1] = 1.0;
        row += 2;
        break;
      case ConstraintKind::horizontal:
        r[row] = x[q + 1] - x[p + 1];
        jac[row * n + p + 1] = -1.0;
        jac[row * n + q + 1] = 1.0;
        row += 1;
        break;
      case ConstraintKind::vertical:
        r[row] = x[q] - x[p];
        jac[row * n + p] = -1.0;
        jac[row * n + q] = 1.0;
        row += 1;
        break;
      case ConstraintKind::distance: {
        const double dx = x[q] - x[p];
        const double dy = x[q + 1] - x[p + 1];
        r[row] = (dx * dx + dy * dy - c.a * c.a) / (2.0 * c.a);
        jac[row * n + p] = -dx / c.a;
        jac[row * n + p + 1] = -dy / c.a;
        jac[row * n + q] = dx / c.a;
        jac[row * n + q + 1] = dy / c.a;
        row += 1;
        break;
      }
    }
  }
  return true;
}

}  // namespace cad::sketch
