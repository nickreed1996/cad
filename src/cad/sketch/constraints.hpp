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
// The four line kinds. p, q are the two points of the first line, s, t of the second; a is the
// length the residual is divided by, and for angle b and c are the cosine and sine of the angle.
// With the four coordinate indices p2 = 2p, q2 = 2q, s2 = 2s, t2 = 2t and
//
//   dx1 = x[q2] - x[p2];   dy1 = x[q2 + 1] - x[p2 + 1];
//   dx2 = x[t2] - x[s2];   dy2 = x[t2 + 1] - x[s2 + 1];
//
// the residual and its four derivatives by dx1, dy1, dx2, dy2 (g1x, g1y, g2x, g2y) are:
//
//   parallel:       r[row] = (dx1 * dy2 - dy1 * dx2) / a
//                   g1x = dy2 / a;  g1y = -dx2 / a;  g2x = -dy1 / a;  g2y = dx1 / a
//   perpendicular:  r[row] = (dx1 * dx2 + dy1 * dy2) / a
//                   g1x = dx2 / a;  g1y = dy2 / a;   g2x = dx1 / a;   g2y = dy1 / a
//   equal:          r[row] = (dx1 * dx1 + dy1 * dy1 - (dx2 * dx2 + dy2 * dy2)) / (2.0 * a)
//                   g1x = dx1 / a;  g1y = dy1 / a;   g2x = -dx2 / a;  g2y = -dy2 / a
//   angle:          ru = b * dx1 - c * dy1;   rv = c * dx1 + b * dy1
//                   r[row] = (ru * dy2 - rv * dx2) / a
//                   g1x = (b * dy2 - c * dx2) / a;  g1y = (-c * dy2 - b * dx2) / a;
//                   g2x = -rv / a;                  g2y = ru / a
//
// The eight entries of the row are then added into jac, which is already zero, in this order:
//
//   jac(row, p2) += -g1x;       jac(row, p2 + 1) += -g1y;
//   jac(row, q2) +=  g1x;       jac(row, q2 + 1) +=  g1y;
//   jac(row, s2) += -g2x;       jac(row, s2 + 1) += -g2y;
//   jac(row, t2) +=  g2x;       jac(row, t2 + 1) +=  g2y
//
// added, not assigned, because the two lines may share a point (a corner): that point's entry is the
// sum of its two parts.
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
//   * The four line residuals follow the same rule (D-054): each is a polynomial in the coordinates
//     divided by a constant, so each is smooth everywhere, including where a drawn line has zero
//     length. L (a) is the mean of the two lines' drawn lengths, chosen by the reader, so the
//     residual is a length, like the others, and its derivatives are of order 1, like a distance's
//     direction cosines.
//   * The angle residual is the parallel residual of line 1 turned counter-clockwise by the angle and
//     line 2: it holds for the angle and for the angle plus 180 degrees, since a line has no direction
//     here. cos and sin come in as numbers, so evaluate stays + - * / only (D-004).
//   * perpendicular is not angle with cos 0, sin 1: cos(90 degrees) in floating point is not 0.
//   * The same line twice is refused: the row would be zero or meaningless, like the same point twice.
//
// Checks come before any write, so a refused call cannot leave half-written outputs: r and jac are
// then exactly as the caller left them. When the call is accepted both vectors are replaced (resized
// and filled) whatever their size and contents were. What is checked is listed on evaluate; the
// coordinate values themselves are not, so a coordinate that is NaN or infinite reaches every
// residual that reads it. The four line kinds check s and t as well as p and q, and that the two
// lines are not the same pair of points; two lines that share one point are allowed.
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

// What one constraint asks of the sketch. Every kind is a statement about existing points: two of
// them for the point kinds, two lines (p->q and s->t) for the four line kinds; no kind introduces a
// point or a construction.
enum class ConstraintKind : std::uint8_t {
  fixed,       // point p is at (a, b): two residuals, u_p - a and v_p - b
  coincident,  // points p and q are the same point: two residuals, q - p in u and v
  horizontal,  // points p and q have the same v: one residual, the v difference
  vertical,    // points p and q have the same u: one residual, the u difference
  distance,    // points p and q are a apart (a > 0): one smooth residual, see the file header
  parallel,       // line p->q is parallel to line s->t
  perpendicular,  // line p->q is perpendicular to line s->t
  equal,          // line p->q is as long as line s->t
  angle,          // line s->t is at the angle (cos b, sin c) counter-clockwise from line p->q,
                  // modulo 180 degrees
};

// One constraint: its kind, the points it refers to, and the numbers it asks for.
struct Constraint {
  ConstraintKind kind = ConstraintKind::fixed;
  std::uint32_t p = 0;  // index of the first point; every kind uses it
  std::uint32_t q = 0;  // index of the second point; every kind but fixed, which does not read it
  double a = 0.0;  // fixed: the u to hold. distance: the length in mm, finite and > 0. line kinds:
                   // L, the length the residual is divided by (finite, > 0). Else unused.
  double b = 0.0;  // fixed: the v to hold. angle: the cosine of the angle. Else not read.
  std::uint32_t s = 0;  // line kinds: the first point of the second line
  std::uint32_t t = 0;  // line kinds: the second point of the second line
  double c = 0.0;  // angle: the sine of the angle (b is its cosine). Every other kind does not read it.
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
//   * parallel, perpendicular, equal, angle: s and t are point indices and differ from each other,
//     the two lines are not the same pair of points in either order, and a is finite and greater
//     than 0. Two lines that share one point are accepted.
//   * angle: b and c are finite. No other kind reads c.
// With no constraints and an even n the result is true and both outputs are empty. A finite and
// positive a is what keeps the distance and line formulas' divisors away from zero; the coordinates
// of x are not checked, so a NaN or infinite coordinate reaches the residuals that read it.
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
    if (c.kind == ConstraintKind::parallel || c.kind == ConstraintKind::perpendicular ||
        c.kind == ConstraintKind::equal || c.kind == ConstraintKind::angle) {
      if (static_cast<std::size_t>(c.s) >= n_points || static_cast<std::size_t>(c.t) >= n_points ||
          c.s == c.t || (c.p == c.s && c.q == c.t) || (c.p == c.t && c.q == c.s) ||
          !(std::isfinite(c.a) && c.a > 0.0)) {
        return false;
      }
      if (c.kind == ConstraintKind::angle && (!std::isfinite(c.b) || !std::isfinite(c.c))) {
        return false;
      }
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
      case ConstraintKind::parallel:
      case ConstraintKind::perpendicular:
      case ConstraintKind::equal:
      case ConstraintKind::angle: {
        const std::size_t s = static_cast<std::size_t>(c.s) * 2u;
        const std::size_t t = static_cast<std::size_t>(c.t) * 2u;
        const double dx1 = x[q] - x[p];
        const double dy1 = x[q + 1] - x[p + 1];
        const double dx2 = x[t] - x[s];
        const double dy2 = x[t + 1] - x[s + 1];
        double g1x = 0.0;
        double g1y = 0.0;
        double g2x = 0.0;
        double g2y = 0.0;
        if (c.kind == ConstraintKind::parallel) {
          r[row] = (dx1 * dy2 - dy1 * dx2) / c.a;
          g1x = dy2 / c.a;
          g1y = -dx2 / c.a;
          g2x = -dy1 / c.a;
          g2y = dx1 / c.a;
        } else if (c.kind == ConstraintKind::perpendicular) {
          r[row] = (dx1 * dx2 + dy1 * dy2) / c.a;
          g1x = dx2 / c.a;
          g1y = dy2 / c.a;
          g2x = dx1 / c.a;
          g2y = dy1 / c.a;
        } else if (c.kind == ConstraintKind::equal) {
          r[row] = (dx1 * dx1 + dy1 * dy1 - (dx2 * dx2 + dy2 * dy2)) / (2.0 * c.a);
          g1x = dx1 / c.a;
          g1y = dy1 / c.a;
          g2x = -dx2 / c.a;
          g2y = -dy2 / c.a;
        } else {
          const double ru = c.b * dx1 - c.c * dy1;
          const double rv = c.c * dx1 + c.b * dy1;
          r[row] = (ru * dy2 - rv * dx2) / c.a;
          g1x = (c.b * dy2 - c.c * dx2) / c.a;
          g1y = (-c.c * dy2 - c.b * dx2) / c.a;
          g2x = -rv / c.a;
          g2y = ru / c.a;
        }
        jac[row * n + p] += -g1x;
        jac[row * n + p + 1] += -g1y;
        jac[row * n + q] += g1x;
        jac[row * n + q + 1] += g1y;
        jac[row * n + s] += -g2x;
        jac[row * n + s + 1] += -g2y;
        jac[row * n + t] += g2x;
        jac[row * n + t + 1] += g2y;
        row += 1;
        break;
      }
    }
  }
  return true;
}

}  // namespace cad::sketch
