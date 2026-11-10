// roots.hpp — the real roots of a x^2 + b x + c = 0, accurate and reproducible.
//
// The first of the polynomial root finders (SPEC §13). The line-circle, line-sphere and
// line-cylinder intersections of M2 reduce to a quadratic, and their tangent cases are exactly where
// a careless formula fails: a root that should be double comes out split, or a small root comes out
// with only its leading digits right. Two classic failures are avoided here by fixed formulas.
//
// 1. Cancellation in the discriminant. When b*b and 4*a*c are nearly equal, b*b - 4*a*c in doubles
//    can lose every correct digit; Kahan's example (a = 94906265.625, b = -189812534.0,
//    c = 94906268.375) gives 0 where the exact value is 7.5625, which reports two roots as one double
//    root. quadratic_discriminant detects the near-cancellation and recovers the rounding errors of
//    both products with std::fma.
// 2. Cancellation in the root. (-b + sqrt(d)) / (2a) subtracts nearly equal numbers when b^2 >> 4ac,
//    so the small root keeps few correct digits. Instead the larger-magnitude root is computed
//    against the sign of b, where no cancellation happens, and the other one follows from the product
//    of the roots, c / q.
//
// Reproducibility (docs/decisions/D-004): both formulas are fixed here down to the order of the
// operations, and std::sqrt and std::fma are correctly rounded on every platform, so a given input
// gives bit-identical output in every build. This is why fma is allowed while multiply-add
// contraction is not: the function is fully specified, contraction is not, and the build adds
// -ffp-contract=off so the compiler cannot contract these expressions on its own.
//
// Domain: finite coefficients whose products b*b and 4*a*c neither overflow nor fall into the
// subnormal range, because the fma correction of the discriminant is exact only then. NaN or infinite
// input gives unspecified output.
//
// Discriminant: W. Kahan, "On the Cost of Floating-Point Computation Without Extra-Precise
// Arithmetic" (2004).
#pragma once

#include <array>
#include <cmath>

namespace cad::math {

// The real roots of a quadratic (or of the linear or constant equation it degenerates to), as
// returned by solve_quadratic.
// count is 0, 1 or 2, or -1 when every x is a root (a = b = c = 0). The first count entries of roots
// are in ascending order; the rest stay 0.0.
struct QuadraticRoots {
  int count = 0;                         // 0, 1 or 2 roots; -1 when every x is a root (a = b = c = 0)
  std::array<double, 2> roots{0.0, 0.0}; // the first `count` entries, ascending; the rest stay 0.0
};

// b*b - 4*a*c, corrected for the cancellation of the two products.
// In: a, b, c, the coefficients; finite, and b*b and 4*a*c neither overflowing nor subnormal.
// Out: the nearest double to the exact b*b - 4*a*c whenever the products are in that range, computed
// as p = b*b, q = (4*a)*c, d = p - q, and, when p and q nearly cancel (p + q >= 3*|d|), as
// d = (p - q) + (dp - dq) with dp = fma(b, b, -p) and dq = fma(4*a, c, -q) the exact rounding errors
// of p and q. Outside that cancellation the plain p - q is returned unchanged, so a discriminant
// whose products do not cancel keeps exactly the bits that one subtraction gives.
// Edge cases: an exact zero discriminant is returned as 0.0; a and c may be 0, and a of either sign.
// Thread safety: reads only its arguments.
inline double quadratic_discriminant(double a, double b, double c) noexcept {
  const double p = b * b;
  const double q = (4.0 * a) * c;
  double d = p - q;
  if (!(p + q < 3.0 * std::fabs(d))) {  // p and q nearly cancel: recover their rounding errors
    const double dp = std::fma(b, b, -p);
    const double dq = std::fma(4.0 * a, c, -q);
    d = (p - q) + (dp - dq);
  }
  return d;
}

// Solves a x^2 + b x + c = 0, including the linear and constant equations a quadratic degenerates to.
// In: a, b, c, the coefficients; finite, with b*b and 4*a*c neither overflowing nor subnormal.
// Out: a 0 is treated as 0 (including -0.0): b not 0 gives count 1 with roots[0] = -c / b, else c not
// 0 gives count 0, else count -1. For a not 0, with d = quadratic_discriminant(a, b, c): d < 0 gives
// count 0; d of 0 gives count 1 and roots[0] = -b / (2*a), a double root reported once; d > 0 gives
// count 2 with s = sqrt(d), q = -0.5 * (b + copysign(s, b)), x1 = q / a and x2 = c / q, stored
// ascending. copysign puts q against the sign of b, so x1 is the larger-magnitude root and free of
// cancellation, and x2 follows from the product of the roots.
// Edge cases: q is never 0 when d > 0 — s > 0 takes the sign of b (copysign, so +s when b is +0.0),
// making |b + copysign(s, b)| >= s > 0 — so x2 is always a finite division. A zero root keeps the
// sign the division gives. NaN or infinite input gives unspecified output.
// Thread safety: reads only its arguments.
inline QuadraticRoots solve_quadratic(double a, double b, double c) noexcept {
  QuadraticRoots out;
  const bool a_zero = !(a < 0.0) && !(a > 0.0);
  if (a_zero) {  // linear or constant equation
    const bool b_zero = !(b < 0.0) && !(b > 0.0);
    if (!b_zero) {
      out.count = 1;
      out.roots[0] = -c / b;
      return out;
    }
    const bool c_zero = !(c < 0.0) && !(c > 0.0);
    out.count = c_zero ? -1 : 0;  // 0 x^2 + 0 x + 0 = 0 holds for every x
    return out;
  }
  const double d = quadratic_discriminant(a, b, c);
  if (d < 0.0) {
    return out;  // count 0: no real root
  }
  const bool d_zero = !(d < 0.0) && !(d > 0.0);
  if (d_zero) {
    out.count = 1;
    out.roots[0] = -b / (2.0 * a);
    return out;
  }
  const double s = std::sqrt(d);
  const double q = -0.5 * (b + std::copysign(s, b));
  const double x1 = q / a;
  const double x2 = c / q;
  out.count = 2;
  out.roots[0] = x1 < x2 ? x1 : x2;
  out.roots[1] = x1 < x2 ? x2 : x1;
  return out;
}

}  // namespace cad::math
