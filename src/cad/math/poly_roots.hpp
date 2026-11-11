// poly_roots.hpp — the real roots of a polynomial of degree 0 to 4 inside a closed interval,
// found by isolating with the derivative's roots and then bisecting each monotone piece.
//
// The general root finder of SPEC §13 behind "cad/math/roots.hpp" (quadratics only). The
// line-torus intersection of M2 reduces to a quartic in the line parameter and later
// intersections give cubics and quartics too, all of them to be solved on the interval that means
// something geometrically (the segment), which is why the interval is part of the interface.
//
// Method. The roots of the derivative cut [lo, hi] into intervals on which the polynomial is
// monotone: between two consecutive critical points the derivative keeps a sign, and a polynomial
// whose derivative never vanishes is monotone. A monotone piece therefore holds at most one root,
// and if the values at its two ends have opposite signs then, a polynomial being continuous, the
// intermediate value theorem gives at least one root in it: exactly one. Bisection finds it,
// keeping the half where the signs at the two ends still differ.
//
// No tolerance is involved. Bisection ends when the midpoint 0.5 * (l + h) is no longer strictly
// between l and h, which means l and h are adjacent doubles with the root between them, or earlier
// when it lands on a midpoint whose computed value is exactly 0. In the first case the returned
// double is the end whose |p| is smaller, so the answer is the closer of the two neighbours of the
// root as far as the computed values can tell. The roots at the breakpoints themselves are
// reported when their value is exactly 0, and such a root is added once: the piece before it has no
// strict sign change (a 0 value is neither below nor above 0), so that piece adds nothing and only
// the check of the breakpoint's own value reports it. add's rule (skip an x that does not exceed
// the last root already found) matters for a different case: a bisection result that equals a
// neighbouring breakpoint, or the result of the next piece, which can only happen when roots lie
// within an ulp of a critical point.
//
// Known limit. A root of even multiplicity where the computed value is not exactly 0 can be
// missed. Such a root does not change the sign of the polynomial: the values on both sides have
// the same sign, so no piece around it has opposite signs at its ends and nothing reports it
// unless a breakpoint or a bisection midpoint happens to fall exactly on it. The double root
// sqrt(2) of (x^2 - 2)^2 is the example: the sign of the polynomial is + on both sides. Callers
// that need tangencies detect them separately, as D-008 did for the line-cylinder intersection.
//
// Reproducibility (docs/decisions/D-004). Only + - * / and std::fabs are used, each exact or
// correctly rounded, with the order of operations fixed here (Horner's rule in the stated order,
// midpoint 0.5 * (l + h)), so a given input gives bit-identical output in every build.
//
// Preconditions: 0 <= degree <= 4; c[degree] is a nonzero normal double; the coefficients with
// index <= degree are finite; lo < hi, both finite with |lo|, |hi| <= 1e300. Within them the
// output has at most `degree` roots. A NaN in a coefficient with index above degree is never read
// (poly_eval reads c[degree] down to c[0], and the derivative d[k] = (k + 1) * c[k + 1] reads
// c[1] .. c[degree]); a NaN elsewhere gives unspecified output.
#pragma once

#include <array>
#include <cmath>

namespace cad::math {

// The roots found by poly_roots_in, ascending and distinct; at most `degree` of them. Entries from
// count on stay 0.0.
struct PolyRoots {
  int count = 0;
  std::array<double, 4> roots{0.0, 0.0, 0.0, 0.0};
};

// The value at x of the polynomial in c (c[k] the coefficient of x^k, entries above degree
// ignored), by Horner's rule in the fixed order r = c[degree], then r = r * x + c[k] for
// k = degree - 1 down to 0. The products and sums may overflow to infinity when x is far from the
// roots; their sign is still the sign of the polynomial there.
// Thread safety: reads only its arguments.
inline double poly_eval(const std::array<double, 5>& c, int degree, double x) noexcept {
  const double* const p = c.data();  // indexed with int loop variables
  double r = p[degree];
  for (int k = degree - 1; k >= 0; --k) r = r * x + p[k];
  return r;
}

namespace detail {

// A root in [l, h] of the polynomial c of the given degree, by bisection. In: pl = poly_eval(c,
// degree, l) and ph = poly_eval(c, degree, h), both nonzero and of opposite signs (the caller has
// just checked that), with l < h. Out: the midpoint of the loop, which returns as soon as it is an
// exact zero of the polynomial; otherwise, once the midpoint is no longer strictly between l and h
// (adjacent doubles), the end whose |p| is smaller. ph is only read in that last comparison.
// Reproducible: the midpoint is 0.5 * (l + h) and only + * / and std::fabs are used.
// Thread safety: reads only its arguments.
inline double poly_bisect(const std::array<double, 5>& c, int degree, double l, double h, double pl,
                          double ph) noexcept {
  for (int i = 0; i < 2200; ++i) {  // 2200 halvings cover any interval of doubles; the loop ends
    const double m = 0.5 * (l + h); // on its own once l and h are adjacent
    if (!(l < m && m < h)) break;
    const double pm = poly_eval(c, degree, m);
    if (!(pm < 0.0) && !(pm > 0.0)) return m;
    if ((pm < 0.0) == (pl < 0.0)) {
      l = m;
      pl = pm;
    } else {
      h = m;
      ph = pm;
    }
  }
  return std::fabs(pl) <= std::fabs(ph) ? l : h;
}

}  // namespace detail

// The real roots of the polynomial c (c[k] the coefficient of x^k, entries above degree ignored)
// in the closed interval [lo, hi], ascending and distinct, at most `degree` of them.
// How: the roots of the derivative in [lo, hi] are found by the same recursion (a degree-1
// derivative has none), the breakpoints lo, those roots strictly inside and hi cut the interval
// into monotone pieces, and a piece is reported as described in the file header: its left value an
// exact zero gives its left end as a root, opposite signs at the two ends give the bisection
// result, and an exact zero at the last breakpoint gives hi. degree 0 returns no roots.
// Preconditions: 0 <= degree <= 4; c[degree] a nonzero normal double; coefficients with index
// <= degree finite; lo < hi, both finite with |lo|, |hi| <= 1e300. Values at the breakpoints may
// overflow to infinity there, which does not change any sign. A root of even multiplicity whose
// computed value is not exactly 0 can be missed (file header).
// Thread safety: reads only its arguments.
inline PolyRoots poly_roots_in(const std::array<double, 5>& c, int degree, double lo,
                               double hi) noexcept {
  PolyRoots out;
  if (degree == 0) return out;

  std::array<double, 5> d{0.0, 0.0, 0.0, 0.0, 0.0};  // the derivative
  // The counter is an int compared with degree. Casting degree to std::size_t for the bound makes
  // the -O3 build warn: it considers a call with a negative degree, which valid input never gives,
  // where that bound is huge and the reads of c run past the end of the array.
  for (int k = 0; k < degree; ++k)
    d[static_cast<std::size_t>(k)] =
        static_cast<double>(k + 1) * c[static_cast<std::size_t>(k + 1)];
  const PolyRoots crit = poly_roots_in(d, degree - 1, lo, hi);

  std::array<double, 5> b{lo, 0.0, 0.0, 0.0, hi};  // breakpoints: at most 1 + (degree - 1) + 1
  std::size_t nb = 1;
  for (std::size_t i = 0; i < static_cast<std::size_t>(crit.count); ++i) {
    const double x = crit.roots[i];
    if (lo < x && x < hi) b[nb++] = x;
  }
  b[nb++] = hi;

  std::array<double, 5> pv{0.0, 0.0, 0.0, 0.0, 0.0};
  for (std::size_t i = 0; i < nb; ++i) pv[i] = poly_eval(c, degree, b[i]);

  double* const found = out.roots.data();
  const auto add = [&](double x) {  // ascending and distinct, at most `degree` of them
    if (out.count == degree) return;
    if (out.count > 0 && !(x > found[out.count - 1])) return;
    found[out.count] = x;
    ++out.count;
  };

  for (std::size_t i = 0; i + 1 < nb; ++i) {
    if (!(pv[i] < 0.0) && !(pv[i] > 0.0)) {
      add(b[i]);
    } else if ((pv[i] < 0.0 && pv[i + 1] > 0.0) || (pv[i] > 0.0 && pv[i + 1] < 0.0)) {
      add(detail::poly_bisect(c, degree, b[i], b[i + 1], pv[i], pv[i + 1]));
    }
  }
  if (!(pv[nb - 1] < 0.0) && !(pv[nb - 1] > 0.0)) add(b[nb - 1]);
  return out;
}

}  // namespace cad::math
