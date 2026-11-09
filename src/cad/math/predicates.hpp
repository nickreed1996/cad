// predicates.hpp — exact robust geometric predicates: `orient2d`, which side of a directed 2D line a
// point is on.
//
// What orientation means. Given three sketch points a, b, c, `orient2d` answers one question: is c to
// the left of the directed line a->b, to the right of it, or exactly on it? Equivalently, are a, b, c
// in counter-clockwise, clockwise or degenerate (collinear) order. The answer is the sign of the
// determinant
//   det = (a.x - c.x) * (b.y - c.y) - (a.y - c.y) * (b.x - c.x)
//       = ax*by - ax*cy + bx*cy - bx*ay + cx*ay - cx*by (expanded in the original coordinates),
// and the sign convention is +1 for counter-clockwise (c left of a->b), -1 for clockwise and 0 for
// collinear, including the cases where points coincide. +1 means a turn to the left, matching
// Shewchuk's predicates.c, where a positive ccw() returns 1.0.
//
// Why exactness matters (docs/decisions/D-003 item 3). This sign decides topology: which side of an
// edge a sketch region lies on, whether a point is inside a polygon, which end of an edge a trim
// keeps. Computed in rounded doubles it is wrong whenever the three points are nearly collinear and
// the determinant is dwarfed by the products that make it up, and then the same configuration gets
// two different topologies depending on rounding. Every later 2D decision must therefore be able to
// trust this one function, so it is computed exactly, with the expansion arithmetic of
// "cad/math/expansion.hpp" built from the error-free transformations of "cad/math/eft.hpp".
//
// Filter, then exact. The exact path costs about a hundred operations, so `orient2d` first evaluates
// det in plain doubles and compares it against Shewchuk's a priori error bound kCcwErrBoundA times
// the sum of the magnitudes of the two products. A det larger than that bound cannot have had its
// sign changed by rounding, so the common non-degenerate case returns after evaluating det and
// errbound in plain doubles (9 rounded operations) and at most two comparisons. Only when
// det is that close to zero — genuinely near-degenerate input — does the filter hand over to
// `orient2d_exact`, which takes the time to be right. The two functions return the same sign for
// every input; the filter only decides how long that takes.
//
// Reference: J. R. Shewchuk, "Adaptive Precision Floating-Point Arithmetic and Fast Robust Geometric
// Predicates", Discrete & Computational Geometry 18 (1997), 1-41; and his
// public-domain predicates.c (`orient2dexact`, `orient2dfast`, `ccwerrboundA`). The determinant
// expansion, the order the six products are summed in, and the filter's expressions and their order
// are fixed here and may not be reassociated (docs/decisions/D-004).
//
// Key rules
// - Valid input range: finite coordinates whose products neither overflow nor underflow, roughly
//   |x| between 2^-500 and 2^500, or exactly 0. Outside that `two_product` stops being exact, which
//   is its documented edge case; NaN and infinity are not handled and give a meaningless sign.
// - The differences a.x - c.x and so on are deliberately never formed. A difference of two nearby
//   large coordinates rounds, and that rounding alone can change det's sign (the tested case:
//   a.x - c.x = 2^53 + 1 rounds to 2^53). `orient2d_exact` expands in the original coordinates
//   instead, where every product is exact and no subtraction happens until the components are summed.
// - No heap: every buffer is a fixed-size std::array on the stack, sized to the worst case the
//   expansion algorithms can write, so a call never overflows and never retries.
// - Comparisons use < and > only, never ==, because library code is built with -Wfloat-equal
//   (AGENTS.md rule 4); a component counts as nonzero when `x < 0.0 || x > 0.0`.
// - Every function is noexcept, allocates nothing and reads only its arguments, so all of them are
//   trivially thread-safe.
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <span>

#include "cad/math/eft.hpp"
#include "cad/math/expansion.hpp"
#include "cad/math/point2.hpp"

namespace cad::math {

// Half an ulp of 1.0, the unit round-off of IEEE-754 binary64: the largest error one rounding of a
// normal value can make, as a fraction of that value. Written as a hex literal so the constant is
// exactly 2^-53 rather than a rounded decimal.
inline constexpr double kEps = 0x1.0p-53;

// Shewchuk's ccwerrboundA: the a priori bound for `orient2d`'s filter. If
// |det| > kCcwErrBoundA * (|detleft| + |detright|), the rounded det has the same sign as the exact
// det, where detleft and detright are the filter's two products. About 3.3e-16, i.e. a few ulps, so
// the filter passes all but the most nearly collinear input.
inline constexpr double kCcwErrBoundA = (3.0 + 16.0 * kEps) * kEps;

// Sign of det = (a.x - c.x) * (b.y - c.y) - (a.y - c.y) * (b.x - c.x), computed exactly.
// In: a, b, c, three sketch points with finite coordinates in the range stated in the file header.
// Out: +1 if a, b, c are in counter-clockwise order (c left of the directed line a->b), -1 if
// clockwise, 0 if collinear, including repeated points.
// How: det expanded in the original coordinates,
//   ax*by - ax*cy + bx*cy - bx*ay + cx*ay - cx*by,
// six products the differences could never round. Each product's exact {lo, hi} pair from two_product
// is a two-component expansion ({lo, hi} by increasing magnitude, or {hi} when lo is zero and {0.0}
// when the product is zero; both parts negated for a subtracted term), and the six are summed with
// expansion_sum, whose output is itself an exact expansion. The buffers hold 12 doubles, the most the
// six two-part terms can produce. An expansion's components are nonzero and strictly increasing in
// magnitude, so the sign of the sum is the sign of its last, largest component; a sum that cancels
// completely is the single component 0.0 and gives 0.
// Complexity: six two_product calls (17 operations each) and five linear merges over at most 12
// components; no allocation.
// Edge cases: any repeated point gives 0, as does any collinear triple, however large the
// coordinates. Not a total predicate for NaN or infinite coordinates, which are outside its contract.
inline int orient2d_exact(Point2 a, Point2 b, Point2 c) noexcept {
  // Worst-case component count: each of the six products contributes two components, and
  // expansion_sum never writes more than its two inputs together.
  constexpr std::size_t kMaxComponents = 12;
  std::array<double, kMaxComponents> acc{};   // running sum, n components of it
  std::array<double, kMaxComponents> rest{};  // merge output; must not overlap acc
  std::size_t n = 0;

  // Merges one term subtract ? -(p * q) : +(p * q) into acc.
  // The term is built smallest-component-first, so a nonzero lo leads and a zero lo is dropped
  // rather than written as a zero component, which an expansion must not contain.
  const auto add_product = [&](double p, double q, bool subtract) {
    const TwoTerm product = two_product(p, q);
    const double lo = subtract ? -product.lo : product.lo;
    const double hi = subtract ? -product.hi : product.hi;
    std::array<double, 2> term{hi, 0.0};
    std::size_t m = 1;
    if (lo < 0.0 || lo > 0.0) {
      term = {lo, hi};
      m = 2;
    }
    if (n == 0) {
      // First term: nothing to merge with, so it is already the sum.
      for (std::size_t i = 0; i < m; ++i) {
        acc[i] = term[i];
      }
      n = m;
      return;
    }
    // Before the k-th term the sum holds at most 2 * (k - 1) components and the term 2, so 12 slots
    // always satisfy expansion_sum's requirement of e.size() + f.size().
    const std::size_t merged =
        expansion_sum(std::span<const double>(acc.data(), n), std::span<const double>(term.data(), m),
                      std::span<double>(rest.data(), kMaxComponents));
    for (std::size_t i = 0; i < merged; ++i) {
      acc[i] = rest[i];
    }
    n = merged;
  };

  // The expansion above, in the fixed order the terms are summed in.
  add_product(a.x, b.y, false);
  add_product(a.x, c.y, true);
  add_product(b.x, c.y, false);
  add_product(b.x, a.y, true);
  add_product(c.x, a.y, false);
  add_product(c.x, b.y, true);

  const double largest = acc[n - 1];
  if (largest > 0.0) {
    return 1;
  }
  if (largest < 0.0) {
    return -1;
  }
  return 0;
}

// Same sign as `orient2d_exact`, decided without expansion arithmetic whenever the rounded determinant
// is far enough from zero that rounding cannot have flipped it.
// In: a, b, c, as for `orient2d_exact`.
// Out: identical to `orient2d_exact(a, b, c)` for every input: +1 counter-clockwise (c left of
// a->b), -1 clockwise, 0 collinear.
// How: det in plain doubles, then Shewchuk's filter.
//   detleft  = (a.x - c.x) * (b.y - c.y), detright = (a.y - c.y) * (b.x - c.x), det = detleft -
//   detright, errbound = kCcwErrBoundA * (|detleft| + |detright|).
// det above errbound gives +1, det below -errbound gives -1; anything nearer zero is too close to
// decide from rounded arithmetic and goes to `orient2d_exact`. The bound compares against the
// magnitudes of the two products, so it stays valid when the coordinates are large and nearly equal,
// where the rounded det is worthless.
// Complexity: evaluating det and errbound in plain doubles (9 rounded operations) and at most two
// comparisons for a typical non-degenerate triple; the exact path's cost only for near-collinear ones.
// Edge cases: the differences here do round, which is why the result is trusted only outside the
// bound; a det that underflows or a coordinate product that overflows falls through to the exact
// path, whose contract the input then has to satisfy.
inline int orient2d(Point2 a, Point2 b, Point2 c) noexcept {
  const double detleft = (a.x - c.x) * (b.y - c.y);
  const double detright = (a.y - c.y) * (b.x - c.x);
  const double det = detleft - detright;
  const double errbound = kCcwErrBoundA * (std::fabs(detleft) + std::fabs(detright));
  if (det > errbound) {
    return 1;
  }
  if (-det > errbound) {
    return -1;
  }
  return orient2d_exact(a, b, c);
}

}  // namespace cad::math
