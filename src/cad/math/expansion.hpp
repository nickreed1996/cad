// expansion.hpp — Shewchuk's expansion arithmetic: a real number held exactly as an ordered sum of
// doubles, so the sign of a determinant can be decided without ever asking a rounded value.
//
// An expansion is a sequence e[0], e[1], ..., e[n-1] of doubles that satisfies:
//   - increasing magnitude: |e[0]| < |e[1]| < ... < |e[n-1]|,
//   - no zero components, except the expansion of zero, which is the single component {0.0},
// and it represents the real number e[0] + e[1] + ... + e[n-1], exactly. Each component carries the
// bits the previous ones could not hold, so length grows with the information in the value, not with
// a fixed word size: 3 + 2^60 is {3.0, 0x1.0p60}, and a sum that cancels exactly is {0.0}.
//
// Why the predicates need it (docs/decisions/D-003 item 3): orientation, incircle and side-of-sphere
// are signs of determinants. Computed in rounded arithmetic their sign flips when the points come
// near a degenerate configuration, and one flipped sign splits a solid inconsistently. Computed as
// an expansion, the sign is the sign of the largest component and is right for every input the
// arithmetic can hold, however close to degenerate. The cost is that sums and products of expansions
// must themselves be exact, which is what these three functions provide.
//
// Reference: J. R. Shewchuk, "Adaptive Precision Floating-Point Arithmetic and Fast Robust Geometric
// Predicates", Discrete & Computational Geometry 18 (1997), 1-41, algorithms 3.6 (merge) and 3.8
// (scale), and his public-domain predicates.c, where these are `fast_expansion_sum_zeroelim`,
// `scale_expansion_zeroelim` and `estimate`. "ZeroElim" is Shewchuk's name for dropping the zero
// components from the output; here a result whose components have all cancelled is the one-component
// expansion {0.0} rather than the empty one, so an expansion is never empty.
//
// Differences from predicates.c, beyond that last point:
//   - It reads `e[++eindex]` one element past the end of the input array while merging. Here each
//     component is read only while its index is in range.
//   - It tests components with `!=` on doubles. Library code forbids that (-Wfloat-equal), so here a
//     component is nonzero when `x < 0.0 || x > 0.0`, which for the finite components Shewchuk's
//     algorithms work with agrees with `!= 0.0`.
//   - The merge test stays exactly his: take the next component from e when `(fnow > enow) ==
//     (fnow > -enow)`, which is |enow| <= |fnow| with his sign-dependent tie-break.
//
// Key rules
// - Nothing here allocates: every function writes into a buffer the caller supplies, and the comment
//   on each one states the size that buffer needs. The bounds are what Shewchuk's algorithms can
//   write at worst, so a caller that allocates them never overflows and never has to retry.
// - Inputs must be finite expansions in the order above, and the outputs are too; that is what the
//   algorithms guarantee and what the tests check (exact int64 totals, strict increase, no zeros).
//   Components of a magnitude whose product overflows, or subnormal components, are not exact — see
//   "cad/math/eft.hpp", which the products here delegate to.
// - Results are bit-for-bit reproducible (docs/decisions/D-004) and identical to predicates.c's:
//   components are absorbed in Shewchuk's order with no reassociation. Where he uses Fast_Two_Sum
//   (the first merge step; the high term in scaling) this file uses two_sum, starting the merge from
//   q = 0.0. Both are error-free, so they return the same two doubles whenever Fast_Two_Sum's
//   precondition holds, which it does at those steps; two_sum just costs three more operations.
#pragma once

#include <cstddef>
#include <span>

#include "cad/math/eft.hpp"

namespace cad::math {

// h = e + f exactly: Shewchuk's fast_expansion_sum_zeroelim. The two expansions are merged by
// magnitude and each component is absorbed into a running sum with two_sum, so what is written to h
// is the exact low-order residue at each step and the final running sum is the largest component.
//
// Inputs: e and f, non-empty expansions, each of whose components is finite and ordered by strictly
// increasing magnitude. h must hold e.size() + f.size() doubles (the most the merge can write) and
// must not overlap e or f.
// Returns: the number of components written to h, in increasing magnitude — always at least 1 — or 0
// if e or f is empty or h is too small, in which case nothing is written. If the sums cancel, the
// result is the single component 0.0.
// Complexity: O(e.size() + f.size()).
inline std::size_t expansion_sum(std::span<const double> e, std::span<const double> f,
                                 std::span<double> h) noexcept {
  if (e.empty() || f.empty() || h.size() < e.size() + f.size()) {
    return 0;
  }
  std::size_t eindex = 0;
  std::size_t findex = 0;
  std::size_t hindex = 0;
  double q = 0.0;
  while (eindex < e.size() || findex < f.size()) {
    // Next component: whichever expansion has the smaller magnitude left, or the one still left.
    double enow;
    if (findex == f.size()) {
      enow = e[eindex];
      ++eindex;
    } else if (eindex == e.size()) {
      enow = f[findex];
      ++findex;
    } else {
      const double enext = e[eindex];
      const double fnext = f[findex];
      if ((fnext > enext) == (fnext > -enext)) {
        enow = enext;
        ++eindex;
      } else {
        enow = fnext;
        ++findex;
      }
    }
    const TwoTerm absorbed = two_sum(q, enow);
    q = absorbed.hi;
    if (absorbed.lo < 0.0 || absorbed.lo > 0.0) {
      h[hindex] = absorbed.lo;
      ++hindex;
    }
  }
  if ((q < 0.0 || q > 0.0) || hindex == 0) {
    h[hindex] = q;
    ++hindex;
  }
  return hindex;
}

// h = e * b exactly: Shewchuk's scale_expansion_zeroelim. Each component's product with b is the
// exact two-term two_product, and the two terms are folded into the running sum one at a time, so h
// collects every residue in increasing magnitude and the last running sum is the largest component.
//
// Inputs: e, a non-empty expansion with finite components ordered by strictly increasing magnitude;
// b, finite. h must hold 2 * e.size() doubles (the most the scaling can write) and must not overlap
// e.
// Returns: the number of components written to h, in increasing magnitude — always at least 1 — or 0
// if e is empty or h is too small, in which case nothing is written. b == 0.0 gives the single
// component 0.0.
// Complexity: O(e.size()), two_product being the 17-operation Dekker form.
inline std::size_t scale_expansion(std::span<const double> e, double b,
                                   std::span<double> h) noexcept {
  if (e.empty() || h.size() < 2 * e.size()) {
    return 0;
  }
  std::size_t hindex = 0;
  TwoTerm running = two_product(e[0], b);
  if (running.lo < 0.0 || running.lo > 0.0) {
    h[hindex] = running.lo;
    ++hindex;
  }
  for (std::size_t eindex = 1; eindex < e.size(); ++eindex) {
    const TwoTerm product = two_product(e[eindex], b);
    // The low term joins the running sum first; what falls out of that is smaller than everything
    // written so far, so it goes next, and the same for what falls out of adding the high term.
    const TwoTerm low = two_sum(running.hi, product.lo);
    if (low.lo < 0.0 || low.lo > 0.0) {
      h[hindex] = low.lo;
      ++hindex;
    }
    const TwoTerm high = two_sum(product.hi, low.hi);
    if (high.lo < 0.0 || high.lo > 0.0) {
      h[hindex] = high.lo;
      ++hindex;
    }
    running = high;
  }
  if ((running.hi < 0.0 || running.hi > 0.0) || hindex == 0) {
    h[hindex] = running.hi;
    ++hindex;
  }
  return hindex;
}

// The value of e rounded once: q = e[0], then q += e[i] for i = 1, 2, ... in order, smallest
// component first so no component is lost to a larger one any earlier than it must be. Enough to
// branch on a sign, or to print; not the exact value.
//
// Input: e, an expansion (finite components, increasing magnitude). Returns 0.0 if e is empty.
// Complexity: O(e.size()).
inline double estimate(std::span<const double> e) noexcept {
  if (e.empty()) {
    return 0.0;
  }
  double q = e[0];
  for (std::size_t i = 1; i < e.size(); ++i) {
    q += e[i];
  }
  return q;
}

}  // namespace cad::math
