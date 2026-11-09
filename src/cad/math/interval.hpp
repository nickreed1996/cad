// interval.hpp — closed intervals of doubles with outward-rounded arithmetic: the cheap sign filter
// that sits in front of the exact predicates.
//
// What it is for. A predicate such as orient2d is usually either obviously positive or obviously
// negative and only rarely sits near zero, but the exact path (expansions, docs/decisions/D-003)
// costs a lot. Evaluating the same expression over intervals instead of over points gives a result
// that provably contains every value the real numbers could produce. When that interval excludes
// zero the sign is settled and no exact arithmetic is needed; only when it contains zero does the
// caller pay for the expansion. So the value of an interval here is one bit — "the sign is decided"
// — and everything below is aimed at getting that bit cheaply and never wrongly.
//
// The containment guarantee. For real x in a, y in b, and op one of + - * /, the returned interval
// contains the exact real value of x op y. It is guaranteed, not probabilistic: floating-point
// rounding cannot escape it.
//
// Why one nextafter step suffices. Each bound is computed in ordinary round-to-nearest and then
// stepped one double outward. Round-to-nearest returns the nearest representable value, so its
// error is at most half an ulp of that value — never more than the gap to the neighbour on the side
// it rounded away from, and the two neighbours are one ulp apart. Stepping one whole double outward
// therefore reaches past the exact real operand value, whatever the rounding did. Rounding is
// monotonic (a <= b implies fl(a op c) <= fl(b op c) for + * /), which is what lets the minimum of
// the four rounded products stand for the minimum of the four exact ones: the exact extremes are
// attained at the endpoints, each rounds within half an ulp of itself, and the outward step covers
// that half ulp for all of them at once.
//
// Why the FPU rounding mode is left alone. The classical alternative is to round the low bound in
// direction toward -infinity and the high bound toward +infinity. That needs fesetenv around every
// operation: it is not async-signal-safe, it is not thread-local in the way callers expect, it
// inhibits optimisation of the surrounding code, and a mode leaking past an early return silently
// corrupts unrelated arithmetic. The nextafter form is plain portable code, and because the operand
// expression and the step are both fixed, the same inputs give bit-identical bounds in every build
// and at any thread count (docs/decisions/D-004).
//
// The price. The outward step is unconditional, so a bound that was already exact still moves one
// ulp. Intervals widen by one ulp per operation even when every operation was exact: point_interval(0.5)
// + point_interval(0.5) returns [next_down(1.0), next_up(1.0)], not [1.0, 1.0]. That is accepted —
// it keeps the formulas fixed and reproducible, and a filter only needs to be sound, not tight.
// Two consequences a caller must remember: an interval never shrinks under arithmetic, and
// certainly_positive()/certainly_negative() stay false a little longer than a tight interval would.
//
// Domain. Operands have finite bounds with lo <= hi; the struct enforces neither, and a reversed
// interval gives results with a reversed (unsound) bound. Results may have infinite bounds, from
// overflow or from dividing by an interval that contains zero. Feeding an infinite bound back into
// operator*, operator/ or square is not specified: it can yield NaN (0 * infinity) or an interval
// that no longer contains anything, so stop the computation or fall back to the exact path when a
// bound is no longer finite. NaN bounds propagate through nothing here in a defined way either —
// comparisons with NaN are false, so contains() and the sign queries return false.
//
// Only <cmath> (std::nextafter), <limits> (infinity) and <algorithm> (std::min/std::max) are used.
// Nothing is constexpr: std::nextafter is not a constant expression in C++20.
#pragma once

#include <algorithm>
#include <cmath>
#include <limits>

namespace cad::math {

namespace detail {
// Spellings of the two infinities, so the direction arguments below read as intent.
inline constexpr double kIntervalNegInf = -std::numeric_limits<double>::infinity();
inline constexpr double kIntervalPosInf = std::numeric_limits<double>::infinity();
}  // namespace detail

// [lo, hi], the closed interval from lo to hi. Keeps nothing else, so an array of them is flat and
// trivially copyable. The caller maintains the invariant lo <= hi; see the file header for what
// happens when that or finiteness is broken.
struct Interval {
  double lo = 0.0;
  double hi = 0.0;
};

// One double below x: std::nextafter(x, -infinity).
// In: x, any double. Out: the next representable value toward -infinity, so next_down(0.0) is
// -denorm_min(); next_down(-infinity) is -infinity and next_down(+infinity) is the largest finite
// double. NaN gives NaN.
inline double next_down(double x) noexcept { return std::nextafter(x, detail::kIntervalNegInf); }

// One double above x: std::nextafter(x, +infinity).
// In: x, any double. Out: the next representable value toward +infinity, so next_up(-0.0) is
// +denorm_min(); next_up(+infinity) is +infinity and next_up(-infinity) is the largest finite
// double (the negative of the largest, i.e. -max()). NaN gives NaN.
inline double next_up(double x) noexcept { return std::nextafter(x, detail::kIntervalPosInf); }

// The degenerate interval [x, x], written exactly: no outward step, because x is already exactly
// representable and there is no rounding error to cover. In: x, any double, infinities included.
inline Interval point_interval(double x) noexcept { return {x, x}; }

// The whole real line, [-infinity, +infinity]: the result of dividing by an interval that contains
// zero, where the quotient is unbounded. It carries no information, so a caller that sees one (or
// any non-finite bound) knows the filter gave up and must take the exact path.
inline Interval entire_interval() noexcept { return {detail::kIntervalNegInf, detail::kIntervalPosInf}; }

// Interval addition: [down(a.lo + b.lo), up(a.hi + b.hi)].
// The extremes of a sum are the sums of the like extremes, and each rounded sum is one step out.
// Overflow is absorbed: a lower bound that overflows to +infinity steps back down to the largest
// finite double, an upper bound stays +infinity.
inline Interval operator+(Interval a, Interval b) noexcept {
  return {next_down(a.lo + b.lo), next_up(a.hi + b.hi)};
}

// Interval subtraction: [down(a.lo - b.hi), up(a.hi - b.lo)].
// a - b is minimised by the smallest a against the largest b, so each bound pairs an lo with the
// other operand's hi. Same overflow behaviour as operator+.
inline Interval operator-(Interval a, Interval b) noexcept {
  return {next_down(a.lo - b.hi), next_up(a.hi - b.lo)};
}

// Interval negation: [-a.hi, -a.lo], exactly. Negation is a sign flip, which is exact in binary
// floating point, so there is nothing to widen and no step is taken.
inline Interval operator-(Interval a) noexcept { return {-a.hi, -a.lo}; }

// Interval multiplication by the four endpoint products:
// p0 = a.lo * b.lo, p1 = a.lo * b.hi, p2 = a.hi * b.lo, p3 = a.hi * b.hi;
// [down(min(p0, p1, p2, p3)), up(max(p0, p1, p2, p3))].
// Taking the min and max of all four products is what makes the sign cases (both operands one-signed
// or zero-straddling) come out right without branching. std::min/std::max return the first argument
// that attains the extreme, so a product of signed zeros keeps the sign of p0 before the outward
// step. Overflow gives an infinite outer bound.
inline Interval operator*(Interval a, Interval b) noexcept {
  const double p0 = a.lo * b.lo;
  const double p1 = a.lo * b.hi;
  const double p2 = a.hi * b.lo;
  const double p3 = a.hi * b.hi;
  return {next_down(std::min({p0, p1, p2, p3})), next_up(std::max({p0, p1, p2, p3}))};
}

// Interval division by the four endpoint quotients, unless the divisor contains zero:
// if b.lo <= 0.0 && 0.0 <= b.hi (zero inside or at either endpoint) the quotient is unbounded and
// entire_interval() is returned; otherwise
// q0 = a.lo / b.lo, q1 = a.lo / b.hi, q2 = a.hi / b.lo, q3 = a.hi / b.hi;
// [down(min(q0, q1, q2, q3)), up(max(q0, q1, q2, q3))].
// A divisor that excludes zero keeps 1/b monotone over the whole interval, which is why the four
// endpoints suffice; b containing zero is the only case where the range is not attained at a
// endpoint. Division is not exact, so both bounds take the outward step.
inline Interval operator/(Interval a, Interval b) noexcept {
  if (b.lo <= 0.0 && 0.0 <= b.hi) {
    return entire_interval();
  }
  const double q0 = a.lo / b.lo;
  const double q1 = a.lo / b.hi;
  const double q2 = a.hi / b.lo;
  const double q3 = a.hi / b.hi;
  return {next_down(std::min({q0, q1, q2, q3})), next_up(std::max({q0, q1, q2, q3}))};
}

// The exact range of x * x for x in a, tighter than a * a.
// if a.lo <= 0.0 && 0.0 <= a.hi: [0.0, up(max(a.lo * a.lo, a.hi * a.hi))]. The vertex x = 0 is
// inside, so the lower bound is 0.0 written exactly — never stepped down and never -0.0.
// otherwise (a lies entirely on one side of zero, where x * x is monotone):
// s0 = a.lo * a.lo, s1 = a.hi * a.hi; [down(min(s0, s1)), up(max(s0, s1))].
// a * a would pair a negative lo with a positive hi and report a range reaching below zero, which
// would lose the sign information that made square() worth calling.
inline Interval square(Interval a) noexcept {
  if (a.lo <= 0.0 && 0.0 <= a.hi) {
    return {0.0, next_up(std::max(a.lo * a.lo, a.hi * a.hi))};
  }
  const double s0 = a.lo * a.lo;
  const double s1 = a.hi * a.hi;
  return {next_down(std::min(s0, s1)), next_up(std::max(s0, s1))};
}

// The smallest interval containing both a and b: [min(a.lo, b.lo), max(a.hi, b.hi)], written
// exactly. Both bounds are copied operands, so no rounding happens and no outward step is taken;
// hull() is the one operation here that does not widen. In: any two operands with lo <= hi.
inline Interval hull(Interval a, Interval b) noexcept {
  return {std::min(a.lo, b.lo), std::max(a.hi, b.hi)};
}

// Whether x lies in a: a.lo <= x && x <= a.hi, endpoints inclusive.
// In: a with lo <= hi; x, any double. False if x is NaN or a has a NaN bound.
inline bool contains(Interval a, double x) noexcept { return a.lo <= x && x <= a.hi; }

// Whether every value in a is positive: a.lo > 0.0.
// True means the sign is decided and no exact arithmetic is needed. An interval whose lo is exactly
// 0.0 is not certainly positive, so callers that must treat zero as positive use contains() or a
// test on lo instead.
inline bool certainly_positive(Interval a) noexcept { return a.lo > 0.0; }

// Whether every value in a is negative: a.hi < 0.0. The mirror of certainly_positive(); an hi of
// exactly 0.0 is not certainly negative.
inline bool certainly_negative(Interval a) noexcept { return a.hi < 0.0; }

}  // namespace cad::math
