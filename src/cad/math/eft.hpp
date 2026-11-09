// eft.hpp — error-free transformations: exact two-term sums, splits and products, the building
// blocks of the robust geometric predicates.
//
// An error-free transformation (EFT) of an arithmetic operation returns the correctly rounded
// double `hi` together with the exact error `lo` that the rounding made, so that `hi + lo` is the
// real-number result exactly (not approximately: exactly, in double arithmetic). Two such terms are
// called nonoverlapping when |lo| <= ulp(hi)/2, which means lo holds only bits below those of hi, so
// together they represent the exact result.
//
// Why the predicates need them (docs/decisions/D-003 item 3): orientation, side-of-sphere and the
// other sign-of-determinant tests decide topology, and a decision that flips with rounding splits
// a solid inconsistently. The adaptive predicates start from these cheap two-term forms — sums and
// products of doubles become exact two-term results, and longer exact sums (expansions) are built
// from them — and only add more precision when the leading terms come out too close to zero to
// decide a sign. Every higher-level expansion in "cad/math/expansion.hpp" is built from the four
// functions here, so their formulas are fixed and may not be reassociated.
//
// Reference: J. R. Shewchuk, "Adaptive Precision Floating-Point Arithmetic and Fast Robust
// Geometric Predicates", Discrete & Computational Geometry 18 (1997), 1-41, sections 2.4-2.6. The
// algorithms are exactly his: Knuth's Two-Sum (6 operations), Dekker's Fast-Two-Sum (3 operations),
// Veltkamp's Split with splitter 2^27+1, and Dekker's Two-Product from two splits. `std::fma` is
// deliberately not used: it is slow on CPUs without FMA hardware and the default build is portable
// (a fused Two-Product is a later, opt-in variant).
//
// Key rules
// - Each step below is written in the order and grouping the proofs use. The results depend on it,
//   so the build forbids FMA contraction and fast-math (docs/decisions/D-004); every intermediate
//   is a named local to keep the sequence visible.
// - Finite inputs only. Overflow and underflow are the edge cases, listed per function: a rounded
//   result of +/-infinity or a split argument of |a| >= 2^996 breaks exactness, and the predicates
//   reject such coordinates before reaching here.
// - Nothing here compares doubles, so there is no tolerance to pass; exactness is algebraic.
#pragma once

namespace cad::math {

// The result of an error-free transformation: `hi` is the correctly rounded double result, `lo` is
// the rounding error, and `hi + lo` is the exact real-number result. Holds nothing but the two
// doubles, so an array of them is a flat [hi, lo] pair for the expansion code and the C API.
struct TwoTerm {
  double hi = 0.0;
  double lo = 0.0;
};

// Knuth's Two-Sum: the exact sum of a and b as a nonoverlapping pair. 6 operations, and — unlike
// fast_two_sum — no ordering of the inputs is needed; the caller may pass any a and b.
//
// Inputs: any finite a and b. Returns {hi, lo} with hi == a + b (the rounded sum, exactly what the
// `+` operator yields) and lo the error, so hi + lo == a + b exactly.
// Validity: needs hi finite, i.e. |a + b| must not overflow; if the sum overflows, lo comes out
// NaN. A sum that underflows into the subnormals stays exact, gradual underflow being what makes
// Two-Sum work down to a subnormal result.
inline constexpr TwoTerm two_sum(double a, double b) noexcept {
  const double hi = a + b;
  const double bv = hi - a;
  const double av = hi - bv;
  const double br = b - bv;
  const double ar = a - av;
  return {hi, ar + br};
}

// Dekker's Fast-Two-Sum: Two-Sum in 3 operations, valid only when the caller guarantees
// |a| >= |b|. Use two_sum unless that ordering is already known — a wrong assumption silently
// returns a wrong lo.
//
// Returns {hi, lo} with hi == a + b rounded and lo the exact error. Same validity as two_sum: hi
// must be finite. |a| < |b| is not checked here and yields an lo that is not the rounding error.
inline constexpr TwoTerm fast_two_sum(double a, double b) noexcept {
  const double hi = a + b;
  const double bv = hi - a;
  return {hi, b - bv};
}

// Veltkamp's split of a into two halves of at most 26 significant bits each — hi holds the high
// half of a's significand (rounded) and lo = a - hi the remainder; each fits in 26 bits (lo's sign
// supplies the 53rd bit) — so hi + lo == a exactly and each half's product with any other half is
// exact (26 + 26 <= 53 bits). That is what makes two_product possible.
//
// Input: a, in the range |a| < 2^996, because the splitter multiplication must not overflow.
// Returns {hi, lo} with hi + lo == a exactly and both halves at most 26 significant bits, so the
// pair is nonoverlapping. a == 0 gives {0.0, 0.0}.
// Validity: exact for the normal a with |a| < 2^996 that the tests cover (random exponents to
// 2^200); not verified for subnormal a. Past about 2^997 c overflows and both halves come out NaN;
// 2^996 is the contract, with headroom below that overflow.
inline constexpr TwoTerm split(double a) noexcept {
  constexpr double kSplitFactor = 134217729.0;  // 2^27 + 1, the splitter for 53-bit significands
  const double c = kSplitFactor * a;
  const double big = c - a;
  const double hi = c - big;
  return {hi, a - hi};
}

// Dekker's Two-Product from two Veltkamp splits: the exact product of a and b as a nonoverlapping
// pair, without a fused multiply-add. 17 operations, which is why an FMA build may replace it
// later; here it must stay portable.
//
// Inputs: finite a and b. Returns {hi, lo} with hi == a * b (exactly what `*` yields) and lo the
// rounding error, so hi + lo == a * b exactly.
// Validity: the product must stay in the normal range and each split needs |a| < 2^996 and
// |b| < 2^996. Checked against std::fma over random full-mantissa operands, Two-Product is exact
// for every normal product from 2^-1022 up to just below overflow. Outside that it degrades in two
// distinct ways and neither is a matter of accuracy: once a * b overflows, lo is NaN; once the
// product turns subnormal, the error terms themselves underflow and lo is simply the wrong number
// (measured: every nonzero lo in the 2^-1040 band disagrees with fma). Coordinates are nowhere near
// those bounds, and the predicates reject non-finite input before calling this.
inline constexpr TwoTerm two_product(double a, double b) noexcept {
  const double hi = a * b;
  const TwoTerm sa = split(a);
  const TwoTerm sb = split(b);
  const double err1 = hi - sa.hi * sb.hi;
  const double err2 = err1 - sa.lo * sb.hi;
  const double err3 = err2 - sa.hi * sb.lo;
  return {hi, sa.lo * sb.lo - err3};
}

}  // namespace cad::math
