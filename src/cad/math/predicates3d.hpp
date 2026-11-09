// predicates3d.hpp — exact robust 3D orientation: `orient3d`, which side of the plane through three
// points a fourth point is on.
//
// What orientation means. Given three solid points a, b, c and a point d, `orient3d` answers one
// question: is d below the plane through a, b, c, above it, or exactly in it? "Below" means a, b, c
// appear counter-clockwise when seen from above, so with a = (0,0,0), b = (1,0,0), c = (0,1,0) —
// counter-clockwise in the z = 0 plane as seen from +z — the point d = (0,0,-1) gives +1. The answer
// is the sign of the determinant
//   det = | a.x-d.x  a.y-d.y  a.z-d.z |
//         | b.x-d.x  b.y-d.y  b.z-d.z |
//         | c.x-d.x  c.y-d.y  c.z-d.z |
// with +1 for d below that plane, -1 for above and 0 for coplanar, including the cases where points
// coincide. It is the 3D counterpart of `orient2d` in "cad/math/predicates.hpp" and is built the same
// way; the two agree with Shewchuk's predicates.c, where a positive volume() returns 1.0.
//
// Why exactness matters (docs/decisions/D-003 item 3). This sign decides topology: which side of a
// face a point is on, whether an edge crosses a face, which way a tetrahedral cell is wound. Computed
// in rounded doubles it is wrong whenever the four points come near coplanarity and the determinant is
// dwarfed by the products that make it up, and then the same configuration gets two different
// topologies depending on rounding. So it is computed exactly, with the expansion arithmetic of
// "cad/math/expansion.hpp" built from the error-free transformations of "cad/math/eft.hpp".
//
// Filter, then exact. The exact path is much more expensive than a rounded determinant, so `orient3d`
// first evaluates det in plain doubles and compares it against Shewchuk's a priori bound
// kO3dErrBoundA times the sum of the magnitudes of the products that make it up. A det larger than
// that bound cannot have had its sign changed by rounding, so the common non-degenerate case returns
// after a few rounded operations. Only a det that close to zero — genuinely near-coplanar input —
// reaches `orient3d_exact`. The two functions return the same sign for every input; the filter only
// decides how long that takes.
//
// Why the exact path expands in the original coordinates. The differences a.x - d.x and so on are
// deliberately never formed. A difference of two nearby large coordinates rounds, and that rounding
// alone can change det's sign. Instead the 3x3 determinant above is written as the 4x4 determinant
// with rows (a, 1), (b, 1), (c, 1), (d, 1) — subtracting row d from the other three changes nothing —
// and that is expanded along the column of ones:
//   det = det3(a, b, c) - det3(a, b, d) + det3(a, c, d) - det3(b, c, d),
// where, for rows p, q, r,
//   det3(p, q, r) = p.x*q.y*r.z - p.x*q.z*r.y - p.y*q.x*r.z + p.y*q.z*r.x + p.z*q.x*r.y
// - p.z*q.y*r.x.
// That is 24 signed triple products of original coordinates, every one of them exact as a two-term
// product before the third factor is scaled in, and no subtraction happens until the components are
// summed.
//
// Reference: J. R. Shewchuk, "Adaptive Precision Floating-Point Arithmetic and Fast Robust Geometric
// Predicates", Discrete & Computational Geometry 18 (1997), 1-41; and his public-domain
// predicates.c (`orient3dexact`, `orient3dfast`, `o3derrboundA`). The 24-term expansion, the order
// the terms are summed in, and the filter's expressions and their order are fixed here and may not be
// reassociated (docs/decisions/D-004). Sums of three are evaluated left to right as written, which is
// what the C++ operators already do.
//
// Key rules
// - Valid input range: finite coordinates whose products of three neither overflow nor underflow,
//   roughly |x| between 2^-300 and 2^300, or exactly 0. Outside that `two_product` stops being exact,
//   which is its documented edge case; NaN and infinity are not handled and give a meaningless sign.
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
#include "cad/math/point3.hpp"
#include "cad/math/predicates.hpp"

namespace cad::math {

// Shewchuk's o3derrboundA: the a priori bound for `orient3d`'s filter. If
// |det| > kO3dErrBoundA * permanent, where permanent is the sum of the magnitudes of the six products
// the filter weights by the third coordinate difference, the rounded det has the same sign as the
// exact det. It is a few ulps, so the filter passes all but the most nearly coplanar input.
inline constexpr double kO3dErrBoundA = (7.0 + 56.0 * kEps) * kEps;

// Sign of det = det3(a, b, c) - det3(a, b, d) + det3(a, c, d) - det3(b, c, d), computed exactly.
// In: a, b, c, d, four points with finite coordinates in the range stated in the file header.
// Out: +1 if d is below the plane through a, b, c (a, b, c counter-clockwise seen from above), -1 if
// above, 0 if the four are coplanar, including repeated points. With a = (0,0,0), b = (1,0,0),
// c = (0,1,0) the point (0,0,-1) gives +1.
// How: the 24 signed triple products of the expansion above, in the order the four det3 calls and
// their six terms are listed in the file header. Each product u*v*w starts from two_product(u, v),
// turned into the expansion {lo, hi} — or {hi} when lo is zero, which includes a zero product giving
// {0.0} — and scaled exactly by w with scale_expansion (at most 4 components). A subtracted term has
// every component negated, which is exact and keeps the expansion valid. The 24 are summed with
// expansion_sum, whose output is itself an exact expansion; the first is copied rather than merged.
// An expansion's components are nonzero and strictly increasing in magnitude, so the sign of the sum
// is the sign of its last, largest component; a sum that cancels completely is the single component
// 0.0 and gives 0.
// Buffers: the running sum needs at most 24 * 4 = 96 components, because each term contributes at
// most 4 (the documented bound for scale_expansion on a 2-component input) and expansion_sum never
// writes more than its two inputs together. 96 slots also satisfy expansion_sum's requirement that
// the output buffer hold sum + term components. The merge output must not overlap the sum, so the
// output is copied back after each merge.
// Edge cases: three repeated or collinear points give 0 for every d, as does any coplanar quadruple,
// however large the coordinates. Not a total predicate for NaN or infinite coordinates, which are
// outside its contract.
inline int orient3d_exact(Point3 a, Point3 b, Point3 c, Point3 d) noexcept {
  // Worst-case component count: the 24 terms at 4 components each.
  constexpr std::size_t kMaxComponents = 96;
  std::array<double, kMaxComponents> acc{};   // running sum, n components of it
  std::array<double, kMaxComponents> rest{};  // merge output; must not overlap acc
  std::size_t n = 0;

  // Merges one signed triple product sgn * (u * v * w) into acc.
  // The two-factor part is built smallest-component-first, so a nonzero lo leads and a zero lo is
  // dropped rather than written as a zero component, which an expansion must not contain.
  const auto add_triple = [&](double u, double v, double w, bool subtract) {
    const TwoTerm uv = two_product(u, v);
    const double lo = uv.lo;
    const double hi = uv.hi;
    std::array<double, 2> pair{hi, 0.0};
    std::size_t m = 1;
    if (lo < 0.0 || lo > 0.0) {
      pair = {lo, hi};
      m = 2;
    }
    std::array<double, 4> term{};
    const std::size_t t = scale_expansion(std::span<const double>(pair.data(), m), w,
                                          std::span<double>(term.data(), term.size()));
    if (subtract) {
      // Negation is exact and leaves the components nonzero and ordered, so the result is a valid
      // expansion of -(u * v * w).
      for (std::size_t i = 0; i < t; ++i) {
        term[i] = -term[i];
      }
    }
    if (n == 0) {
      // First term: nothing to merge with, so it is already the sum.
      for (std::size_t i = 0; i < t; ++i) {
        acc[i] = term[i];
      }
      n = t;
      return;
    }
    const std::size_t merged =
        expansion_sum(std::span<const double>(acc.data(), n), std::span<const double>(term.data(), t),
                      std::span<double>(rest.data(), kMaxComponents));
    for (std::size_t i = 0; i < merged; ++i) {
      acc[i] = rest[i];
    }
    n = merged;
  };

  // Adds sgn * det3(p, q, r) to the sum: the six triple products of one det3, in the fixed order of
  // the expansion in the file header.
  const auto add_det3 = [&](Point3 p, Point3 q, Point3 r, bool subtract) {
    add_triple(p.x, q.y, r.z, subtract);
    add_triple(p.x, q.z, r.y, !subtract);
    add_triple(p.y, q.x, r.z, !subtract);
    add_triple(p.y, q.z, r.x, subtract);
    add_triple(p.z, q.x, r.y, subtract);
    add_triple(p.z, q.y, r.x, !subtract);
  };

  // The four det3 calls, in the order and with the signs of the expansion.
  add_det3(a, b, c, false);
  add_det3(a, b, d, true);
  add_det3(a, c, d, false);
  add_det3(b, c, d, true);

  const double largest = acc[n - 1];
  if (largest > 0.0) {
    return 1;
  }
  if (largest < 0.0) {
    return -1;
  }
  return 0;
}

// Same sign as `orient3d_exact`, decided without expansion arithmetic whenever the rounded determinant
// is far enough from zero that rounding cannot have flipped it.
// In: a, b, c, d, as for `orient3d_exact`.
// Out: identical to `orient3d_exact(a, b, c, d)` for every input: +1 below the plane through a, b, c,
// -1 above, 0 coplanar.
// How: the differences and the determinant in plain doubles, then Shewchuk's filter. det is compared
// against kO3dErrBoundA * permanent, where permanent is the sum of the magnitudes of the six products
// of two differences, each weighted by the magnitude of the third coordinate difference. det above the
// bound gives +1, det below -bound gives -1; anything nearer zero is too close to decide from rounded
// arithmetic and goes to `orient3d_exact`. The bound compares against those magnitudes, so it stays
// valid when the coordinates are large and nearly equal, where the rounded det is worthless.
// Edge cases: the differences here do round, which is why the result is trusted only outside the
// bound; a det that underflows or a coordinate product that overflows falls through to the exact
// path, whose contract the input then has to satisfy.
inline int orient3d(Point3 a, Point3 b, Point3 c, Point3 d) noexcept {
  const double adx = a.x - d.x, bdx = b.x - d.x, cdx = c.x - d.x;
  const double ady = a.y - d.y, bdy = b.y - d.y, cdy = c.y - d.y;
  const double adz = a.z - d.z, bdz = b.z - d.z, cdz = c.z - d.z;
  const double bdxcdy = bdx * cdy, cdxbdy = cdx * bdy;
  const double cdxady = cdx * ady, adxcdy = adx * cdy;
  const double adxbdy = adx * bdy, bdxady = bdx * ady;
  const double det = adz * (bdxcdy - cdxbdy) + bdz * (cdxady - adxcdy) + cdz * (adxbdy - bdxady);
  const double permanent = (std::fabs(bdxcdy) + std::fabs(cdxbdy)) * std::fabs(adz)
                         + (std::fabs(cdxady) + std::fabs(adxcdy)) * std::fabs(bdz)
                         + (std::fabs(adxbdy) + std::fabs(bdxady)) * std::fabs(cdz);
  const double errbound = kO3dErrBoundA * permanent;
  if (det > errbound) {
    return 1;
  }
  if (-det > errbound) {
    return -1;
  }
  return orient3d_exact(a, b, c, d);
}

}  // namespace cad::math
