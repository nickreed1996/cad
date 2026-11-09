// predicates3d_test.cpp — acceptance tests for T-016: exact orient3d in cad/math/predicates3d.hpp.
//
// The reference is the same determinant computed exactly in 128-bit integer arithmetic on integer
// coordinates. Coordinates up to 2^24 make naive double evaluation wrong for nearly coplanar points
// (the differences are exact but the products and their sums are not), while every intermediate of
// the reference stays far inside 128 bits.
#include "cad/math/point3.hpp"
#include "cad/math/predicates3d.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstdint>
#include <limits>

using cad::math::Point3;
namespace m = cad::math;

namespace {

__extension__ typedef __int128 i128;

struct I3 {
  std::int64_t x, y, z;
};

Point3 P(I3 p) {
  return Point3{static_cast<double>(p.x), static_cast<double>(p.y), static_cast<double>(p.z)};
}

// Exact sign of det[a-d; b-d; c-d] in integers.
int exact_sign(I3 a, I3 b, I3 c, I3 d) {
  const i128 adx = a.x - d.x, ady = a.y - d.y, adz = a.z - d.z;
  const i128 bdx = b.x - d.x, bdy = b.y - d.y, bdz = b.z - d.z;
  const i128 cdx = c.x - d.x, cdy = c.y - d.y, cdz = c.z - d.z;
  const i128 det = adx * (bdy * cdz - bdz * cdy) - ady * (bdx * cdz - bdz * cdx) +
                   adz * (bdx * cdy - bdy * cdx);
  return det > 0 ? 1 : (det < 0 ? -1 : 0);
}

// The naive double determinant, to show the test points really defeat it.
int naive_sign(Point3 a, Point3 b, Point3 c, Point3 d) {
  const double adx = a.x - d.x, ady = a.y - d.y, adz = a.z - d.z;
  const double bdx = b.x - d.x, bdy = b.y - d.y, bdz = b.z - d.z;
  const double cdx = c.x - d.x, cdy = c.y - d.y, cdz = c.z - d.z;
  const double det = adx * (bdy * cdz - bdz * cdy) - ady * (bdx * cdz - bdz * cdx) +
                     adz * (bdx * cdy - bdy * cdx);
  return det > 0 ? 1 : (det < 0 ? -1 : 0);
}

std::int64_t rnd(cad_test::Rng& rng, std::int64_t range) {
  return static_cast<std::int64_t>(rng.next_u64() % static_cast<std::uint64_t>(2 * range + 1)) - range;
}

}  // namespace

CAD_TEST(error_bound_constant) {
  CAD_CHECK_EXACT(m::kO3dErrBoundA, (7.0 + 56.0 * 0x1.0p-53) * 0x1.0p-53);
}

CAD_TEST(sign_convention) {
  const Point3 a{0, 0, 0}, b{1, 0, 0}, c{0, 1, 0};
  CAD_CHECK(m::orient3d(a, b, c, Point3{0, 0, -1}) == 1);   // below the ccw triangle: +1
  CAD_CHECK(m::orient3d(a, b, c, Point3{0, 0, 1}) == -1);   // above: -1
  CAD_CHECK(m::orient3d(a, b, c, Point3{5, 7, 0}) == 0);    // in the plane
  CAD_CHECK(m::orient3d_exact(a, b, c, Point3{0, 0, -1}) == 1);
  CAD_CHECK(m::orient3d_exact(a, b, c, Point3{0, 0, 1}) == -1);
  CAD_CHECK(m::orient3d_exact(a, b, c, Point3{5, 7, 0}) == 0);
  // Swapping two of a, b, c flips the sign.
  CAD_CHECK(m::orient3d(b, a, c, Point3{0, 0, -1}) == -1);
  CAD_CHECK(m::orient3d_exact(b, a, c, Point3{0, 0, -1}) == -1);
  // Fractions and negative coordinates.
  CAD_CHECK(m::orient3d_exact(Point3{0.5, -0.25, 3}, Point3{1.5, -0.25, 3}, Point3{0.5, 0.75, 3},
                              Point3{0.1, 0.2, 2.5}) == 1);
}

CAD_TEST(repeated_and_collinear_points_give_zero) {
  const Point3 a{1, 2, 3}, b{4, -5, 6}, c{-7, 8, 9}, d{0.5, 0.25, -2};
  CAD_CHECK(m::orient3d_exact(a, a, c, d) == 0);
  CAD_CHECK(m::orient3d_exact(a, b, b, d) == 0);
  CAD_CHECK(m::orient3d_exact(a, b, c, a) == 0);
  CAD_CHECK(m::orient3d_exact(a, b, c, c) == 0);
  CAD_CHECK(m::orient3d(a, b, c, b) == 0);
  // a, b, c collinear: every d is coplanar with them.
  CAD_CHECK(m::orient3d_exact(Point3{0, 0, 0}, Point3{1, 2, 3}, Point3{2, 4, 6}, d) == 0);
  CAD_CHECK(m::orient3d(Point3{0, 0, 0}, Point3{1, 2, 3}, Point3{2, 4, 6}, d) == 0);
  CAD_CHECK(m::orient3d_exact(Point3{0, 0, 0}, Point3{0, 0, 0}, Point3{0, 0, 0}, Point3{0, 0, 0}) == 0);
}

CAD_TEST(matches_integer_reference_on_random_points) {
  cad_test::Rng rng(0x03d1u);
  int mismatches = 0;
  for (int iter = 0; iter < 20000; ++iter) {
    const std::int64_t range = iter % 2 == 0 ? 4 : (std::int64_t{1} << 20);
    I3 v[4];
    for (I3& p : v) p = {rnd(rng, range), rnd(rng, range), rnd(rng, range)};
    const int want = exact_sign(v[0], v[1], v[2], v[3]);
    if (m::orient3d_exact(P(v[0]), P(v[1]), P(v[2]), P(v[3])) != want) ++mismatches;
    if (m::orient3d(P(v[0]), P(v[1]), P(v[2]), P(v[3])) != want) ++mismatches;
  }
  CAD_CHECK(mismatches == 0);
}

CAD_TEST(nearly_coplanar_points_are_decided_exactly) {
  // Construction: u = b - a, v = c - a with v = k*u + r (r tiny, so a, b, c are nearly collinear and
  // n = u x v is small), and d = a + s*u + t*v + e with e in {-1, 0, 1}^3. Then exactly
  //   det[a-d; b-d; c-d] = det[a-d; u; v] = -(d - a) . n = -(e . n)
  // because n is perpendicular to u and v. e . n fits easily in 128 bits even though the
  // determinant's own terms (about 2^140) do not; and with coordinates near 2^50 the naive double
  // determinant gets many of these signs wrong.
  cad_test::Rng rng(0xc0a1u);
  int mismatches = 0;
  int naive_wrong = 0;
  int counts[3] = {0, 0, 0};
  for (int iter = 0; iter < 20000; ++iter) {
    const std::int64_t big = std::int64_t{1} << 49;
    const I3 a{rnd(rng, big), rnd(rng, big), rnd(rng, big)};
    const std::int64_t span = std::int64_t{1} << 45;
    const I3 u{rnd(rng, span), rnd(rng, span), rnd(rng, span)};
    const std::int64_t k = rnd(rng, 4);
    const I3 v{k * u.x + rnd(rng, 8), k * u.y + rnd(rng, 8), k * u.z + rnd(rng, 8)};
    const std::int64_t s = rnd(rng, 8);
    const std::int64_t t = rnd(rng, 8);
    const I3 e{rnd(rng, 1), rnd(rng, 1), rnd(rng, 1)};
    const I3 b{a.x + u.x, a.y + u.y, a.z + u.z};
    const I3 c{a.x + v.x, a.y + v.y, a.z + v.z};
    const I3 d{a.x + s * u.x + t * v.x + e.x, a.y + s * u.y + t * v.y + e.y,
               a.z + s * u.z + t * v.z + e.z};
    // All coordinates are below 2^53 in magnitude, so they are exact doubles.
    const i128 nx = static_cast<i128>(u.y) * v.z - static_cast<i128>(u.z) * v.y;
    const i128 ny = static_cast<i128>(u.z) * v.x - static_cast<i128>(u.x) * v.z;
    const i128 nz = static_cast<i128>(u.x) * v.y - static_cast<i128>(u.y) * v.x;
    const i128 en = e.x * nx + e.y * ny + e.z * nz;
    const int want = en > 0 ? -1 : (en < 0 ? 1 : 0);
    ++counts[want + 1];
    if (m::orient3d_exact(P(a), P(b), P(c), P(d)) != want) ++mismatches;
    if (m::orient3d(P(a), P(b), P(c), P(d)) != want) ++mismatches;
    // Permuted arguments: an even permutation of a, b, c keeps the sign, an odd one flips it.
    if (m::orient3d(P(b), P(c), P(a), P(d)) != want) ++mismatches;
    if (m::orient3d(P(b), P(a), P(c), P(d)) != -want) ++mismatches;
    if (naive_sign(P(a), P(b), P(c), P(d)) != want) ++naive_wrong;
  }
  CAD_CHECK(mismatches == 0);
  for (const int n : counts) CAD_CHECK(n > 500);
  CAD_CHECK(naive_wrong > 1000);  // the cases are hard enough to matter
}

CAD_TEST(one_dominant_term_in_each_position) {
  // a, b, d share one z and are nearly collinear in xy; c is off that plane by a small integer. Then
  // adz = bdz = 0 and the determinant is the cdz term alone:
  //   det = cdz * ((a.x-d.x)*(b.y-d.y) - (a.y-d.y)*(b.x-d.x)),
  // where the 2D cross product cancels badly (products near 2^94, true value near 2^40). The naive
  // three-factor determinant often gets the sign wrong. Cyclic permutations of (a, b, c) keep the
  // sign and move the off-plane point to each position, so each term of the filter is the only
  // nonzero one in turn. (This does not test the error bound's exact form: a difference of two
  // rounded products can round to 0 but never to the wrong sign, and 0 always reaches the exact
  // path. The bound is checked against the task's formula in review.)
  cad_test::Rng rng(0xb0bdu);
  int mismatches = 0;
  int naive_wrong = 0;
  for (int iter = 0; iter < 20000; ++iter) {
    const std::int64_t z0 = rnd(rng, 1000);
    const std::int64_t span = std::int64_t{1} << 45;
    const I3 a{rnd(rng, span), rnd(rng, span), z0};
    const I3 u{rnd(rng, std::int64_t{1} << 40), rnd(rng, std::int64_t{1} << 40), 0};
    const std::int64_t s = rnd(rng, 128);
    const I3 b{a.x + u.x, a.y + u.y, z0};
    const I3 d{a.x + s * u.x + rnd(rng, 1), a.y + s * u.y + rnd(rng, 1), z0};
    std::int64_t dz = rnd(rng, 1000);
    if (dz == 0) dz = 1;
    const I3 c{rnd(rng, span), rnd(rng, span), z0 + dz};
    const int want = exact_sign(a, b, c, d);
    if (m::orient3d(P(a), P(b), P(c), P(d)) != want) ++mismatches;  // cdz term alone
    if (m::orient3d(P(c), P(a), P(b), P(d)) != want) ++mismatches;  // adz term alone
    if (m::orient3d(P(b), P(c), P(a), P(d)) != want) ++mismatches;  // bdz term alone
    if (naive_sign(P(a), P(b), P(c), P(d)) != want) ++naive_wrong;
  }
  CAD_CHECK(mismatches == 0);
  CAD_CHECK(naive_wrong > 1000);
}

CAD_TEST(large_and_small_magnitudes) {
  // Exactly coplanar points (z = x + y) scaled to large and to small magnitudes, then one nudged.
  for (const double scale : {0x1.0p200, 0x1.0p-200, 0x1.0p40}) {
    const Point3 a{1 * scale, 2 * scale, 3 * scale};
    const Point3 b{5 * scale, -1 * scale, 4 * scale};
    const Point3 c{-3 * scale, 7 * scale, 4 * scale};
    const Point3 on{2 * scale, 2 * scale, 4 * scale};
    CAD_CHECK(m::orient3d_exact(a, b, c, on) == 0);
    CAD_CHECK(m::orient3d(a, b, c, on) == 0);
    // Nudge d one ulp up in z, off the plane. Moving d up in z puts it on the same side as moving the
    // unscaled integer d from z = 4 to z = 5, so that integer case gives the expected sign.
    const Point3 up{on.x, on.y, std::nextafter(on.z, std::numeric_limits<double>::infinity())};
    const int want = exact_sign(I3{1, 2, 3}, I3{5, -1, 4}, I3{-3, 7, 4}, I3{2, 2, 5});
    CAD_CHECK(want != 0);
    CAD_CHECK(m::orient3d_exact(a, b, c, up) == want);
    CAD_CHECK(m::orient3d(a, b, c, up) == want);
  }
}
