// segment2_test.cpp — acceptance tests for T-015: exact 2D segment intersection classification in
// cad/math/segment2.hpp.
//
// Hand cases cover each outcome and the degenerate inputs. The random test compares against an
// independent reference that solves p0 + t*(p1 - p0) = q0 + u*(q1 - q0) exactly in int64 rational
// arithmetic on small integer coordinates, where degenerate configurations are frequent.
#include "cad/math/point2.hpp"
#include "cad/math/segment2.hpp"
#include "cad_test.hpp"

#include <algorithm>
#include <cstdint>
#include <cstdio>

using cad::math::Point2;
using cad::math::SegmentIntersection;
namespace m = cad::math;

namespace {

using S = SegmentIntersection;

S classify(double a, double b, double c, double d, double e, double f, double g, double h) {
  return m::classify_segments(Point2{a, b}, Point2{c, d}, Point2{e, f}, Point2{g, h});
}

// --- Independent reference on integer coordinates ---------------------------------------------
struct I2 {
  std::int64_t x, y;
};
std::int64_t cross(I2 a, I2 b) { return a.x * b.y - a.y * b.x; }
std::int64_t dot(I2 a, I2 b) { return a.x * b.x + a.y * b.y; }
I2 sub(I2 a, I2 b) { return {a.x - b.x, a.y - b.y}; }
bool eq(I2 a, I2 b) { return a.x == b.x && a.y == b.y; }

// Is num/den in [0, 1] (closed) or in (0, 1) (open)? den != 0.
bool in_unit(std::int64_t num, std::int64_t den, bool open) {
  if (den < 0) { num = -num; den = -den; }
  return open ? (num > 0 && num < den) : (num >= 0 && num <= den);
}

// Is point x on the closed segment [a, b]?
bool on_segment(I2 a, I2 b, I2 x) {
  if (cross(sub(b, a), sub(x, a)) != 0) return false;
  return std::min(a.x, b.x) <= x.x && x.x <= std::max(a.x, b.x) && std::min(a.y, b.y) <= x.y &&
         x.y <= std::max(a.y, b.y);
}

S reference(I2 p0, I2 p1, I2 q0, I2 q1) {
  const I2 r = sub(p1, p0);
  const I2 s = sub(q1, q0);
  const bool pdeg = eq(p0, p1);
  const bool qdeg = eq(q0, q1);
  if (pdeg && qdeg) return eq(p0, q0) ? S::Touch : S::None;
  if (pdeg) return on_segment(q0, q1, p0) ? S::Touch : S::None;
  if (qdeg) return on_segment(p0, p1, q0) ? S::Touch : S::None;
  const std::int64_t den = cross(r, s);
  const I2 w = sub(q0, p0);
  if (den != 0) {
    const std::int64_t tn = cross(w, s);  // t = tn / den, position along p
    const std::int64_t un = cross(w, r);  // u = un / den, position along q
    if (!in_unit(tn, den, false) || !in_unit(un, den, false)) return S::None;
    return in_unit(tn, den, true) && in_unit(un, den, true) ? S::Proper : S::Touch;
  }
  if (cross(w, r) != 0) return S::None;  // parallel, distinct lines
  // Collinear: positions of q0 and q1 along p, scaled by |r|^2; p spans [0, rr].
  const std::int64_t rr = dot(r, r);
  const std::int64_t a = dot(sub(q0, p0), r);
  const std::int64_t b = dot(sub(q1, p0), r);
  const std::int64_t lo = std::max<std::int64_t>(0, std::min(a, b));
  const std::int64_t hi = std::min(rr, std::max(a, b));
  if (hi < lo) return S::None;
  return hi > lo ? S::Overlap : S::Touch;
}

const char* name(S v) {
  switch (v) {
    case S::None: return "None";
    case S::Proper: return "Proper";
    case S::Touch: return "Touch";
    case S::Overlap: return "Overlap";
  }
  return "?";
}

}  // namespace

CAD_TEST(lex_less_orders_by_x_then_y) {
  CAD_CHECK(m::lex_less(Point2{0, 5}, Point2{1, 0}));
  CAD_CHECK(!m::lex_less(Point2{1, 0}, Point2{0, 5}));
  CAD_CHECK(m::lex_less(Point2{1, 2}, Point2{1, 3}));
  CAD_CHECK(!m::lex_less(Point2{1, 3}, Point2{1, 2}));
  CAD_CHECK(!m::lex_less(Point2{1, 2}, Point2{1, 2}));
  CAD_CHECK(m::lex_less(Point2{-0.5, 9}, Point2{-0.25, -9}));
}

CAD_TEST(proper_crossings) {
  CAD_CHECK(classify(0, 0, 2, 2, 0, 2, 2, 0) == S::Proper);
  CAD_CHECK(classify(0, 0, 4, 0, 1, -1, 2, 3) == S::Proper);
  // Argument order and segment direction do not matter.
  CAD_CHECK(classify(2, 0, 0, 2, 2, 2, 0, 0) == S::Proper);
  CAD_CHECK(classify(1, -1, 2, 3, 0, 0, 4, 0) == S::Proper);
}

CAD_TEST(disjoint_segments) {
  CAD_CHECK(classify(0, 0, 1, 0, 0, 1, 1, 1) == S::None);   // parallel
  CAD_CHECK(classify(0, 0, 1, 1, 3, 0, 2, 1) == S::None);   // lines cross outside both
  CAD_CHECK(classify(0, 0, 1, 0, 2, -1, 2, 1) == S::None);  // q's line crosses p's beyond p1
  CAD_CHECK(classify(0, 0, 1, 0, 0.5, 0.1, 0.5, 1) == S::None);  // q stops short of p
  CAD_CHECK(classify(0, 0, 1, 0, 2, 0, 3, 0) == S::None);   // collinear, gap between
  CAD_CHECK(classify(0, 0, 0, 1, 0, 2, 0, 3) == S::None);   // collinear vertical, gap
  CAD_CHECK(classify(0, 0, 1, 1, 3, 3, 2, 2) == S::None);   // collinear diagonal, reversed q
}

CAD_TEST(touching_segments) {
  CAD_CHECK(classify(0, 0, 1, 0, 1, 0, 2, 5) == S::Touch);     // shared endpoint, not collinear
  CAD_CHECK(classify(0, 0, 2, 0, 1, 0, 1, 3) == S::Touch);     // T: q0 on p's interior
  CAD_CHECK(classify(0, 0, 2, 0, 1, 3, 1, 0) == S::Touch);     // T: q1 on p's interior
  CAD_CHECK(classify(1, 0, 1, 3, 0, 0, 2, 0) == S::Touch);     // T: p0 on q's interior
  CAD_CHECK(classify(1, 3, 1, 0, 0, 0, 2, 0) == S::Touch);     // T: p1 on q's interior
  CAD_CHECK(classify(0, 0, 1, 0, 1, 0, 2, 0) == S::Touch);     // collinear, end to end
  CAD_CHECK(classify(0, 0, 0, 1, 0, 2, 0, 1) == S::Touch);     // collinear vertical, end to end
  CAD_CHECK(classify(0, 0, 1, 1, 1, 1, 0, 0) == S::Overlap);   // same segment reversed
}

CAD_TEST(overlapping_segments) {
  CAD_CHECK(classify(0, 0, 2, 0, 1, 0, 3, 0) == S::Overlap);
  CAD_CHECK(classify(0, 0, 3, 0, 1, 0, 2, 0) == S::Overlap);   // q inside p
  CAD_CHECK(classify(1, 0, 2, 0, 3, 0, 0, 0) == S::Overlap);   // p inside reversed q
  CAD_CHECK(classify(0, 0, 0, 2, 0, 3, 0, 1) == S::Overlap);   // vertical
  CAD_CHECK(classify(0, 0, 2, 2, 3, 3, 1, 1) == S::Overlap);   // diagonal
  CAD_CHECK(classify(0, 0, 2, 0, 0, 0, 2, 0) == S::Overlap);   // identical
}

CAD_TEST(degenerate_segments) {
  CAD_CHECK(classify(1, 1, 1, 1, 1, 1, 1, 1) == S::Touch);     // same point twice
  CAD_CHECK(classify(1, 1, 1, 1, 2, 1, 2, 1) == S::None);      // two different points
  CAD_CHECK(classify(1, 0, 1, 0, 0, 0, 2, 0) == S::Touch);     // point inside q
  CAD_CHECK(classify(0, 0, 2, 0, 2, 0, 2, 0) == S::Touch);     // q is a point at p's end
  CAD_CHECK(classify(3, 0, 3, 0, 0, 0, 2, 0) == S::None);      // on q's line, beyond it
  CAD_CHECK(classify(1, 1, 1, 1, 0, 0, 2, 0) == S::None);      // off q's line
  CAD_CHECK(classify(0, 0, 2, 0, 1, 1, 1, 1) == S::None);      // off p's line
}

CAD_TEST(exact_near_collinear_cases) {
  // q0 is one ulp above the diagonal y = x and q1 one ulp to its right (below it): a real crossing
  // that any tolerance-based test would call a touch or an overlap.
  const double h = 0.5;
  const double ulp = 0x1.0p-53;  // spacing of doubles in [0.5, 1)
  CAD_CHECK(m::classify_segments(Point2{0, 0}, Point2{1, 1}, Point2{h, h + ulp}, Point2{h + ulp, h}) ==
            S::Proper);
  // The same with q0 exactly on the diagonal: a touch at q0.
  CAD_CHECK(m::classify_segments(Point2{0, 0}, Point2{1, 1}, Point2{h, h}, Point2{h + ulp, h}) ==
            S::Touch);
  // Both ends one ulp above the diagonal: no common point.
  CAD_CHECK(m::classify_segments(Point2{0, 0}, Point2{1, 1}, Point2{h, h + ulp},
                                 Point2{h + 2 * ulp, h + 3 * ulp}) == S::None);
  // Collinear points on y = 3x / 7 with large coordinates.
  const double big = 0x1.0p40;
  CAD_CHECK(m::classify_segments(Point2{0, 0}, Point2{7 * big, 3 * big}, Point2{14 * big, 6 * big},
                                 Point2{21 * big, 9 * big}) == S::None);
  CAD_CHECK(m::classify_segments(Point2{0, 0}, Point2{14 * big, 6 * big}, Point2{7 * big, 3 * big},
                                 Point2{21 * big, 9 * big}) == S::Overlap);
}

CAD_TEST(matches_exact_reference_on_small_integer_grids) {
  cad_test::Rng rng(0x5e9a2u);
  int mismatches = 0;
  int counts[4] = {0, 0, 0, 0};
  for (int iter = 0; iter < 200000; ++iter) {
    // A 7x7 grid makes shared endpoints, collinear runs and degenerate segments common.
    I2 v[4];
    for (I2& p : v) {
      p.x = static_cast<std::int64_t>(rng.next_u64() % 7) - 3;
      p.y = static_cast<std::int64_t>(rng.next_u64() % 7) - 3;
    }
    const S want = reference(v[0], v[1], v[2], v[3]);
    const S got = m::classify_segments(
        Point2{static_cast<double>(v[0].x), static_cast<double>(v[0].y)},
        Point2{static_cast<double>(v[1].x), static_cast<double>(v[1].y)},
        Point2{static_cast<double>(v[2].x), static_cast<double>(v[2].y)},
        Point2{static_cast<double>(v[3].x), static_cast<double>(v[3].y)});
    ++counts[static_cast<int>(want)];
    if (got != want) {
      if (mismatches < 5) {
        std::printf("mismatch: p (%lld,%lld)-(%lld,%lld) q (%lld,%lld)-(%lld,%lld): want %s got %s\n",
                       static_cast<long long>(v[0].x), static_cast<long long>(v[0].y),
                       static_cast<long long>(v[1].x), static_cast<long long>(v[1].y),
                       static_cast<long long>(v[2].x), static_cast<long long>(v[2].y),
                       static_cast<long long>(v[3].x), static_cast<long long>(v[3].y), name(want),
                       name(got));
      }
      ++mismatches;
    }
  }
  CAD_CHECK(mismatches == 0);
  // The grid really does exercise every outcome.
  for (const int c : counts) CAD_CHECK(c > 500);
}
