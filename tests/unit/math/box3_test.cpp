// box3_test.cpp — acceptance tests for T-051: Box3 in cad/math/box3.hpp.
//
// Every operation is exact, so everything is checked exactly.
// - the empty box: default, is_empty, identity for expanded and merged, contains / overlaps nothing;
// - building from points, merging, padding;
// - closed-box semantics: touching boxes overlap, points on a face are contained;
// - NaN coordinates;
// - random points: the box of a set contains every point and is the tightest such box; merged boxes
//   equal the box of the union; overlaps agrees with a brute-force check.
#include "cad/math/box3.hpp"
#include "cad_test.hpp"

#include <cstdint>
#include <limits>
#include <vector>

using cad::math::Box3;
using cad::math::Point3;
using cad::math::Vec3;
namespace m = cad::math;

namespace {

struct Lcg {
  std::uint64_t s;
  double uniform() {  // in [-1, 1)
    s = s * 6364136223846793005ULL + 1442695040888963407ULL;
    return static_cast<double>(s >> 11) * 0x1.0p-52 - 1.0;
  }
};

constexpr double kInf = std::numeric_limits<double>::infinity();

bool same(const Box3& a, const Box3& b) {
  return !(a.lo.x < b.lo.x) && !(a.lo.x > b.lo.x) && !(a.lo.y < b.lo.y) && !(a.lo.y > b.lo.y) &&
         !(a.lo.z < b.lo.z) && !(a.lo.z > b.lo.z) && !(a.hi.x < b.hi.x) && !(a.hi.x > b.hi.x) &&
         !(a.hi.y < b.hi.y) && !(a.hi.y > b.hi.y) && !(a.hi.z < b.hi.z) && !(a.hi.z > b.hi.z);
}

Box3 box(double x0, double y0, double z0, double x1, double y1, double z1) {
  return Box3{Point3{x0, y0, z0}, Point3{x1, y1, z1}};
}

}  // namespace

// Compile-time use.
static_assert(m::is_empty(Box3{}));
static_assert(m::is_empty(m::empty_box()));
static_assert(!m::is_empty(m::point_box(Point3{1, 2, 3})));
static_assert(m::contains(m::expanded(m::point_box(Point3{0, 0, 0}), Point3{1, 1, 1}), Point3{0.5, 0.5, 0.5}));
static_assert(noexcept(m::padded(Box3{}, 1.0)));

CAD_TEST(the_empty_box) {
  const Box3 e;
  CAD_CHECK_EXACT(e.lo.x, kInf);
  CAD_CHECK_EXACT(e.lo.z, kInf);
  CAD_CHECK_EXACT(e.hi.y, -kInf);
  CAD_CHECK(m::is_empty(e));
  const Box3 b = box(0, 0, 0, 1, 2, 3);
  CAD_CHECK(same(m::merged(e, b), b));
  CAD_CHECK(same(m::merged(b, e), b));
  CAD_CHECK(m::is_empty(m::merged(e, e)));
  CAD_CHECK(same(m::expanded(e, Point3{4, 5, 6}), m::point_box(Point3{4, 5, 6})));
  CAD_CHECK(!m::contains(e, Point3{0, 0, 0}));
  CAD_CHECK(!m::overlaps(e, b));
  CAD_CHECK(!m::overlaps(b, e));
  CAD_CHECK(!m::overlaps(e, e));
  CAD_CHECK(m::contains(b, e));   // the empty set is inside every box
  CAD_CHECK(!m::contains(e, b));
  CAD_CHECK(m::contains(e, e));
  CAD_CHECK(m::is_empty(m::padded(e, 1.0)));
  // Empty on one axis only is empty.
  CAD_CHECK(m::is_empty(box(0, 0, 1, 1, 1, 0)));
  CAD_CHECK(!m::is_empty(box(0, 0, 0, 0, 0, 0)));  // a single point
  // Any empty box (not only the infinite one) is inside every box and stays empty when padded.
  CAD_CHECK(m::contains(b, box(5, 5, 5, 4, 4, 4)));
  CAD_CHECK(m::is_empty(m::padded(box(0, 0, 1, 1, 1, 0), 1.0)));
}

CAD_TEST(build_merge_pad) {
  Box3 b;
  b = m::expanded(b, Point3{1, -2, 3});
  b = m::expanded(b, Point3{-4, 5, 0});
  b = m::expanded(b, Point3{0, 0, 7});
  CAD_CHECK(same(b, box(-4, -2, 0, 1, 5, 7)));
  CAD_CHECK(same(m::merged(box(0, 0, 0, 1, 1, 1), box(2, -1, 0.5, 3, 0.5, 4)), box(0, -1, 0, 3, 1, 4)));
  CAD_CHECK(same(m::padded(box(0, 0, 0, 1, 2, 3), 0.5), box(-0.5, -0.5, -0.5, 1.5, 2.5, 3.5)));
  CAD_CHECK(same(m::padded(box(0, 0, 0, 1, 2, 3), 0.0), box(0, 0, 0, 1, 2, 3)));
  const Point3 c = m::center(box(-4, -2, 0, 1, 5, 7));
  CAD_CHECK_EXACT(c.x, -1.5);
  CAD_CHECK_EXACT(c.y, 1.5);
  CAD_CHECK_EXACT(c.z, 3.5);
  const Vec3 s = m::size(box(-4, -2, 0, 1, 5, 7));
  CAD_CHECK_EXACT(s.x, 5.0);
  CAD_CHECK_EXACT(s.y, 7.0);
  CAD_CHECK_EXACT(s.z, 7.0);
  // The centre formula lo + (hi - lo) * 0.5 does not overflow where (lo + hi) / 2 would.
  const double big = std::numeric_limits<double>::max();
  const Point3 cb = m::center(box(big / 2, 0, 0, big, 0, 0));
  CAD_CHECK_EXACT(cb.x, big * 0.75);
}

CAD_TEST(closed_boxes) {
  const Box3 a = box(0, 0, 0, 1, 1, 1);
  CAD_CHECK(m::contains(a, Point3{1, 1, 1}));
  CAD_CHECK(m::contains(a, Point3{0, 0.5, 1}));
  CAD_CHECK(!m::contains(a, Point3{1.0000000000000002, 0.5, 0.5}));
  CAD_CHECK(!m::contains(a, Point3{0.5, -1e-300, 0.5}));
  CAD_CHECK(!m::contains(a, Point3{0.5, 0.5, 1.5}));
  CAD_CHECK(!m::contains(a, Point3{0.5, 0.5, -0.5}));
  // Touching on a face, an edge, a corner: overlap.
  CAD_CHECK(m::overlaps(a, box(1, 0, 0, 2, 1, 1)));
  CAD_CHECK(m::overlaps(a, box(1, 1, 0, 2, 2, 1)));
  CAD_CHECK(m::overlaps(a, box(1, 1, 1, 2, 2, 2)));
  // Apart on any one axis: no overlap.
  CAD_CHECK(!m::overlaps(a, box(1.5, 0, 0, 2, 1, 1)));
  CAD_CHECK(!m::overlaps(a, box(0, 0, -3, 1, 1, -0.5)));
  CAD_CHECK(!m::overlaps(a, box(0, 2, 0, 1, 3, 1)));
  // Containment of boxes, including equal boxes.
  CAD_CHECK(m::contains(a, a));
  CAD_CHECK(m::contains(a, box(0.25, 0, 0.5, 1, 0.5, 0.75)));
  CAD_CHECK(!m::contains(a, box(0.25, 0, 0.5, 1.5, 0.5, 0.75)));
  CAD_CHECK(!m::contains(box(0.25, 0, 0.5, 1, 0.5, 0.75), a));
}

CAD_TEST(nan) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const Box3 a = box(0, 0, 0, 1, 1, 1);
  const Box3 g = m::expanded(a, Point3{nan, 2, nan});
  CAD_CHECK_EXACT(g.lo.x, 0.0);  // exact checks: a NaN bound would compare equal in same()
  CAD_CHECK_EXACT(g.hi.x, 1.0);
  CAD_CHECK_EXACT(g.hi.y, 2.0);
  CAD_CHECK_EXACT(g.lo.z, 0.0);
  CAD_CHECK_EXACT(g.hi.z, 1.0);
  CAD_CHECK(!m::contains(a, Point3{nan, 0.5, 0.5}));
  CAD_CHECK(m::is_empty(box(nan, 0, 0, 1, 1, 1)));
  CAD_CHECK(m::is_empty(box(0, 0, 0, 1, nan, 1)));
  CAD_CHECK(!m::overlaps(a, box(nan, 0, 0, 1, 1, 1)));
}

CAD_TEST(random_sets) {
  Lcg rng{51};
  int bad = 0;
  for (int i = 0; i < 2000; ++i) {
    const int n = 1 + static_cast<int>((rng.uniform() + 1.0) * 10.0);
    std::vector<Point3> pts;
    Box3 b;
    for (int k = 0; k < n; ++k) {
      pts.push_back(Point3{rng.uniform() * 10, rng.uniform() * 10, rng.uniform() * 10});
      b = m::expanded(b, pts.back());
    }
    // Contains every point; each face touches some point (tightest).
    bool tx0 = false, tx1 = false, ty0 = false, ty1 = false, tz0 = false, tz1 = false;
    for (const Point3& p : pts) {
      bad += m::contains(b, p) ? 0 : 1;
      tx0 = tx0 || !(p.x > b.lo.x);
      tx1 = tx1 || !(p.x < b.hi.x);
      ty0 = ty0 || !(p.y > b.lo.y);
      ty1 = ty1 || !(p.y < b.hi.y);
      tz0 = tz0 || !(p.z > b.lo.z);
      tz1 = tz1 || !(p.z < b.hi.z);
    }
    bad += tx0 && tx1 && ty0 && ty1 && tz0 && tz1 ? 0 : 1;
    // Merging the boxes of two halves gives the box of the whole.
    Box3 h1;
    Box3 h2;
    for (int k = 0; k < n; ++k) {
      const std::size_t uk = static_cast<std::size_t>(k);
      if (k % 2 == 0) h1 = m::expanded(h1, pts[uk]);
      else h2 = m::expanded(h2, pts[uk]);
    }
    bad += same(m::merged(h1, h2), b) ? 0 : 1;
    bad += m::contains(b, h1) && m::contains(b, h2) ? 0 : 1;
    // overlaps against a brute-force interval check.
    const Box3 o = m::expanded(m::point_box(Point3{rng.uniform() * 12, rng.uniform() * 12, rng.uniform() * 12}),
                               Point3{rng.uniform() * 12, rng.uniform() * 12, rng.uniform() * 12});
    const bool want = o.lo.x <= b.hi.x && b.lo.x <= o.hi.x && o.lo.y <= b.hi.y && b.lo.y <= o.hi.y &&
                      o.lo.z <= b.hi.z && b.lo.z <= o.hi.z;
    bad += m::overlaps(b, o) == want ? 0 : 1;
    bad += m::overlaps(o, b) == want ? 0 : 1;
  }
  CAD_CHECK(bad == 0);
}
