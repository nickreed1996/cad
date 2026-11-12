// polygon_holes_test.cpp — acceptance tests for T-100: check_holes in cad/math/polygon_holes.hpp.
//
// - valid layouts: no holes, one, several, a concave outer polygon with a hole in each arm, a concave
//   hole, holes of either orientation, a hole vertex one ulp inside the outer boundary;
// - each error: a hole that crosses, touches or shares an edge with the outer boundary; a hole outside
//   it (beside it, in a notch, around it); two holes that cross, touch, share an edge or are equal; a
//   hole inside another, both ways round, with the indices reported;
// - the fixed order: every hole against the outer polygon first, then pairs (g, h) with g < h in the
//   order g = 0.., h = g+1..; in a pair, meeting before nesting, h in g before g in h;
// - random axis-aligned rectangles with integer corners compared with an interval model;
// - a hole vertex within a few ulps of a slanted outer edge: an error exactly when the exact
//   orientation says it is on or beyond the edge.
#include "cad/math/polygon_holes.hpp"
#include "cad_test.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "cad/math/predicates.hpp"

namespace cm = cad::math;
using cm::HolesError;
using cm::Point2;
using Poly = std::vector<Point2>;

namespace {

// Axis-aligned rectangle [x0, x1] x [y0, y1], anticlockwise from the lower-left corner.
Poly rect(double x0, double y0, double x1, double y1) { return {{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}}; }

Poly reversed(Poly p) {
  std::reverse(p.begin(), p.end());
  return p;
}

bool is(const cm::HolesCheck& c, HolesError e, std::size_t hole, std::size_t other) {
  return c.error == e && c.hole == hole && c.other == other;
}

const Poly kOuter = rect(0.0, 0.0, 10.0, 10.0);

// An L: the square [0, 10]^2 without its upper-right quarter [5, 10] x [5, 10].
const Poly kEll{{0, 0}, {10, 0}, {10, 5}, {5, 5}, {5, 10}, {0, 10}};

std::uint64_t rng_state = 0x4013E5ULL;
std::int64_t irand(std::int64_t lo, std::int64_t hi) {
  rng_state = rng_state * 6364136223846793005ULL + 1442695040888963407ULL;
  return lo + static_cast<std::int64_t>((rng_state >> 33) % static_cast<std::uint64_t>(hi - lo + 1));
}

struct IRect {
  std::int64_t x0, y0, x1, y1;
};
bool strictly_in(const IRect& a, const IRect& b) { return a.x0 > b.x0 && a.x1 < b.x1 && a.y0 > b.y0 && a.y1 < b.y1; }
bool disjoint(const IRect& a, const IRect& b) { return a.x1 < b.x0 || b.x1 < a.x0 || a.y1 < b.y0 || b.y1 < a.y0; }
bool meet(const IRect& a, const IRect& b) { return !(strictly_in(a, b) || strictly_in(b, a) || disjoint(a, b)); }

// The rule of check_holes, written for rectangles with interval arithmetic.
cm::HolesCheck model(const IRect& outer, const std::vector<IRect>& holes) {
  for (std::size_t h = 0; h < holes.size(); ++h) {
    if (meet(holes[h], outer)) return {HolesError::hole_meets_outer, h, 0};
    if (!strictly_in(holes[h], outer)) return {HolesError::hole_outside, h, 0};
  }
  for (std::size_t g = 0; g < holes.size(); ++g)
    for (std::size_t h = g + 1; h < holes.size(); ++h) {
      if (meet(holes[g], holes[h])) return {HolesError::holes_meet, g, h};
      if (strictly_in(holes[h], holes[g])) return {HolesError::hole_in_hole, h, g};
      if (strictly_in(holes[g], holes[h])) return {HolesError::hole_in_hole, g, h};
    }
  return {};
}

// The corners of r as a polygon: a random starting corner and a random direction.
Poly shuffled_poly(const IRect& r) {
  Poly p = rect(static_cast<double>(r.x0), static_cast<double>(r.y0), static_cast<double>(r.x1),
                static_cast<double>(r.y1));
  std::rotate(p.begin(), p.begin() + irand(0, 3), p.end());
  if (irand(0, 1) == 1) p = reversed(p);
  return p;
}

}  // namespace

CAD_TEST(valid_layouts) {
  CAD_CHECK(is(cm::check_holes(kOuter, {}), HolesError::none, 0, 0));
  CAD_CHECK(is(cm::check_holes(kOuter, {rect(2, 2, 4, 4)}), HolesError::none, 0, 0));
  CAD_CHECK(is(cm::check_holes(kOuter, {rect(1, 1, 3, 3), reversed(rect(6, 1, 9, 4)), rect(1, 6, 9, 9)}),
               HolesError::none, 0, 0));
  CAD_CHECK(is(cm::check_holes(reversed(kOuter), {rect(2, 2, 4, 4), rect(5, 5, 6, 6)}), HolesError::none, 0, 0));
  // A hole in each arm of the L, and one in its corner square.
  CAD_CHECK(is(cm::check_holes(kEll, {rect(7, 1, 9, 4), rect(1, 7, 4, 9), rect(1, 1, 4, 4)}), HolesError::none,
               0, 0));
  // A concave hole (a U) with another hole between its arms: not inside it.
  const Poly u{{2, 2}, {8, 2}, {8, 8}, {6, 8}, {6, 4}, {4, 4}, {4, 8}, {2, 8}};
  CAD_CHECK(is(cm::check_holes(kOuter, {u, rect(4.5, 5, 5.5, 9)}), HolesError::none, 0, 0));
  CAD_CHECK(is(cm::check_holes(kOuter, {rect(4.5, 5, 5.5, 9), reversed(u)}), HolesError::none, 0, 0));
  // A vertex one ulp inside the outer boundary, and two holes one ulp apart.
  const double in = std::nextafter(0.0, 1.0);
  CAD_CHECK(is(cm::check_holes(kOuter, {Poly{{in, 5}, {3, 4}, {3, 6}}}), HolesError::none, 0, 0));
  CAD_CHECK(is(cm::check_holes(kOuter, {rect(2, 2, 4, 4), rect(std::nextafter(4.0, 5.0), 2, 6, 4)}),
               HolesError::none, 0, 0));
}

CAD_TEST(hole_meets_outer) {
  const Poly crossing = rect(8, 4, 12, 6);           // crosses the right edge
  const Poly touching{{0, 5}, {3, 4}, {3, 6}};       // a vertex on the left edge
  const Poly sharing = rect(0, 2, 3, 4);             // a piece of the left edge
  const Poly corner{{0, 0}, {3, 1}, {1, 3}};         // a vertex at an outer vertex
  for (const Poly& bad : {crossing, touching, sharing, corner, kOuter, reversed(kOuter)}) {
    CAD_CHECK(is(cm::check_holes(kOuter, {bad}), HolesError::hole_meets_outer, 0, 0));
    CAD_CHECK(is(cm::check_holes(kOuter, {rect(1, 7, 2, 8), reversed(bad)}), HolesError::hole_meets_outer, 1, 0));
  }
  // The L's inner corner (5, 5) touched by a hole vertex; a hole across the notch.
  CAD_CHECK(is(cm::check_holes(kEll, {Poly{{5, 5}, {3, 4}, {4, 3}}}), HolesError::hole_meets_outer, 0, 0));
  CAD_CHECK(is(cm::check_holes(kEll, {rect(4, 4, 6, 6)}), HolesError::hole_meets_outer, 0, 0));
}

CAD_TEST(hole_outside) {
  for (const Poly& bad : {rect(20, 20, 22, 22), rect(-5, -5, 15, 15), reversed(rect(-5, -5, 15, 15))}) {
    CAD_CHECK(is(cm::check_holes(kOuter, {bad}), HolesError::hole_outside, 0, 0));
    CAD_CHECK(is(cm::check_holes(kOuter, {rect(1, 1, 2, 2), rect(3, 3, 4, 4), bad}), HolesError::hole_outside, 2, 0));
  }
  // In the notch of the L: inside its bounding square, outside the L.
  CAD_CHECK(is(cm::check_holes(kEll, {rect(1, 1, 2, 2), rect(6, 6, 9, 9)}), HolesError::hole_outside, 1, 0));
}

CAD_TEST(holes_meet) {
  const Poly a = rect(2, 2, 5, 5);
  const Poly at_vertex = rect(5, 5, 7, 7);
  const Poly sharing = rect(5, 3, 7, 4);
  const Poly crossing = rect(4, 4, 7, 7);
  const Poly vertex_on_edge{{5, 3.5}, {7, 2}, {7, 5}};
  for (const Poly& b : {at_vertex, sharing, crossing, vertex_on_edge, a, reversed(a)}) {
    CAD_CHECK(is(cm::check_holes(kOuter, {a, b}), HolesError::holes_meet, 0, 1));
    CAD_CHECK(is(cm::check_holes(kOuter, {rect(8, 8, 9, 9), reversed(b), a}), HolesError::holes_meet, 1, 2));
  }
}

CAD_TEST(hole_in_hole) {
  const Poly big = rect(1, 1, 9, 9);
  const Poly small = rect(3, 3, 5, 5);
  CAD_CHECK(is(cm::check_holes(kOuter, {big, small}), HolesError::hole_in_hole, 1, 0));
  CAD_CHECK(is(cm::check_holes(kOuter, {small, big}), HolesError::hole_in_hole, 0, 1));
  CAD_CHECK(is(cm::check_holes(kOuter, {reversed(small), rect(6, 6, 7, 7), reversed(big)}), HolesError::hole_in_hole,
               0, 2));
  // Inside a concave hole's hull but not inside the hole is fine (valid_layouts); inside its arm is not.
  const Poly u{{1, 1}, {9, 1}, {9, 9}, {6, 9}, {6, 4}, {4, 4}, {4, 9}, {1, 9}};
  CAD_CHECK(is(cm::check_holes(kOuter, {rect(7, 5, 8, 8), u}), HolesError::hole_in_hole, 0, 1));
}

CAD_TEST(fixed_order) {
  // All holes against the outer polygon before any pair: hole 2 crosses the outer edge, holes 0 and 1
  // are nested and holes 0 and 2 would meet.
  CAD_CHECK(is(cm::check_holes(kOuter, {rect(1, 1, 9, 9), rect(3, 3, 4, 4), rect(8, 8, 11, 11)}),
               HolesError::hole_meets_outer, 2, 0));
  // Both outer checks of a hole before the next hole: hole 0 is outside, hole 1 crosses the outer edge:
  // hole 0 is reported.
  CAD_CHECK(is(cm::check_holes(kOuter, {rect(20, 20, 21, 21), rect(9, 9, 11, 11)}), HolesError::hole_outside, 0, 0));
  // Pairs in the order g = 0.., h = g+1..: (0, 3) comes before (1, 2).
  const std::vector<Poly> four{rect(1, 1, 3, 3), rect(5, 5, 9, 9), rect(6, 6, 7, 7), rect(3, 1, 4, 2)};
  CAD_CHECK(is(cm::check_holes(kOuter, four), HolesError::holes_meet, 0, 3));
  // In a pair, meeting before nesting: the holes cross and hole 1's first vertex (4, 4) is inside hole 0.
  CAD_CHECK(is(cm::check_holes(kOuter, {rect(2, 2, 5, 5), rect(4, 4, 7, 7)}), HolesError::holes_meet, 0, 1));
  // A nested pair reports the inner hole first, whichever index it has.
  CAD_CHECK(is(cm::check_holes(kOuter, {rect(1, 1, 6, 6), rect(2, 2, 3, 3), rect(7, 7, 9, 9)}),
               HolesError::hole_in_hole, 1, 0));
  CAD_CHECK(is(cm::check_holes(kOuter, {rect(2, 2, 3, 3), rect(1, 1, 6, 6), rect(7, 7, 9, 9)}),
               HolesError::hole_in_hole, 0, 1));
}

CAD_TEST(random_rectangles_match_model) {
  const IRect outer{0, 0, 40, 30};
  int counts[5] = {0, 0, 0, 0, 0};
  for (int trial = 0; trial < 3000; ++trial) {
    const std::size_t n = static_cast<std::size_t>(irand(0, 5));
    std::vector<IRect> holes;
    std::vector<Poly> polys;
    for (std::size_t k = 0; k < n; ++k) {
      // Mostly small holes inside the outer rectangle; some outside it, some big enough to hold others,
      // some anywhere (often across the outer boundary).
      IRect r{};
      const std::int64_t mode = irand(0, 9);
      if (mode == 0) {
        r.x0 = irand(45, 55);
        r.y0 = irand(-10, 35);
        r.x1 = r.x0 + irand(1, 6);
        r.y1 = r.y0 + irand(1, 6);
      } else if (mode == 1) {
        r.x0 = irand(1, 10);
        r.y0 = irand(1, 5);
        r.x1 = r.x0 + irand(15, 28);
        r.y1 = r.y0 + irand(15, 24);
      } else if (mode == 2) {
        r.x0 = irand(-2, 40);
        r.y0 = irand(-2, 30);
        r.x1 = r.x0 + irand(1, 6);
        r.y1 = r.y0 + irand(1, 6);
      } else {
        r.x0 = irand(1, 33);
        r.y0 = irand(1, 23);
        r.x1 = r.x0 + irand(1, 6);
        r.y1 = r.y0 + irand(1, 6);
      }
      holes.push_back(r);
      polys.push_back(shuffled_poly(r));
    }
    const cm::HolesCheck want = model(outer, holes);
    const cm::HolesCheck got = cm::check_holes(shuffled_poly(outer), polys);
    CAD_CHECK(is(got, want.error, want.hole, want.other));
    ++counts[static_cast<int>(want.error)];
  }
  for (int c : counts) CAD_CHECK(c >= 100);
}

CAD_TEST(near_a_slanted_edge) {
  // Outer triangle with an edge a -> b whose points are not exactly representable; the hole is a
  // triangle with one vertex r within a few ulps of that edge and two vertices well inside. r on the
  // edge or beyond it makes the hole meet the outer boundary; r inside by an ulp is fine.
  const Point2 a{0.1, 0.1};
  const Point2 b{0.7, 0.3};
  const Poly tri{a, b, {0.2, 0.9}};
  int on = 0;
  int ok = 0;
  int bad = 0;
  for (int k = 20; k <= 140; ++k) {
    const double t = static_cast<double>(k) / 200.0;
    const Point2 q{a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t};
    for (int s = -2; s <= 2; ++s) {
      Point2 r = q;
      for (int i = 0; i < (s < 0 ? -s : s); ++i) r.y = std::nextafter(r.y, s < 0 ? -1.0 : 1.0);
      const Poly hole{r, {r.x + 0.01, r.y + 0.1}, {r.x - 0.01, r.y + 0.1}};
      const int o = cm::orient2d_exact(a, b, r);
      const cm::HolesCheck c = cm::check_holes(tri, {hole});
      if (o > 0) {
        CAD_CHECK(is(c, HolesError::none, 0, 0));
        ++ok;
      } else {
        CAD_CHECK(is(c, HolesError::hole_meets_outer, 0, 0));
        ++(o == 0 ? on : bad);
      }
    }
  }
  CAD_CHECK(on >= 1 && ok >= 100 && bad >= 100);
}
