// polygon2_test.cpp — acceptance tests for T-076: cad::math::first_self_intersection and is_simple
// in cad/math/polygon2.hpp, the exact test that a closed 2D polygon does not cross or touch itself.
//
// - triangles, convex polygons in both turning directions, a star, an L shape and a polygon with a
//   straight run of three collinear points are simple;
// - a bow tie (proper crossing), a vertex touching a non-adjacent edge, a figure eight through a
//   repeated vertex, and a collinear overlap of non-adjacent edges are not;
// - adjacent edges (including edge n-1 with edge 0) may share their common vertex but not fold back
//   over each other;
// - the reported pair is the first in the order i ascending, then j ascending, with i < j;
// - fewer than three points: std::nullopt; the answer is exact near degeneracy.
#include "cad/math/polygon2.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <numbers>
#include <optional>
#include <vector>

namespace m = cad::math;
using m::Point2;
using Poly = std::vector<Point2>;

namespace {

bool pair_is(const std::optional<m::EdgePair>& r, std::size_t i, std::size_t j) {
  return r.has_value() && r->i == i && r->j == j;
}

// p rotated so that point s comes first (the same polygon, edges renumbered).
Poly rotated(const Poly& p, std::size_t s) {
  Poly r;
  for (std::size_t k = 0; k < p.size(); ++k) r.push_back(p[(s + k) % p.size()]);
  return r;
}

Poly reversed(const Poly& p) { return Poly(p.rbegin(), p.rend()); }

}  // namespace

CAD_TEST(simple_polygons) {
  const Poly tri{{0, 0}, {1, 0}, {0, 1}};
  const Poly sq{{0, 0}, {1, 0}, {1, 1}, {0, 1}};
  const Poly ell{{0, 0}, {2, 0}, {2, 1}, {1, 1}, {1, 2}, {0, 2}};
  const Poly run{{0, 0}, {1, 0}, {2, 0}, {2, 1}, {0, 1}};  // 0, 1, 2 collinear: a straight run
  Poly star;
  for (int k = 0; k < 10; ++k) {
    const double a = std::numbers::pi * k / 5.0, r = k % 2 == 0 ? 3.0 : 1.0;
    star.push_back(Point2{r * std::cos(a), r * std::sin(a)});
  }
  Poly ngon;
  for (int k = 0; k < 40; ++k) {
    const double a = 2.0 * std::numbers::pi * k / 40.0;
    ngon.push_back(Point2{std::cos(a), std::sin(a)});
  }
  for (const Poly& p : {tri, sq, ell, run, star, ngon})
    for (std::size_t s = 0; s < p.size(); ++s) {
      CAD_CHECK(!m::first_self_intersection(rotated(p, s)).has_value());
      CAD_CHECK(!m::first_self_intersection(reversed(rotated(p, s))).has_value());
      CAD_CHECK(m::is_simple(rotated(p, s)));
    }
}

CAD_TEST(crossings_and_touches) {
  // Bow tie: edge 0 (0,0)-(1,1) crosses edge 2 (1,0)-(0,1).
  const Poly bow{{0, 0}, {1, 1}, {1, 0}, {0, 1}};
  CAD_CHECK(pair_is(m::first_self_intersection(bow), 0, 2));
  CAD_CHECK(!m::is_simple(bow));
  // Vertex 3 (1,0) lies on edge 0 (0,0)-(2,0), which is not adjacent to either of its edges.
  const Poly touch{{0, 0}, {2, 0}, {2, 2}, {1, 0}, {0, 2}};
  CAD_CHECK(pair_is(m::first_self_intersection(touch), 0, 2));
  // Figure eight through a repeated point: vertices 1 and 4 are both (1,1); edge 0 ends there and
  // edge 3 ends there, and they are not adjacent.
  const Poly eight{{0, 0}, {1, 1}, {2, 0}, {2, 2}, {1, 1}, {0, 2}};
  CAD_CHECK(pair_is(m::first_self_intersection(eight), 0, 3));
  // Edge 1 (3,0)-(3,2) and edge 4 (1,1)-(4,1) cross at (3,1); nothing involving edge 0 comes first.
  CAD_CHECK(pair_is(m::first_self_intersection(Poly{{0, 0}, {3, 0}, {3, 2}, {2, 2}, {1, 1}, {4, 1}, {4, 3}, {0, 3}}), 1, 4));
}

CAD_TEST(adjacent_edges) {
  // Adjacent edges fold back: edge 0 (0,0)-(2,0) then edge 1 (2,0)-(1,0) runs back over it.
  CAD_CHECK(pair_is(m::first_self_intersection(Poly{{0, 0}, {2, 0}, {1, 0}}), 0, 1));
  // The fold is between edge 1 and edge 2 when it comes later.
  CAD_CHECK(pair_is(m::first_self_intersection(Poly{{0, 1}, {0, 0}, {2, 0}, {1, 0}}), 1, 2));
  // Edge n-1 and edge 0 are adjacent: they share point 0 and that alone is fine (every closed
  // polygon has it), but folding back across point 0 is reported as (0, n-1).
  CAD_CHECK(!m::first_self_intersection(Poly{{0, 0}, {1, 0}, {1, 1}, {0, 1}}).has_value());
  // Folding back across point 0 only: edge 3 (2,0)-(0,0) runs back along edge 0 (0,0)-(1,0).
  CAD_CHECK(pair_is(m::first_self_intersection(Poly{{0, 0}, {1, 0}, {1, 1}, {2, 0}}), 0, 3));
  // A degenerate triangle with all three points on a line: edges 0 and 1 meet end to end (a straight
  // run, fine), and the closing edge 2 (3,0)-(0,0) runs back over edge 0.
  CAD_CHECK(pair_is(m::first_self_intersection(Poly{{0, 0}, {1, 0}, {3, 0}}), 0, 2));
}

CAD_TEST(first_pair_order) {
  // Two separate crossings: edges 1 (4,0)-(6,2) and 3 (6,0)-(4,2) cross at (5,1), and edges
  // 5 (2,2)-(0,4) and 7 (2,4)-(0,0) cross at (4/3, 8/3). (1, 3) comes first.
  const Poly p{{0, 0}, {4, 0}, {6, 2}, {6, 0}, {4, 2}, {2, 2}, {0, 4}, {2, 4}};
  const std::optional<m::EdgePair> r = m::first_self_intersection(p);
  CAD_CHECK(r.has_value());
  if (r) CAD_CHECK(r->i < r->j);
  CAD_CHECK(pair_is(r, 1, 3));
  // One crossing seen from each starting point: the pair is the crossing edges' new numbers, smaller
  // first.
  const Poly bow{{0, 0}, {1, 1}, {1, 0}, {0, 1}};
  CAD_CHECK(pair_is(m::first_self_intersection(rotated(bow, 1)), 1, 3));
  CAD_CHECK(pair_is(m::first_self_intersection(rotated(bow, 2)), 0, 2));
}

CAD_TEST(too_few_points) {
  CAD_CHECK(!m::first_self_intersection(Poly{}).has_value());
  CAD_CHECK(!m::first_self_intersection(Poly{{0, 0}}).has_value());
  CAD_CHECK(!m::first_self_intersection(Poly{{0, 0}, {1, 0}}).has_value());
  CAD_CHECK(m::is_simple(Poly{{0, 0}, {1, 0}}));
}

CAD_TEST(exact_near_degeneracy) {
  // Point 3 is one ulp above or below edge 0's line, or exactly on it. A rounded test would call all
  // three a touch.
  const double y = std::nextafter(0.0, 1.0);
  CAD_CHECK(!m::first_self_intersection(Poly{{0, 0}, {2, 0}, {2, 2}, {1, y}, {0, 2}}).has_value());
  CAD_CHECK(pair_is(m::first_self_intersection(Poly{{0, 0}, {2, 0}, {2, 2}, {1, 0}, {0, 2}}), 0, 2));
  CAD_CHECK(pair_is(m::first_self_intersection(Poly{{0, 0}, {2, 0}, {2, 2}, {1, -y}, {0, 2}}), 0, 2));
  // Long thin: point 2 a hair inside or a hair across the line of edge 0 from (0,0) to (1e6, 1).
  const double x = 5e5;
  const double on = 0.5;  // (5e5, 0.5) is on the line exactly
  CAD_CHECK(pair_is(m::first_self_intersection(Poly{{0, 0}, {1e6, 1}, {x, on}, {0, 1}}), 0, 1));
  CAD_CHECK(!m::first_self_intersection(Poly{{0, 0}, {1e6, 1}, {x, std::nextafter(on, 1.0)}, {0, 1}}).has_value());
}
