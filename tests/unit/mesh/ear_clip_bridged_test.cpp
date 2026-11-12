// ear_clip_bridged_test.cpp — acceptance tests for T-087: cad::mesh::ear_clip on polygons whose holes
// are joined to the outer boundary by bridges (each hole spliced in as V, M, hole ring, M, V).
//
// - a square with a square hole: the exact triangles the fixed rule gives (traced with the rule);
// - two holes, the second bridged to the first, once along a straight line through both holes' top
//   edges and once not: a valid triangulation;
// - random convex outer polygons with one or two convex holes bridged to the outer boundary: a valid
//   triangulation, and every random sample point strictly inside the region lies strictly inside
//   exactly one triangle, every point strictly inside a hole in none.
// A valid triangulation here: n - 2 anticlockwise triangles of ring positions; every ring edge used
// once forwards and never backwards; every other edge once each way; the areas add up to the ring's
// area; no ring point at other coordinates than a triangle's corners lies in or on that triangle.
#include "cad/mesh/ear_clip.hpp"
#include "cad/math/predicates.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <map>
#include <numbers>
#include <optional>
#include <random>
#include <utility>
#include <vector>

using cad::math::Point2;
using cad::mesh::TriIndex;
using Poly = std::vector<Point2>;
using Tris = std::vector<TriIndex>;

namespace {

bool coincide(Point2 u, Point2 v) { return !(u.x < v.x || v.x < u.x || u.y < v.y || v.y < u.y); }

double area(const Poly& p) {
  double s = 0.0;
  for (std::size_t k = 0; k < p.size(); ++k) {
    const Point2 u = p[k], v = p[(k + 1) % p.size()];
    s += u.x * v.y - v.x * u.y;
  }
  return 0.5 * s;
}

bool valid_triangulation(const Poly& p, const std::optional<Tris>& t) {
  const std::size_t n = p.size();
  if (!t || t->size() != n - 2) return false;
  std::map<std::pair<std::size_t, std::size_t>, int> dir;
  double sum = 0.0;
  for (const TriIndex& x : *t) {
    if (x.a >= n || x.b >= n || x.c >= n) return false;
    if (cad::math::orient2d(p[x.a], p[x.b], p[x.c]) <= 0) return false;
    ++dir[{x.a, x.b}];
    ++dir[{x.b, x.c}];
    ++dir[{x.c, x.a}];
    sum += area(Poly{p[x.a], p[x.b], p[x.c]});
    for (std::size_t q = 0; q < n; ++q) {
      if (coincide(p[q], p[x.a]) || coincide(p[q], p[x.b]) || coincide(p[q], p[x.c])) continue;
      if (cad::math::orient2d(p[x.a], p[x.b], p[q]) >= 0 && cad::math::orient2d(p[x.b], p[x.c], p[q]) >= 0 &&
          cad::math::orient2d(p[x.c], p[x.a], p[q]) >= 0)
        return false;
    }
  }
  for (std::size_t k = 0; k < n; ++k) {
    const std::size_t u = k, v = (k + 1) % n;
    if (dir[{u, v}] != 1 || dir.count({v, u}) != 0) return false;
  }
  for (const auto& [e, cnt] : dir) {
    const bool boundary = e.second == (e.first + 1) % n;
    if (cnt != 1) return false;
    if (!boundary && dir.count({e.second, e.first}) == 0) return false;
  }
  return std::fabs(sum - area(p)) <= 1e-12 * std::fabs(area(p));
}

// How many triangles hold s strictly inside.
int holders(const Poly& p, const Tris& t, Point2 s) {
  int k = 0;
  for (const TriIndex& x : t)
    if (cad::math::orient2d(p[x.a], p[x.b], s) > 0 && cad::math::orient2d(p[x.b], p[x.c], s) > 0 &&
        cad::math::orient2d(p[x.c], p[x.a], s) > 0)
      ++k;
  return k;
}

// Strictly inside the anticlockwise convex polygon c (strictly left of every edge).
bool inside_convex(const Poly& c, Point2 s) {
  for (std::size_t k = 0; k < c.size(); ++k)
    if (cad::math::orient2d(c[k], c[(k + 1) % c.size()], s) <= 0) return false;
  return true;
}
// Strictly outside the anticlockwise convex polygon c (strictly right of some edge).
bool outside_convex(const Poly& c, Point2 s) {
  for (std::size_t k = 0; k < c.size(); ++k)
    if (cad::math::orient2d(c[k], c[(k + 1) % c.size()], s) < 0) return true;
  return false;
}

Poly ngon(std::size_t n, Point2 c, double r, double phase) {
  Poly p;
  for (std::size_t k = 0; k < n; ++k) {
    const double a = phase + 2.0 * std::numbers::pi * static_cast<double>(k) / static_cast<double>(n);
    p.push_back(Point2{c.x + r * std::cos(a), c.y + r * std::sin(a)});
  }
  return p;
}

// The position of the first vertex with the largest x.
std::size_t max_x(const Poly& h) {
  std::size_t m = 0;
  for (std::size_t k = 1; k < h.size(); ++k)
    if (h[m].x < h[k].x) m = k;
  return m;
}

// ring with hole h (given anticlockwise; walked clockwise) spliced in after position k:
// ..., ring[k], M, (h clockwise from M), M, ring[k], ring[k + 1], ...
Poly splice(const Poly& ring, std::size_t k, const Poly& h) {
  const std::size_t m = max_x(h);
  Poly out(ring.begin(), ring.begin() + static_cast<std::ptrdiff_t>(k + 1));
  for (std::size_t s = 0; s <= h.size(); ++s) out.push_back(h[(m + h.size() - s % h.size()) % h.size()]);
  out.push_back(ring[k]);
  out.insert(out.end(), ring.begin() + static_cast<std::ptrdiff_t>(k + 1), ring.end());
  return out;
}

}  // namespace

CAD_TEST(square_with_square_hole_exact) {
  const Poly p{{0, 0}, {4, 0}, {4, 4}, {3, 3}, {3, 1}, {1, 1}, {1, 3}, {3, 3}, {4, 4}, {0, 4}};
  // The same ring from splice (hole anticlockwise from (3, 3), its first largest-x vertex).
  const Poly sp = splice(Poly{{0, 0}, {4, 0}, {4, 4}, {0, 4}}, 2, Poly{{3, 3}, {1, 3}, {1, 1}, {3, 1}});
  CAD_REQUIRE(sp.size() == p.size());
  for (std::size_t k = 0; k < p.size(); ++k) CAD_CHECK(coincide(sp[k], p[k]));
  const std::optional<Tris> t = cad::mesh::ear_clip(p);
  CAD_CHECK(valid_triangulation(p, t));
  const Tris want{{1, 2, 3}, {1, 3, 4}, {1, 4, 5}, {6, 7, 8}, {6, 8, 9}, {6, 9, 0}, {0, 1, 5}, {0, 5, 6}};
  CAD_REQUIRE(t.has_value() && t->size() == want.size());
  for (std::size_t k = 0; k < want.size(); ++k)
    CAD_CHECK((*t)[k].a == want[k].a && (*t)[k].b == want[k].b && (*t)[k].c == want[k].c);
}

CAD_TEST(two_holes) {
  // Hole A [6,8]x[1,3] bridged from (8,3) to (10,4); hole B bridged from its corner (4,y) to A's
  // corner (6,3).
  const Poly a{{0, 0}, {10, 0}, {10, 4}, {8, 3}, {8, 1}, {6, 1}, {6, 3}, {4, 3}, {4, 1}, {2, 1}, {2, 3}, {4, 3}, {6, 3}, {8, 3},
               {10, 4}, {0, 4}};
  CAD_CHECK(valid_triangulation(a, cad::mesh::ear_clip(a)));
  const Poly b{{0, 0}, {10, 0}, {10, 4}, {8, 3}, {8, 1}, {6, 1}, {6, 3}, {4, 2.5}, {4, 0.5}, {2, 0.5}, {2, 2.5}, {4, 2.5}, {6, 3},
               {8, 3}, {10, 4}, {0, 4}};
  CAD_CHECK(valid_triangulation(b, cad::mesh::ear_clip(b)));
}

CAD_TEST(random_one_hole) {
  std::mt19937 g(8701);
  const auto r = [&](double lo, double hi) { return lo + (hi - lo) * (static_cast<double>(g()) / 4294967296.0); };
  for (int trial = 0; trial < 200; ++trial) {
    // Outer: a regular polygon of radius 10 with vertex 0 at (10, 0). Hole: a smaller polygon to the
    // right of the centre; its largest-x vertex M sees (10, 0) (the segment runs right of every hole
    // point and inside the convex outer polygon).
    const Poly outer = ngon(6 + static_cast<std::size_t>(trial % 30), Point2{0, 0}, 10.0, 0.0);
    const Poly hole = ngon(3 + static_cast<std::size_t>(trial % 11), Point2{r(1, 4), r(-2, 2)}, r(0.5, 2.5), r(0, 7));
    const Poly p = splice(outer, 0, hole);
    const std::optional<Tris> t = cad::mesh::ear_clip(p);
    CAD_CHECK(valid_triangulation(p, t));
    if (!t) continue;
    for (int s = 0; s < 200; ++s) {
      const Point2 q{r(-10, 10), r(-10, 10)};
      if (inside_convex(outer, q) && outside_convex(hole, q)) CAD_CHECK(holders(p, *t, q) == 1);
      if (inside_convex(hole, q) || outside_convex(outer, q)) CAD_CHECK(holders(p, *t, q) == 0);
    }
  }
}

CAD_TEST(random_two_holes) {
  std::mt19937 g(8702);
  const auto r = [&](double lo, double hi) { return lo + (hi - lo) * (static_cast<double>(g()) / 4294967296.0); };
  for (int trial = 0; trial < 200; ++trial) {
    // Outer: a rectangle [-10, 10] x [-6, 6] with extra vertices on the right side. Hole A above the
    // axis bridged to (10, 6); hole B below bridged to (10, -6); both bridges run up or down and to
    // the right of every hole point, and the holes stay apart.
    const Poly outer{{-10, -6}, {10, -6}, {10, -2}, {10, 2}, {10, 6}, {-10, 6}};
    const Poly ha = ngon(3 + static_cast<std::size_t>(trial % 9), Point2{r(-6, 4), r(2.5, 3.5)}, r(0.5, 2), r(0, 7));
    const Poly hb = ngon(3 + static_cast<std::size_t>(trial % 7), Point2{r(-6, 4), r(-3.5, -2.5)}, r(0.5, 2), r(0, 7));
    const Poly p1 = splice(outer, 4, ha);                  // after (10, 6)
    const Poly p = splice(p1, 1, hb);                      // after (10, -6)
    const std::optional<Tris> t = cad::mesh::ear_clip(p);
    CAD_CHECK(valid_triangulation(p, t));
    if (!t) continue;
    for (int s = 0; s < 200; ++s) {
      const Point2 q{r(-10, 10), r(-6, 6)};
      if (inside_convex(outer, q) && outside_convex(ha, q) && outside_convex(hb, q)) CAD_CHECK(holders(p, *t, q) == 1);
      if (inside_convex(ha, q) || inside_convex(hb, q)) CAD_CHECK(holders(p, *t, q) == 0);
    }
  }
}
