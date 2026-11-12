// bridge_holes_test.cpp — acceptance tests for T-089: cad::mesh::bridge_holes in cad/mesh/bridge_holes.hpp,
// which joins the holes of a polygon to its outer boundary by bridges, giving one ring of indices that
// cad::mesh::ear_clip (T-087) can triangulate.
//
// - no holes: the outer ring unchanged; bad sizes: std::nullopt;
// - exact index rings, traced by hand with the rule: a square with a square hole (the ring T-087's
//   exact test triangulates), the first largest-x vertex of a hole as M, two holes (the second bridged
//   to the first hole's corner, the T-087 two_holes ring), holes given in the other order, equal M.x
//   (ties by hole index; one hole bridged to another's corner straight along their collinear edges),
//   nearest by squared distance, equal distances (ties to the lowest ring position), a bridge to a vertex an earlier bridge already
//   uses (the wedge test picks the right copy), a nearer vertex hidden behind the outer boundary;
// - random star-shaped outer polygons with up to four star-shaped holes, and grids of square holes
//   (equal coordinates, collinear vertices): every index appears the right number of times, ear_clip
//   triangulates the ring, and every random sample point strictly inside the region lies strictly
//   inside exactly one triangle, every point strictly inside a hole or outside in none.
#include "cad/mesh/bridge_holes.hpp"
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
using Holes = std::vector<Poly>;
using Idx = std::vector<std::size_t>;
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

// As in ear_clip_bridged_test.cpp: n - 2 anticlockwise triangles, ring edges used once forwards and
// never backwards, every other edge once each way, areas adding up, no ring point at other coordinates
// than a triangle's corners in or on that triangle.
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

int holders(const Poly& p, const Tris& t, Point2 s) {
  int k = 0;
  for (const TriIndex& x : t)
    if (cad::math::orient2d(p[x.a], p[x.b], s) > 0 && cad::math::orient2d(p[x.b], p[x.c], s) > 0 &&
        cad::math::orient2d(p[x.c], p[x.a], s) > 0)
      ++k;
  return k;
}

// Winding number of polygon c around s (s not on c), with exact orientation signs.
int winding(const Poly& c, Point2 s) {
  int w = 0;
  for (std::size_t k = 0; k < c.size(); ++k) {
    const Point2 u = c[k], v = c[(k + 1) % c.size()];
    if (!(s.y < u.y)) {
      if (s.y < v.y && cad::math::orient2d(u, v, s) > 0) ++w;
    } else if (!(s.y < v.y) && cad::math::orient2d(u, v, s) < 0) {
      --w;
    }
  }
  return w;
}

// The concatenated points: outer, then each hole in order.
Poly all_points(const Poly& outer, const Holes& holes) {
  Poly a(outer);
  for (const Poly& h : holes) a.insert(a.end(), h.begin(), h.end());
  return a;
}

std::size_t max_x(const Poly& h) {
  std::size_t m = 0;
  for (std::size_t k = 1; k < h.size(); ++k)
    if (h[m].x < h[k].x) m = k;
  return m;
}

bool equal(const std::optional<Idx>& got, const Idx& want) { return got.has_value() && *got == want; }

// Checks that hold for any correct answer: the ring's length; every index present (a hole's M at
// least twice; a later bridge can end at any earlier vertex, adding a copy); ear_clip triangulates
// its points, and random samples are covered once inside the region and not at all elsewhere.
void check_region(const Poly& outer, const Holes& holes, std::mt19937& g, double lo, double hi) {
  const std::optional<Idx> r = cad::mesh::bridge_holes(outer, holes);
  CAD_REQUIRE(r.has_value());
  std::size_t want = outer.size();
  for (const Poly& h : holes) want += h.size() + 2;
  CAD_REQUIRE(r->size() == want);
  const Poly pts = all_points(outer, holes);
  std::vector<int> count(pts.size(), 0);
  for (std::size_t i : *r) {
    CAD_REQUIRE(i < pts.size());
    ++count[i];
  }
  for (std::size_t k = 0; k < outer.size(); ++k) CAD_CHECK(count[k] >= 1);
  std::size_t off = outer.size();
  for (const Poly& h : holes) {
    const std::size_t m = max_x(h);
    for (std::size_t k = 0; k < h.size(); ++k) CAD_CHECK(count[off + k] >= (k == m ? 2 : 1));
    off += h.size();
  }
  Poly ring;
  for (std::size_t i : *r) ring.push_back(pts[i]);
  CAD_CHECK(std::fabs(area(ring) - area(outer) - [&] {
              double s = 0.0;
              for (const Poly& h : holes) s += area(h);
              return s;
            }()) <= 1e-9 * area(outer));
  const std::optional<Tris> t = cad::mesh::ear_clip(ring);
  CAD_CHECK(valid_triangulation(ring, t));
  if (!t) return;
  const auto u = [&] { return lo + (hi - lo) * (static_cast<double>(g()) / 4294967296.0); };
  for (int s = 0; s < 300; ++s) {
    const Point2 q{u(), u()};
    bool in = winding(outer, q) == 1;
    bool in_hole = false;
    for (const Poly& h : holes) in_hole = in_hole || winding(h, q) != 0;
    CAD_CHECK(holders(ring, *t, q) == (in && !in_hole ? 1 : 0));
  }
}

// A star-shaped polygon about c: n vertices at evenly spaced angles from phase, radii in [r0, r1],
// anticlockwise, or clockwise if cw.
Poly star(std::mt19937& g, std::size_t n, Point2 c, double r0, double r1, bool cw) {
  const auto u = [&](double lo, double hi) { return lo + (hi - lo) * (static_cast<double>(g()) / 4294967296.0); };
  const double phase = u(0, 7);
  Poly p;
  for (std::size_t k = 0; k < n; ++k) {
    const double a = phase + (cw ? -1.0 : 1.0) * 2.0 * std::numbers::pi * static_cast<double>(k) / static_cast<double>(n);
    const double r = u(r0, r1);
    p.push_back(Point2{c.x + r * std::cos(a), c.y + r * std::sin(a)});
  }
  return p;
}

const Poly kSquare{{0, 0}, {4, 0}, {4, 4}, {0, 4}};
const Poly kRect{{0, 0}, {10, 0}, {10, 4}, {0, 4}};
const Poly kHoleA{{8, 3}, {8, 1}, {6, 1}, {6, 3}};  // clockwise, M = (8, 3) at position 0
const Poly kHoleB{{4, 3}, {4, 1}, {2, 1}, {2, 3}};  // clockwise, M = (4, 3) at position 0

}  // namespace

CAD_TEST(no_holes_and_bad_sizes) {
  CAD_CHECK(equal(cad::mesh::bridge_holes(kSquare, {}), Idx{0, 1, 2, 3}));
  CAD_CHECK(!cad::mesh::bridge_holes(Poly{{0, 0}, {1, 0}}, {}).has_value());
  CAD_CHECK(!cad::mesh::bridge_holes(Poly{}, {}).has_value());
  CAD_CHECK(!cad::mesh::bridge_holes(kSquare, Holes{Poly{{3, 3}, {1, 1}}}).has_value());
  CAD_CHECK(!cad::mesh::bridge_holes(kRect, Holes{kHoleA, Poly{{4, 3}}}).has_value());
}

CAD_TEST(square_hole_exact) {
  // Hole [1,3]^2 clockwise from (3, 3): M = (3, 3). (0, 0) is blocked by the hole corner (1, 1);
  // (4, 0) and (0, 4) are at squared distance 10, (4, 4) at 2: the bridge goes to position 2.
  const Holes h{Poly{{3, 3}, {3, 1}, {1, 1}, {1, 3}}};
  CAD_CHECK(equal(cad::mesh::bridge_holes(kSquare, h), Idx{0, 1, 2, 4, 5, 6, 7, 4, 2, 3}));
  // The same hole starting at (3, 1): M is the first largest-x vertex, (3, 1) at position 0, nearest
  // (4, 0) at position 1 (squared distance 2).
  const Holes h2{Poly{{3, 1}, {1, 1}, {1, 3}, {3, 3}}};
  CAD_CHECK(equal(cad::mesh::bridge_holes(kSquare, h2), Idx{0, 1, 4, 5, 6, 7, 4, 1, 2, 3}));
  // Starting at (1, 3): M is (3, 3), hole position 3.
  const Holes h3{Poly{{1, 3}, {3, 3}, {3, 1}, {1, 1}}};
  CAD_CHECK(equal(cad::mesh::bridge_holes(kSquare, h3), Idx{0, 1, 2, 5, 6, 7, 4, 5, 2, 3}));
}

CAD_TEST(two_holes_exact) {
  // A first (M.x 8 > 4), bridged to (10, 4). Then B's M (4, 3) is nearest to A's corner (6, 3) at ring
  // position 6 (squared distance 4); A's M copies at (8, 3) are behind (6, 3).
  CAD_CHECK(equal(cad::mesh::bridge_holes(kRect, Holes{kHoleA, kHoleB}),
                  Idx{0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11, 8, 7, 4, 2, 3}));
  // Given in the other order: still A first; B's indices are now 4..7 and A's 8..11.
  CAD_CHECK(equal(cad::mesh::bridge_holes(kRect, Holes{kHoleB, kHoleA}),
                  Idx{0, 1, 2, 8, 9, 10, 11, 4, 5, 6, 7, 4, 11, 8, 2, 3}));
}

CAD_TEST(equal_max_x_ties_by_hole_index) {
  // Two holes, one above the other, both with M.x = 8. Given lower first: the lower hole goes first and
  // bridges to (10, 0); the upper hole's M (8, 3.5) then bridges to (10, 4) (the lower hole's corner
  // (8, 1.5) is nearer but hidden behind the upper hole's own corner (8, 2.5)). Given upper first: the
  // upper hole bridges to (10, 4), then the lower hole's M (8, 1.5) bridges straight up to the upper
  // hole's corner (8, 2.5) (squared distance 1), at ring position 4.
  const Poly lo{{8, 1.5}, {8, 0.5}, {6, 0.5}, {6, 1.5}};
  const Poly hi{{8, 3.5}, {8, 2.5}, {6, 2.5}, {6, 3.5}};
  CAD_CHECK(equal(cad::mesh::bridge_holes(kRect, Holes{lo, hi}),
                  Idx{0, 1, 4, 5, 6, 7, 4, 1, 2, 8, 9, 10, 11, 8, 2, 3}));
  CAD_CHECK(equal(cad::mesh::bridge_holes(kRect, Holes{hi, lo}),
                  Idx{0, 1, 2, 4, 5, 8, 9, 10, 11, 8, 5, 6, 7, 4, 2, 3}));
}

CAD_TEST(equal_distance_ties_to_lowest_position) {
  // M = (3, 2) is at squared distance 5 from both (4, 0) (position 1) and (4, 4) (position 2).
  const Holes h{Poly{{3, 2}, {2, 1}, {2, 3}}};
  CAD_CHECK(equal(cad::mesh::bridge_holes(kSquare, h), Idx{0, 1, 4, 5, 6, 4, 1, 2, 3}));
  // Rotate the outer ring: (4, 4) is now at position 0 and (4, 0) at position 3; position 0 wins.
  const Poly rot{{4, 4}, {0, 4}, {0, 0}, {4, 0}};
  CAD_CHECK(equal(cad::mesh::bridge_holes(rot, h), Idx{0, 4, 5, 6, 4, 0, 1, 2, 3}));
}

CAD_TEST(nearest_by_squared_distance) {
  // M = (5, 2). (8, 2) at offset (3, 0) has squared distance 9 (and |dx| + |dy| = 3); (7, 4) at offset
  // (2, 2) has squared distance 8 (and |dx| + |dy| = 4). The squared distance picks (7, 4), position 3.
  const Poly outer{{0, 0}, {8, 0}, {8, 2}, {7, 4}, {0, 4}};
  const Holes h{Poly{{5, 2}, {4, 1.5}, {4, 2.5}}};
  CAD_CHECK(equal(cad::mesh::bridge_holes(outer, h), Idx{0, 1, 2, 3, 5, 6, 7, 5, 3, 4}));
}

CAD_TEST(hidden_behind_the_outer_boundary) {
  // A thin wall hangs from the top edge at x = 4 .. 4.1 down to y = 0.5, and a spike comes in from the
  // right with its tip at (4.5, 2). M = (3, 2): the tip (squared distance 2.25) is in its wedge but the
  // wall hides it; the nearest visible vertex is the wall's foot (4, 0.5) at position 8 (3.25).
  const Poly outer{{0, 0}, {10, 0}, {10, 1.9}, {4.5, 2}, {10, 2.1}, {10, 4}, {4.1, 4}, {4.1, 0.5}, {4, 0.5}, {4, 4}, {0, 4}};
  const Holes h{Poly{{3, 2}, {2, 1.5}, {2, 2.5}}};
  CAD_CHECK(equal(cad::mesh::bridge_holes(outer, h), Idx{0, 1, 2, 3, 4, 5, 6, 7, 8, 11, 12, 13, 11, 8, 9, 10}));
  std::mt19937 g(8903);
  check_region(outer, h, g, 0, 10);
}

CAD_TEST(wedge_picks_the_right_copy) {
  // Hole A is bridged to (10, 4) first, so A's M (8, 3) appears twice: position 3 (between the bridge
  // and A's right edge) and position 7 (between A's top edge and the bridge). Hole B's M (7.5, 3.6) is
  // nearest to (8, 3) and lies only in the second copy's wedge, so B goes in after position 7.
  const Poly b{{7.5, 3.6}, {7, 3.4}, {7, 3.8}};
  CAD_CHECK(equal(cad::mesh::bridge_holes(kRect, Holes{kHoleA, b}),
                  Idx{0, 1, 2, 4, 5, 6, 7, 4, 8, 9, 10, 8, 4, 2, 3}));
}

CAD_TEST(random_star_shapes) {
  std::mt19937 g(8901);
  const auto u = [&](double lo, double hi) { return lo + (hi - lo) * (static_cast<double>(g()) / 4294967296.0); };
  for (int trial = 0; trial < 300; ++trial) {
    // Outer: radii in [7, 10] at 5..24 evenly spaced angles, so the disc of radius 5.6 is inside.
    const Poly outer = star(g, 5 + static_cast<std::size_t>(trial % 20), Point2{0, 0}, 7.0, 10.0, false);
    Holes holes;
    std::vector<std::pair<Point2, double>> discs;
    const int want = 1 + trial % 4;
    for (int tries = 0; tries < 200 && static_cast<int>(holes.size()) < want; ++tries) {
      const double r = u(0.5, 1.5);
      const Point2 c{u(-5.5, 5.5), u(-5.5, 5.5)};
      if (std::hypot(c.x, c.y) > 5.5 - r) continue;
      bool apart = true;
      for (const auto& [d, s] : discs) apart = apart && std::hypot(c.x - d.x, c.y - d.y) > r + s + 0.1;
      if (!apart) continue;
      discs.push_back({c, r});
      holes.push_back(star(g, 3 + static_cast<std::size_t>(g() % 8), c, 0.4 * r, r, true));
    }
    check_region(outer, holes, g, -10, 10);
  }
}

CAD_TEST(random_square_grids) {
  // Outer [0, 10] x [0, 6] with extra vertices on its edges; unit-square holes at (2i + 1, 2j + 1),
  // a random subset, each clockwise from a random corner: many equal coordinates and collinear vertices.
  std::mt19937 g(8902);
  for (int trial = 0; trial < 200; ++trial) {
    const Poly outer{{0, 0}, {3, 0}, {5, 0}, {10, 0}, {10, 3}, {10, 6}, {7, 6}, {5, 6}, {0, 6}, {0, 3}};
    Holes holes;
    for (int i = 0; i < 4; ++i)
      for (int j = 0; j < 2; ++j) {
        if (g() % 2 == 0) continue;
        const double x = 2 * i + 1, y = 2 * j + 1;
        const Poly sq{{x + 1, y + 1}, {x + 1, y}, {x, y}, {x, y + 1}};
        const std::size_t s = g() % 4;
        Poly h;
        for (std::size_t k = 0; k < 4; ++k) h.push_back(sq[(s + k) % 4]);
        holes.push_back(h);
      }
    check_region(outer, holes, g, 0, 10);
  }
}
