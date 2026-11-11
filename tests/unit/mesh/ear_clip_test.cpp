// ear_clip_test.cpp — acceptance tests for T-080: cad::mesh::ear_clip in cad/mesh/ear_clip.hpp, the
// exact ear-clipping triangulation of a simple anticlockwise polygon.
//
// - small polygons with the exact triangles the fixed ear order gives (traced by hand), including
//   one where continuing the scan after the last ear and restarting at 0 differ;
// - straight runs (collinear vertices), combs, spirals and random star-shaped polygons: a valid
//   triangulation (n - 2 anticlockwise triangles; every polygon edge used once in its direction,
//   every diagonal once each way; areas add up; no vertex inside or on another triangle);
// - std::nullopt for fewer than three points, three collinear points and clockwise convex polygons.
#include "cad/mesh/ear_clip.hpp"
#include "cad/math/polygon2.hpp"
#include "cad/math/predicates.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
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

bool same(const std::optional<Tris>& got, const Tris& want) {
  if (!got || got->size() != want.size()) return false;
  for (std::size_t k = 0; k < want.size(); ++k)
    if ((*got)[k].a != want[k].a || (*got)[k].b != want[k].b || (*got)[k].c != want[k].c) return false;
  return true;
}

double area(const Poly& p) {
  double s = 0.0;
  for (std::size_t k = 0; k < p.size(); ++k) {
    const Point2 u = p[k], v = p[(k + 1) % p.size()];
    s += u.x * v.y - v.x * u.y;
  }
  return 0.5 * s;
}

// True if t is a triangulation of p (see the file comment).
bool valid_triangulation(const Poly& p, const std::optional<Tris>& t) {
  const std::size_t n = p.size();
  if (!t || t->size() != n - 2) return false;
  std::map<std::pair<std::size_t, std::size_t>, int> dir;  // directed edge -> count
  double sum = 0.0;
  for (const TriIndex& x : *t) {
    if (x.a >= n || x.b >= n || x.c >= n) return false;
    if (cad::math::orient2d(p[x.a], p[x.b], p[x.c]) <= 0) return false;
    ++dir[{x.a, x.b}];
    ++dir[{x.b, x.c}];
    ++dir[{x.c, x.a}];
    sum += area(Poly{p[x.a], p[x.b], p[x.c]});
    for (std::size_t q = 0; q < n; ++q) {
      if (q == x.a || q == x.b || q == x.c) continue;
      if (cad::math::orient2d(p[x.a], p[x.b], p[q]) >= 0 && cad::math::orient2d(p[x.b], p[x.c], p[q]) >= 0 &&
          cad::math::orient2d(p[x.c], p[x.a], p[q]) >= 0)
        return false;
    }
  }
  for (std::size_t k = 0; k < n; ++k) {  // every polygon edge once, forwards; never backwards
    const std::size_t u = k, v = (k + 1) % n;
    if (dir[{u, v}] != 1 || dir.count({v, u}) != 0) return false;
  }
  for (const auto& [e, cnt] : dir) {  // every other edge (a diagonal) once each way
    const bool boundary = e.second == (e.first + 1) % n;
    if (cnt != 1) return false;
    if (!boundary && dir.count({e.second, e.first}) == 0) return false;
  }
  return std::fabs(sum - area(p)) <= 1e-12 * std::fabs(area(p));
}

Poly star(std::size_t n, double r0, double r1, double phase) {
  Poly p;
  for (std::size_t k = 0; k < n; ++k) {
    const double a = phase + 2.0 * std::numbers::pi * static_cast<double>(k) / static_cast<double>(n);
    const double r = k % 2 == 0 ? r0 : r1;
    p.push_back(Point2{r * std::cos(a), r * std::sin(a)});
  }
  return p;
}

}  // namespace

CAD_TEST(exact_small) {
  CAD_CHECK(same(cad::mesh::ear_clip({{0, 0}, {1, 0}, {0, 1}}), {{0, 1, 2}}));
  // Square: b = 0 is an ear (a = 3, c = 1); then the last three.
  CAD_CHECK(same(cad::mesh::ear_clip({{0, 0}, {1, 0}, {1, 1}, {0, 1}}), {{3, 0, 1}, {1, 2, 3}}));
  // L shape: tip 0 is not an ear (vertex 3 (1, 1) lies on the diagonal 5-1); tip 1 is. Then the scan
  // continues at vertex 2: ears at 2, then 3, then the last triangle.
  CAD_CHECK(same(cad::mesh::ear_clip({{0, 0}, {2, 0}, {2, 1}, {1, 1}, {1, 2}, {0, 2}}),
                 {{0, 1, 2}, {0, 2, 3}, {0, 3, 4}, {0, 4, 5}}));
  // U shape: tips 0 and 1 hold vertices 5 and 4 inside; tip 2 is the first ear, then 3, 4 (from the
  // vertex after the last ear), ...
  CAD_CHECK(same(cad::mesh::ear_clip({{0, 0}, {3, 0}, {3, 3}, {2, 3}, {2, 1}, {1, 1}, {1, 3}, {0, 3}}),
                 {{1, 2, 3}, {1, 3, 4}, {1, 4, 5}, {5, 6, 7}, {5, 7, 0}, {0, 1, 5}}));
  // Where the scan's start matters: tip 0 holds vertex 2 inside, tip 1 is an ear; the scan goes on at
  // vertex 2 (reflex), then 3 (an ear): {2, 3, 4}. Restarting at 0 would clip tip 0 next instead.
  const Poly k{{3, 2}, {6, 5}, {3, 3}, {4, 7}, {2, 6}};
  CAD_REQUIRE(cad::math::is_simple(k) && area(k) > 0);
  CAD_CHECK(same(cad::mesh::ear_clip(k), {{0, 1, 2}, {2, 3, 4}, {0, 2, 4}}));
  // A straight run: vertex 1 is not strictly convex, so it is never a tip.
  CAD_CHECK(same(cad::mesh::ear_clip({{0, 0}, {1, 0}, {2, 0}, {2, 1}, {0, 1}}), {{4, 0, 1}, {4, 1, 2}, {2, 3, 4}}));
}

CAD_TEST(straight_runs_and_shapes) {
  std::vector<Poly> cases;
  // A square with three extra points on every side.
  {
    Poly p;
    for (int k = 0; k < 4; ++k) p.push_back(Point2{static_cast<double>(k), 0});
    for (int k = 0; k < 4; ++k) p.push_back(Point2{4, static_cast<double>(k)});
    for (int k = 0; k < 4; ++k) p.push_back(Point2{static_cast<double>(4 - k), 4});
    for (int k = 0; k < 4; ++k) p.push_back(Point2{0, static_cast<double>(4 - k)});
    cases.push_back(p);
  }
  // A comb: 8 teeth up from a bar.
  {
    Poly p{{0, 0}, {17, 0}, {17, 1}};
    for (int k = 8; k >= 1; --k) {
      const double x = 2.0 * k;
      p.push_back(Point2{x, 5});
      p.push_back(Point2{x - 1, 5});
      p.push_back(Point2{x - 1, 1});
      p.push_back(Point2{x - 2, 1});
    }
    p.back() = Point2{0, 1};
    p.push_back(Point2{0, 0.5});  // a straight run on the left side
    cases.push_back(p);
  }
  // A square spiral corridor of width 1.
  {
    Poly p{{0, 0}, {10, 0}, {10, 10}, {2, 10}, {2, 4}, {6, 4}, {6, 6}, {5, 6}, {5, 5}, {3, 5}, {3, 9},
           {9, 9}, {9, 1}, {0, 1}};
    cases.push_back(p);
  }
  cases.push_back(star(40, 3.0, 0.5, 0.1));
  cases.push_back(star(400, 3.0, 2.9, 0.0));
  for (const Poly& p : cases) {
    CAD_REQUIRE(cad::math::is_simple(p) && area(p) > 0);
    CAD_CHECK(valid_triangulation(p, cad::mesh::ear_clip(p)));
  }
}

CAD_TEST(random_star_shaped) {
  std::mt19937 g(8001);
  std::uniform_real_distribution<double> u(0.0, 1.0);
  int tested = 0;
  for (int trial = 0; trial < 300; ++trial) {
    const std::size_t n = 3 + static_cast<std::size_t>(trial % 60);
    std::vector<double> ang;
    for (std::size_t k = 0; k < n; ++k) ang.push_back(2.0 * std::numbers::pi * (static_cast<double>(k) + 0.8 * u(g)) / static_cast<double>(n));
    Poly p;
    for (std::size_t k = 0; k < n; ++k) {
      const double r = 0.2 + 5.0 * u(g);
      p.push_back(Point2{std::round(64.0 * r * std::cos(ang[k])) / 64.0, std::round(64.0 * r * std::sin(ang[k])) / 64.0});
    }
    if (!cad::math::is_simple(p) || !(area(p) > 0)) continue;  // rounding to 1/64 may break it
    ++tested;
    CAD_CHECK(valid_triangulation(p, cad::mesh::ear_clip(p)));
  }
  CAD_CHECK(tested > 250);
}

CAD_TEST(no_result) {
  CAD_CHECK(!cad::mesh::ear_clip({}).has_value());
  CAD_CHECK(!cad::mesh::ear_clip({{0, 0}, {1, 0}}).has_value());
  CAD_CHECK(!cad::mesh::ear_clip({{0, 0}, {1, 0}, {2, 0}}).has_value());     // collinear
  CAD_CHECK(!cad::mesh::ear_clip({{0, 0}, {0, 1}, {1, 0}}).has_value());     // clockwise
  CAD_CHECK(!cad::mesh::ear_clip({{0, 0}, {0, 1}, {1, 1}, {1, 0}}).has_value());  // clockwise
  // A convex 30-gon: anticlockwise it triangulates; reversed (clockwise) no vertex is strictly convex.
  const Poly cw = star(30, 2.0, 2.0, 0.0);
  CAD_CHECK(valid_triangulation(cw, cad::mesh::ear_clip(cw)));
  std::vector<Point2> rev(cw.rbegin(), cw.rend());
  CAD_CHECK(!cad::mesh::ear_clip(rev).has_value());
}
