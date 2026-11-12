// point_in_polygon_test.cpp — acceptance tests for T-098: point_in_polygon in
// cad/math/point_in_polygon.hpp.
//
// - a square: inside, outside, every edge and vertex, points level with vertices and on the lines of
//   edges outside them (the degenerate cases of a ray test);
// - orientation: the same answers for the polygon reversed;
// - a pentagram: the centre (winding 2) is inside, the points of the star are inside, outside is out;
// - n = 0, 1, 2;
// - random simple polygons with integer coordinates and integer query points, compared with an
//   independent even-odd model in exact integer arithmetic (same answer as the winding rule for a
//   simple polygon), including points far from the origin;
// - points within one ulp of an edge: boundary exactly when the exact orientation is zero.
#include "cad/math/point_in_polygon.hpp"
#include "cad_test.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "cad/math/polygon2.hpp"
#include "cad/math/predicates.hpp"

namespace cm = cad::math;
using cm::Containment;
using cm::Point2;

namespace {

Containment at(const std::vector<Point2>& p, double x, double y) { return cm::point_in_polygon(p, Point2{x, y}); }

std::vector<Point2> reversed(std::vector<Point2> p) {
  std::reverse(p.begin(), p.end());
  return p;
}

// Independent model on integer coordinates (exact in int64): boundary by collinearity and bounding
// box, otherwise even-odd crossings of the ray to +x with the half-open rule (a.y > q.y) != (b.y > q.y).
Containment model(const std::vector<std::int64_t>& xs, const std::vector<std::int64_t>& ys, std::int64_t qx,
                  std::int64_t qy) {
  const std::size_t n = xs.size();
  bool odd = false;
  for (std::size_t k = 0; k < n; ++k) {
    const std::int64_t ax = xs[k], ay = ys[k], bx = xs[(k + 1) % n], by = ys[(k + 1) % n];
    const std::int64_t cr = (bx - ax) * (qy - ay) - (by - ay) * (qx - ax);
    if (cr == 0 && std::min(ax, bx) <= qx && qx <= std::max(ax, bx) && std::min(ay, by) <= qy &&
        qy <= std::max(ay, by))
      return Containment::boundary;
    if ((ay > qy) != (by > qy)) {
      // x of the edge at height qy, compared with qx without division: sign of the crossing.
      // The ray crosses when q is left of the edge as seen going upward.
      const bool up = by > ay;
      if (up ? cr > 0 : cr < 0) odd = !odd;
    }
  }
  return odd ? Containment::inside : Containment::outside;
}

std::uint64_t rng_state = 0x9017A6ULL;
std::int64_t irand(std::int64_t lo, std::int64_t hi) {
  rng_state = rng_state * 6364136223846793005ULL + 1442695040888963407ULL;
  return lo + static_cast<std::int64_t>((rng_state >> 33) % static_cast<std::uint64_t>(hi - lo + 1));
}

}  // namespace

CAD_TEST(square) {
  const std::vector<Point2> sq{{0.0, 0.0}, {4.0, 0.0}, {4.0, 4.0}, {0.0, 4.0}};
  for (const auto& p : {sq, reversed(sq)}) {
    CAD_CHECK(at(p, 2.0, 2.0) == Containment::inside);
    CAD_CHECK(at(p, 0.5, 3.5) == Containment::inside);
    CAD_CHECK(at(p, 5.0, 2.0) == Containment::outside);
    CAD_CHECK(at(p, -1.0, 2.0) == Containment::outside);
    CAD_CHECK(at(p, 2.0, -1.0) == Containment::outside);
    CAD_CHECK(at(p, 2.0, 5.0) == Containment::outside);
    // Edges and vertices.
    for (const Point2 q : {Point2{2.0, 0.0}, Point2{4.0, 2.0}, Point2{2.0, 4.0}, Point2{0.0, 2.0}, Point2{0.0, 0.0},
                           Point2{4.0, 0.0}, Point2{4.0, 4.0}, Point2{0.0, 4.0}, Point2{4.0, 1e-300}}) {
      CAD_CHECK(cm::point_in_polygon(p, q) == Containment::boundary);
    }
    // Level with vertices and edges, outside: the ray passes through vertices or along edges.
    CAD_CHECK(at(p, -1.0, 0.0) == Containment::outside);
    CAD_CHECK(at(p, -1.0, 4.0) == Containment::outside);
    CAD_CHECK(at(p, 5.0, 0.0) == Containment::outside);
    CAD_CHECK(at(p, 5.0, 4.0) == Containment::outside);
    // On the lines of edges, beyond their ends.
    CAD_CHECK(at(p, 6.0, 0.0) == Containment::outside);
    CAD_CHECK(at(p, 0.0, 7.0) == Containment::outside);
    CAD_CHECK(at(p, 0.0, -0.5) == Containment::outside);
    CAD_CHECK(at(p, 4.0, 4.5) == Containment::outside);
    // Just inside and just outside an edge.
    CAD_CHECK(at(p, std::nextafter(4.0, 0.0), 2.0) == Containment::inside);
    CAD_CHECK(at(p, std::nextafter(4.0, 5.0), 2.0) == Containment::outside);
    CAD_CHECK(at(p, 2.0, std::nextafter(0.0, 1.0)) == Containment::inside);
    CAD_CHECK(at(p, 2.0, std::nextafter(0.0, -1.0)) == Containment::outside);
  }
}

CAD_TEST(concave_and_vertex_rays) {
  // A comb: the ray from many query points passes through vertices and along horizontal edges.
  const std::vector<Point2> comb{{0, 0}, {6, 0}, {6, 4}, {5, 4}, {5, 1}, {4, 1}, {4, 4}, {3, 4},
                                 {3, 1}, {2, 1}, {2, 4}, {1, 4}, {1, 1}, {0, 1}};
  for (const auto& p : {comb, reversed(comb)}) {
    CAD_CHECK(at(p, 0.5, 0.5) == Containment::inside);
    CAD_CHECK(at(p, 1.5, 2.0) == Containment::inside);
    CAD_CHECK(at(p, 2.5, 2.0) == Containment::outside);  // between teeth
    CAD_CHECK(at(p, 3.5, 3.0) == Containment::inside);
    CAD_CHECK(at(p, 4.5, 1.0) == Containment::boundary);
    CAD_CHECK(at(p, 4.5, 2.0) == Containment::outside);
    CAD_CHECK(at(p, 0.5, 1.0) == Containment::boundary);
    CAD_CHECK(at(p, -1.0, 1.0) == Containment::outside);  // level with a run of horizontal edges
    CAD_CHECK(at(p, -1.0, 4.0) == Containment::outside);  // level with the tips of the teeth
    CAD_CHECK(at(p, 2.5, 4.0) == Containment::outside);
    CAD_CHECK(at(p, 1.5, 4.0) == Containment::boundary);
    CAD_CHECK(at(p, 5.5, 1.0) == Containment::inside);
  }
}

CAD_TEST(pentagram_nonzero_rule) {
  // Vertices of a regular pentagon visited every second one: the centre is wound twice.
  std::vector<Point2> star;
  for (int k = 0; k < 5; ++k) {
    const double a = 3.141592653589793 / 2.0 + 2.0 * (2.0 * 3.141592653589793 * k / 5.0);
    star.push_back(Point2{10.0 * std::cos(a), 10.0 * std::sin(a)});
  }
  for (const auto& p : {star, reversed(star)}) {
    CAD_CHECK(at(p, 0.0, 0.0) == Containment::inside);      // winding +-2
    CAD_CHECK(at(p, 0.0, 7.0) == Containment::inside);      // in the top point, winding +-1
    CAD_CHECK(at(p, 20.0, 0.0) == Containment::outside);
    CAD_CHECK(at(p, 0.0, -9.5) == Containment::outside);    // between the two lower points
  }
}

CAD_TEST(few_points) {
  const std::vector<Point2> none;
  CAD_CHECK(at(none, 0.0, 0.0) == Containment::outside);
  const std::vector<Point2> one{{1.0, 2.0}};
  CAD_CHECK(at(one, 1.0, 2.0) == Containment::boundary);
  CAD_CHECK(at(one, 1.0, 3.0) == Containment::outside);
  const std::vector<Point2> two{{0.0, 0.0}, {2.0, 2.0}};
  CAD_CHECK(at(two, 1.0, 1.0) == Containment::boundary);
  CAD_CHECK(at(two, 2.0, 2.0) == Containment::boundary);
  CAD_CHECK(at(two, 1.0, 0.5) == Containment::outside);
  CAD_CHECK(at(two, 3.0, 3.0) == Containment::outside);
}

CAD_TEST(random_simple_polygons_match_model) {
  int compared = 0;
  for (int trial = 0; trial < 400; ++trial) {
    const std::size_t n = static_cast<std::size_t>(irand(3, 12));
    const std::int64_t off = (trial % 4 == 3) ? (std::int64_t{1} << 40) : 0;  // far from the origin
    std::vector<std::int64_t> xs, ys;
    for (std::size_t k = 0; k < n; ++k) {
      xs.push_back(irand(-8, 8));
      ys.push_back(irand(-8, 8));
    }
    // Star-shape around the centroid by angle; skip lists that are not simple.
    std::vector<std::size_t> idx(n);
    for (std::size_t k = 0; k < n; ++k) idx[k] = k;
    double cx = 0.0, cy = 0.0;
    for (std::size_t k = 0; k < n; ++k) {
      cx += static_cast<double>(xs[k]);
      cy += static_cast<double>(ys[k]);
    }
    cx /= static_cast<double>(n);
    cy /= static_cast<double>(n);
    std::sort(idx.begin(), idx.end(), [&](std::size_t a, std::size_t b) {
      return std::atan2(static_cast<double>(ys[a]) - cy, static_cast<double>(xs[a]) - cx) <
             std::atan2(static_cast<double>(ys[b]) - cy, static_cast<double>(xs[b]) - cx);
    });
    std::vector<std::int64_t> px, py;
    std::vector<Point2> poly;
    for (std::size_t k : idx) {
      px.push_back(xs[k] + off);
      py.push_back(ys[k] + off);
      poly.push_back(Point2{static_cast<double>(xs[k] + off), static_cast<double>(ys[k] + off)});
    }
    if (!cm::is_simple(poly)) continue;
    for (std::int64_t qx = -9; qx <= 9; ++qx) {
      for (std::int64_t qy = -9; qy <= 9; ++qy) {
        const Point2 q{static_cast<double>(qx + off), static_cast<double>(qy + off)};
        const Containment want = model(px, py, qx + off, qy + off);
        CAD_CHECK(cm::point_in_polygon(poly, q) == want);
        ++compared;
      }
    }
  }
  CAD_CHECK(compared > 20000);
}

CAD_TEST(near_an_edge) {
  // A slanted edge with coordinates that are not exactly representable: boundary exactly when the
  // exact orientation is zero.
  const std::vector<Point2> tri{{0.1, 0.1}, {0.7, 0.3}, {0.2, 0.9}};
  const Point2 a = tri[0];
  const Point2 b = tri[1];
  int on = 0;
  for (int k = 1; k < 200; ++k) {
    const double t = static_cast<double>(k) / 200.0;
    Point2 q{a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t};
    for (int s = -2; s <= 2; ++s) {
      Point2 r = q;
      for (int i = 0; i < (s < 0 ? -s : s); ++i) r.y = std::nextafter(r.y, s < 0 ? -1.0 : 1.0);
      const int o = cm::orient2d_exact(a, b, r);
      const Containment c = cm::point_in_polygon(tri, r);
      if (o == 0) {
        CAD_CHECK(c == Containment::boundary);
        ++on;
      } else {
        // Left of a -> b is the inside of this anticlockwise triangle.
        CAD_CHECK(c == (o > 0 ? Containment::inside : Containment::outside));
      }
    }
  }
  CAD_CHECK(on >= 1);
}
