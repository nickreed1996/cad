// split_polygon_test.cpp — acceptance tests for T-110: split_polygon in cad/math/split_polygon.hpp.
//
// - exact output for small cases: a square cut by one chord, a bent chord through an interior point, a
//   closed loop of segments inside (a piece with a hole and the inner piece), a hole connected by one
//   segment (a keyhole ring) and by two (two pieces), nested loops (innermost container), untouched
//   holes, pieces and holes in discovery order;
// - random squares cut by k non-crossing chords: k + 1 pieces, areas sum to the square's, every ring
//   edge used once and every segment once in each direction, outer rings anticlockwise;
// - errors: bad ids, a dangling segment end, a hole with no container.
#include "cad/math/split_polygon.hpp"
#include "cad_test.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <map>
#include <utility>
#include <vector>

namespace cm = cad::math;
using cm::Point2;
using cm::SplitError;
using Ring = std::vector<std::uint32_t>;
using Seg = std::array<std::uint32_t, 2>;
using Rings = std::vector<Ring>;

namespace {

bool is_piece(const cm::Piece& p, const Rings& want) { return p.rings == want; }

double area2(const std::vector<Point2>& pts, const Ring& r) {
  double a = 0.0;
  for (std::size_t k = 0; k < r.size(); ++k) {
    const Point2 u = pts[r[k]];
    const Point2 v = pts[r[(k + 1) % r.size()]];
    a += u.x * v.y - v.x * u.y;
  }
  return a;
}

std::uint64_t rng_state = 0x5B117ULL;
std::uint32_t rnd(std::uint32_t n) {
  rng_state = rng_state * 6364136223846793005ULL + 1442695040888963407ULL;
  return static_cast<std::uint32_t>((rng_state >> 33) % n);
}

}  // namespace

CAD_TEST(one_chord) {
  const std::vector<Point2> pts{{0, 0}, {4, 0}, {4, 4}, {0, 4}, {2, 0}, {2, 4}};
  const cm::SplitResult r = cm::split_polygon(pts, {{0, 4, 1, 2, 5, 3}}, {Seg{4, 5}});
  CAD_REQUIRE(r.error == SplitError::none);
  CAD_REQUIRE(r.pieces.size() == 2u);
  CAD_CHECK(is_piece(r.pieces[0], {{0, 4, 5, 3}}));
  CAD_CHECK(is_piece(r.pieces[1], {{4, 1, 2, 5}}));
  // The segment given the other way round gives the same pieces.
  const cm::SplitResult s = cm::split_polygon(pts, {{0, 4, 1, 2, 5, 3}}, {Seg{5, 4}});
  CAD_REQUIRE(s.error == SplitError::none && s.pieces.size() == 2u);
  CAD_CHECK(is_piece(s.pieces[0], {{0, 4, 5, 3}}) && is_piece(s.pieces[1], {{4, 1, 2, 5}}));
  // No segments: the polygon itself.
  const cm::SplitResult n = cm::split_polygon(pts, {{0, 4, 1, 2, 5, 3}}, {});
  CAD_REQUIRE(n.error == SplitError::none && n.pieces.size() == 1u);
  CAD_CHECK(is_piece(n.pieces[0], {{0, 4, 1, 2, 5, 3}}));
}

CAD_TEST(bent_chord) {
  // From (2, 0) up to an interior point (3, 2), then to (2, 4).
  const std::vector<Point2> pts{{0, 0}, {4, 0}, {4, 4}, {0, 4}, {2, 0}, {2, 4}, {3, 2}};
  const cm::SplitResult r = cm::split_polygon(pts, {{0, 4, 1, 2, 5, 3}}, {Seg{4, 6}, Seg{6, 5}});
  CAD_REQUIRE(r.error == SplitError::none && r.pieces.size() == 2u);
  CAD_CHECK(is_piece(r.pieces[0], {{0, 4, 6, 5, 3}}));
  CAD_CHECK(is_piece(r.pieces[1], {{4, 1, 2, 5, 6}}));
}

CAD_TEST(closed_loop_inside) {
  const std::vector<Point2> pts{{0, 0}, {10, 0}, {10, 10}, {0, 10}, {3, 3}, {7, 3}, {5, 7}};
  const cm::SplitResult r = cm::split_polygon(pts, {{0, 1, 2, 3}}, {Seg{4, 5}, Seg{5, 6}, Seg{6, 4}});
  CAD_REQUIRE(r.error == SplitError::none && r.pieces.size() == 2u);
  CAD_CHECK(is_piece(r.pieces[0], {{0, 1, 2, 3}, {5, 4, 6}}));
  CAD_CHECK(is_piece(r.pieces[1], {{4, 5, 6}}));
}

CAD_TEST(holes) {
  // Outer 0..3, a hole 4..7 given clockwise.
  const std::vector<Point2> pts{{0, 0}, {10, 0}, {10, 10}, {0, 10}, {3, 3}, {3, 7}, {7, 7}, {7, 3}};
  // Untouched hole.
  const cm::SplitResult u = cm::split_polygon(pts, {{0, 1, 2, 3}, {4, 5, 6, 7}}, {});
  CAD_REQUIRE(u.error == SplitError::none && u.pieces.size() == 1u);
  CAD_CHECK(is_piece(u.pieces[0], {{0, 1, 2, 3}, {4, 5, 6, 7}}));
  // One segment from the outer ring to the hole: one piece, a keyhole ring visiting 0 and 4 twice.
  const cm::SplitResult k = cm::split_polygon(pts, {{0, 1, 2, 3}, {4, 5, 6, 7}}, {Seg{0, 4}});
  CAD_REQUIRE(k.error == SplitError::none && k.pieces.size() == 1u);
  CAD_CHECK(is_piece(k.pieces[0], {{0, 1, 2, 3, 0, 4, 5, 6, 7, 4}}));
  // Two segments (corner 0 to 4, corner 2 to 6): two pieces.
  const cm::SplitResult two = cm::split_polygon(pts, {{0, 1, 2, 3}, {4, 5, 6, 7}}, {Seg{0, 4}, Seg{2, 6}});
  CAD_REQUIRE(two.error == SplitError::none && two.pieces.size() == 2u);
  CAD_CHECK(is_piece(two.pieces[0], {{0, 1, 2, 6, 7, 4}}));
  CAD_CHECK(is_piece(two.pieces[1], {{2, 3, 0, 4, 5, 6}}));
  // A segment loop elsewhere leaves the hole with the outer piece.
  std::vector<Point2> more = pts;
  more.push_back({8, 1});
  more.push_back({9, 1});
  more.push_back({9, 2});
  const cm::SplitResult l = cm::split_polygon(more, {{0, 1, 2, 3}, {4, 5, 6, 7}}, {Seg{8, 9}, Seg{9, 10}, Seg{10, 8}});
  CAD_REQUIRE(l.error == SplitError::none && l.pieces.size() == 2u);
  CAD_CHECK(is_piece(l.pieces[0], {{0, 1, 2, 3}, {4, 5, 6, 7}, {9, 8, 10}}));
  CAD_CHECK(is_piece(l.pieces[1], {{8, 9, 10}}));
}

CAD_TEST(nested_loops) {
  const std::vector<Point2> pts{{0, 0}, {20, 0}, {20, 20}, {0, 20}, {2, 2}, {18, 2}, {18, 18}, {2, 18},
                                {8, 8}, {12, 8}, {10, 12}};
  // The inner loop's segments first, so its cycles are found before the middle loop's.
  const cm::SplitResult r = cm::split_polygon(
      pts, {{0, 1, 2, 3}},
      {Seg{8, 9}, Seg{9, 10}, Seg{10, 8}, Seg{4, 5}, Seg{5, 6}, Seg{6, 7}, Seg{7, 4}});
  CAD_REQUIRE(r.error == SplitError::none && r.pieces.size() == 3u);
  CAD_CHECK(is_piece(r.pieces[0], {{0, 1, 2, 3}, {5, 4, 7, 6}}));
  CAD_CHECK(is_piece(r.pieces[1], {{8, 9, 10}}));
  CAD_CHECK(is_piece(r.pieces[2], {{4, 5, 6, 7}, {9, 8, 10}}));
}

CAD_TEST(random_chords) {
  for (int trial = 0; trial < 200; ++trial) {
    const std::uint32_t k = 1 + rnd(8);
    // Distinct sorted feet on the bottom and tops on the top, strictly inside (1 .. 99).
    std::vector<std::uint32_t> xs, ys;
    while (xs.size() < k) {
      const std::uint32_t x = 1 + rnd(99);
      if (std::find(xs.begin(), xs.end(), x) == xs.end()) xs.push_back(x);
    }
    while (ys.size() < k) {
      const std::uint32_t y = 1 + rnd(99);
      if (std::find(ys.begin(), ys.end(), y) == ys.end()) ys.push_back(y);
    }
    std::sort(xs.begin(), xs.end());
    std::sort(ys.begin(), ys.end());
    std::vector<Point2> pts{{0, 0}, {100, 0}, {100, 100}, {0, 100}};
    Ring ring{0};
    std::vector<std::uint32_t> bottom, top;
    for (std::uint32_t i = 0; i < k; ++i) {
      bottom.push_back(static_cast<std::uint32_t>(pts.size()));
      pts.push_back(Point2{static_cast<double>(xs[i]), 0.0});
    }
    for (std::uint32_t i = 0; i < k; ++i) {
      top.push_back(static_cast<std::uint32_t>(pts.size()));
      pts.push_back(Point2{static_cast<double>(ys[i]), 100.0});
    }
    for (std::uint32_t b : bottom) ring.push_back(b);
    ring.push_back(1);
    ring.push_back(2);
    for (std::uint32_t i = k; i-- > 0;) ring.push_back(top[i]);
    ring.push_back(3);
    std::vector<Seg> segs;
    for (std::uint32_t i = 0; i < k; ++i) segs.push_back(rnd(2) == 0 ? Seg{bottom[i], top[i]} : Seg{top[i], bottom[i]});
    const cm::SplitResult r = cm::split_polygon(pts, {ring}, segs);
    CAD_REQUIRE(r.error == SplitError::none);
    CAD_REQUIRE(r.pieces.size() == k + 1);
    double total = 0.0;
    std::map<std::pair<std::uint32_t, std::uint32_t>, int> uses;
    for (const cm::Piece& p : r.pieces) {
      CAD_REQUIRE(p.rings.size() == 1u);
      const double a = area2(pts, p.rings[0]);
      CAD_CHECK(a > 0.0);
      total += a;
      for (std::size_t i = 0; i < p.rings[0].size(); ++i)
        ++uses[{p.rings[0][i], p.rings[0][(i + 1) % p.rings[0].size()]}];
    }
    CAD_CHECK(!(total < 20000.0) && !(total > 20000.0));  // exact: integer coordinates
    for (std::size_t i = 0; i < ring.size(); ++i) CAD_CHECK((uses[{ring[i], ring[(i + 1) % ring.size()]}]) == 1);
    for (const Seg& s : segs) CAD_CHECK((uses[{s[0], s[1]}]) == 1 && (uses[{s[1], s[0]}]) == 1);
  }
}

CAD_TEST(errors) {
  const std::vector<Point2> pts{{0, 0}, {4, 0}, {4, 4}, {0, 4}, {2, 2}};
  CAD_CHECK(cm::split_polygon(pts, {{0, 1, 9, 3}}, {}).error == SplitError::bad_id);
  CAD_CHECK(cm::split_polygon(pts, {{0, 1, 9, 3}}, {}).at == 9u);
  const cm::SplitResult bs = cm::split_polygon(pts, {{0, 1, 2, 3}}, {Seg{0, 7}});
  CAD_CHECK(bs.error == SplitError::bad_id && bs.at == 7u && bs.pieces.empty());
  // A segment from a corner to an interior point that goes nowhere.
  const cm::SplitResult d = cm::split_polygon(pts, {{0, 1, 2, 3}}, {Seg{0, 4}});
  CAD_CHECK(d.error == SplitError::dangling && d.at == 4u && d.pieces.empty());
  // A "hole" ring outside the outer ring.
  const std::vector<Point2> far{{0, 0}, {4, 0}, {4, 4}, {0, 4}, {10, 10}, {10, 12}, {12, 12}, {12, 10}};
  const cm::SplitResult o = cm::split_polygon(far, {{0, 1, 2, 3}, {4, 5, 6, 7}}, {});
  CAD_CHECK(o.error == SplitError::orphan_hole && o.at == 4u && o.pieces.empty());
}
