// edge_samples_test.cpp — acceptance tests for T-137: arc_segments and sample_edges in
// cad/mesh/edge_samples.hpp.
//
// - arc_segments: whole turns and quarter turns give exact counts (16 per quarter at 64 per turn), small
//   and empty sweeps give 1, the rounding margin;
// - sample_edges on the bracket's slot and a hole (add_recess, T-131): lines give their two vertex
//   points, arcs n + 1 points from v0 to v1 exactly, interior points on the circle at even parameter
//   steps, closed circles start and end at their vertex; dead edges give nothing.
#include "cad/mesh/edge_samples.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstdint>
#include <vector>

#include "cad/geom/ring2.hpp"
#include "cad/ops/prism.hpp"
#include "cad/ops/recess.hpp"
#include "cad/topo/geometry.hpp"

namespace t = cad::topo;
namespace g = cad::geom;
namespace ms = cad::mesh;
using cad::math::Point2;
using cad::math::Point3;
using cad::math::Vec2;
using cad::math::Vec3;

namespace {

bool same(Point3 a, Point3 b) { return !(a.x < b.x) && !(b.x < a.x) && !(a.y < b.y) && !(b.y < a.y) && !(a.z < b.z) && !(b.z < a.z); }

t::Body bracket_like() {
  t::Body b = cad::ops::make_prism({Point3{0.0, 0.0, 0.0}, Point3{100.0, 0.0, 0.0}, Point3{100.0, 60.0, 0.0}, Point3{0.0, 60.0, 0.0}},
                                   Vec3{0.0, 0.0, 20.0}, 1e-6)
                  .body;
  (void)cad::ops::add_recess(b, t::make_handle<t::FaceTag>(0), g::rounded_rect_ring(Point2{50.0, 30.0}, Vec2{40.0, 12.0}, 3.0).ring, 8.0);
  (void)cad::ops::add_recess(b, t::make_handle<t::FaceTag>(0), g::circle_ring(Point2{10.0, 10.0}, 2.1).ring, 10.0);
  return b;
}

}  // namespace

CAD_TEST(arc_segments) {
  CAD_CHECK(ms::kSegmentsPerTurn == 64u);
  CAD_CHECK(ms::arc_segments(g::kTwoPi, 64) == 64u);
  CAD_CHECK(ms::arc_segments(g::kQuarterTurn, 64) == 16u);
  CAD_CHECK(ms::arc_segments(2.0 * g::kQuarterTurn, 64) == 32u);
  CAD_CHECK(ms::arc_segments(3.0 * g::kQuarterTurn, 64) == 48u);
  CAD_CHECK(ms::arc_segments(g::kQuarterTurn, 4) == 1u);
  CAD_CHECK(ms::arc_segments(g::kTwoPi, 7) == 7u);
  // A quarter turn measured as (0.7 + q) - 0.7 is 16.000000000000004 steps: the 1e-9 margin keeps 16.
  CAD_CHECK(ms::arc_segments((0.7 + g::kQuarterTurn) - 0.7, 64) == 16u);
  // Really over a step: one more.
  CAD_CHECK(ms::arc_segments(g::kQuarterTurn * 1.001, 64) == 17u);
  CAD_CHECK(ms::arc_segments(1e-6, 64) == 1u);
  CAD_CHECK(ms::arc_segments(0.0, 64) == 1u);
  CAD_CHECK(ms::arc_segments(-1.0, 64) == 1u);
  CAD_CHECK(ms::arc_segments(std::nan(""), 64) == 1u);
  CAD_CHECK(ms::arc_segments(1e300, 64) == 1000000u);
}

CAD_TEST(sample_edges) {
  t::Body b = bracket_like();
  b.edges[0].alive = false;  // a dead edge gives no samples (the body need not be valid for this)
  const std::vector<std::vector<Point3>> s = ms::sample_edges(b, 64);
  CAD_REQUIRE(s.size() == b.edges.size());
  CAD_CHECK(s[0].empty());
  std::size_t lines = 0, arcs = 0, closed = 0;
  for (std::size_t i = 1; i < b.edges.size(); ++i) {
    const t::Edge& e = b.edges[i];
    if (!e.alive) {
      CAD_CHECK(s[i].empty());
      continue;
    }
    const Point3 a = t::at(b, e.v0).point, z = t::at(b, e.v1).point;
    CAD_REQUIRE(s[i].size() >= 2u);
    CAD_CHECK(same(s[i].front(), a) && same(s[i].back(), z));
    if (e.curve.kind == t::CurveKind::line) {
      ++lines;
      CAD_CHECK(s[i].size() == 2u);
      continue;
    }
    ++arcs;
    const std::uint32_t n = ms::arc_segments(e.t1 - e.t0, 64);
    CAD_CHECK(s[i].size() == n + 1u);
    if (e.v0 == e.v1) {
      ++closed;
      CAD_CHECK(n == 64u);
    } else {
      CAD_CHECK(n == 16u);
    }
    for (std::uint32_t j = 1; j < n; ++j) {
      const Point3 want = t::curve_point(b, e.curve, e.t0 + (e.t1 - e.t0) * (static_cast<double>(j) / static_cast<double>(n)));
      CAD_CHECK(same(s[i][j], want));
      const g::Circle& c = b.circles[e.curve.index];
      CAD_CHECK(std::fabs(cad::math::length(s[i][j] - c.frame.origin) - c.radius) < 1e-12);
    }
  }
  // The slot: 4 lines and 4 arcs at each level plus 8 verticals; the hole: 2 closed circles and a seam;
  // the block: 12 lines. The bridges are dead.
  CAD_CHECK(arcs == 8u + 2u && closed == 2u && lines == 11u + 8u + 8u + 1u);
  // The ends are the vertex points themselves, not the curve evaluated there: move every vertex by
  // 1e-9 (the body need not be valid) and the samples still start and end on them.
  t::Body moved = b;
  for (t::Vertex& v : moved.vertices) v.point.x += 1e-9;
  const std::vector<std::vector<Point3>> sm = ms::sample_edges(moved, 64);
  for (std::size_t i = 1; i < moved.edges.size(); ++i) {
    const t::Edge& e = moved.edges[i];
    if (!e.alive) continue;
    CAD_CHECK(same(sm[i].front(), t::at(moved, e.v0).point) && same(sm[i].back(), t::at(moved, e.v1).point));
  }
  // A coarser count gives fewer points.
  const std::vector<std::vector<Point3>> c4 = ms::sample_edges(b, 4);
  std::size_t total64 = 0, total4 = 0;
  for (std::size_t i = 0; i < s.size(); ++i) {
    total64 += s[i].size();
    total4 += c4[i].size();
  }
  CAD_CHECK(total4 < total64);
}
