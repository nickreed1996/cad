// boolean_segments_test.cpp — acceptance tests for T-114: boolean_segments in cad/ops/boolean_segments.hpp.
//
// - two boxes, one through the other: the exact list of segments (order, faces, ends);
// - random convex prisms in generic position: every crossing ends exactly two segments, each segment's
//   faces are the ones its ends lie on, its ends run along cross(na, nb), its midpoint is strictly inside
//   both faces, and the list is ordered by (fa, fb) then along the line;
// - swapping the bodies swaps fa and fb and the ends of every segment, and nothing else;
// - errors, in their order: parallel faces, two crossings at one position, an odd count.
#include "cad/ops/boolean_segments.hpp"
#include "cad_test.hpp"

#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <map>
#include <tuple>
#include <utility>
#include <vector>

#include "cad/math/point_in_polygon.hpp"
#include "cad/ops/prism.hpp"

namespace ops = cad::ops;
namespace t = cad::topo;
using cad::math::Point2;
using cad::math::Point3;
using cad::math::Vec3;
using E = ops::SegmentsError;

namespace {

const double kTol = 1e-9;

t::Body box(double x0, double y0, double z0, double x1, double y1, double z1) {
  return ops::make_prism({{x0, y0, z0}, {x1, y0, z0}, {x1, y1, z0}, {x0, y1, z0}}, Vec3{0, 0, z1 - z0}, kTol).body;
}

std::uint64_t rng_state = 0x5E6A11ULL;
double urand() {
  rng_state = rng_state * 6364136223846793005ULL + 1442695040888963407ULL;
  return static_cast<double>(rng_state >> 11) * 0x1.0p-53;
}
double grid(double v) { return std::round(v * 1024.0) / 1024.0; }

t::Body random_prism(double cx, double cy, double cz) {
  std::vector<Point3> base;
  const int n = 3 + static_cast<int>(urand() * 5.0);
  const double r = 1.0 + 2.0 * urand();
  for (int k = 0; k < n; ++k) {
    const double a = 6.283185307179586 * (static_cast<double>(k) + 0.6 * urand()) / static_cast<double>(n);
    base.push_back(Point3{grid(cx + r * std::cos(a)), grid(cy + r * std::sin(a)), grid(cz)});
  }
  const Vec3 h{grid(urand() - 0.5), grid(urand() - 0.5), grid(1.5 + 2.0 * urand())};
  return ops::make_prism(base, h, kTol).body;
}

// The two faces on either side of edge e of x.
std::pair<std::uint32_t, std::uint32_t> faces_of(const t::Body& x, t::EdgeId e) {
  const t::CoedgeId c = t::at(x, e).coedge;
  const t::CoedgeId p = t::at(x, c).partner;
  return {t::at(x, t::at(x, c).loop).face.index, t::at(x, t::at(x, p).loop).face.index};
}

// Whether q is strictly inside face f of x (one loop): its ring and q projected by dropping the axis of
// the largest normal component.
bool strictly_inside(const t::Body& x, std::uint32_t f, Point3 q) {
  const Vec3 n = x.planes[x.faces[f].surface.index].normal;
  const double ax = std::fabs(n.x), ay = std::fabs(n.y), az = std::fabs(n.z);
  const int drop = (az >= ax && az >= ay) ? 2 : (ay >= ax ? 1 : 0);
  const auto two = [drop](Point3 p) {
    return drop == 2 ? Point2{p.x, p.y} : drop == 1 ? Point2{p.x, p.z} : Point2{p.y, p.z};
  };
  std::vector<Point2> ring;
  const t::CoedgeId c0 = t::at(x, x.faces[f].first_loop).first;
  t::CoedgeId c = c0;
  do {
    ring.push_back(two(t::at(x, t::start(x, c)).point));
    c = t::at(x, c).next;
  } while (c != c0);
  return cad::math::point_in_polygon(ring, two(q)) == cad::math::Containment::inside;
}

}  // namespace

CAD_TEST(box_through_box) {
  const t::Body a = box(0, 0, 0, 4, 4, 4);
  const t::Body b = box(1, 1, -2, 3, 3, 6);
  const ops::PointsResult r = ops::boolean_points(a, b);
  CAD_REQUIRE(r.error == ops::PointsError::none && r.crossings.size() == 8u);
  // Crossing 2k + f: B's vertical edge k with A's face f (0 top, 1 bottom). B's side face 2 + j lies
  // between its vertical edges j and j + 1, so A's top meets it from crossing 2j to 2(j + 1); along
  // cross(na, nb) that runs from 2j to 2(j + 1) on the top (normal +z) and the other way on the bottom.
  const ops::SegmentsResult s = ops::boolean_segments(a, b, r.crossings);
  CAD_REQUIRE(s.error == E::none && s.segments.size() == 8u);
  const std::uint32_t want[8][4] = {{0, 2, 0, 2}, {0, 3, 2, 4}, {0, 4, 4, 6}, {0, 5, 6, 0},
                                    {1, 2, 3, 1}, {1, 3, 5, 3}, {1, 4, 7, 5}, {1, 5, 1, 7}};
  for (std::size_t i = 0; i < 8; ++i) {
    const ops::Segment& g = s.segments[i];
    CAD_CHECK(g.fa.index == want[i][0] && g.fb.index == want[i][1] && g.p0 == want[i][2] && g.p1 == want[i][3]);
  }
  // No crossings, no segments.
  const ops::SegmentsResult none = ops::boolean_segments(a, b, {});
  CAD_CHECK(none.error == E::none && none.segments.empty());
}

CAD_TEST(random_prisms) {
  int checked = 0;
  int with_segments = 0;
  for (int trial = 0; trial < 150; ++trial) {
    const t::Body a = random_prism(0, 0, 0);
    const t::Body b = random_prism(grid(2.0 * urand() - 1.0), grid(2.0 * urand() - 1.0), grid(2.0 * urand() - 1.0));
    const ops::PointsResult r = ops::boolean_points(a, b);
    if (r.error != ops::PointsError::none) continue;
    const ops::SegmentsResult s = ops::boolean_segments(a, b, r.crossings);
    CAD_REQUIRE(s.error == E::none);
    ++checked;
    with_segments += s.segments.empty() ? 0 : 1;
    std::vector<int> uses(r.crossings.size(), 0);
    for (std::size_t i = 0; i < s.segments.size(); ++i) {
      const ops::Segment& g = s.segments[i];
      CAD_REQUIRE(g.p0 < r.crossings.size() && g.p1 < r.crossings.size() && g.p0 != g.p1);
      ++uses[g.p0];
      ++uses[g.p1];
      // Each end lies on both faces: an edge of one bounding its face, crossing the other face.
      for (const std::uint32_t p : {g.p0, g.p1}) {
        const ops::Crossing& c = r.crossings[p];
        const auto ef = faces_of(c.which == 0 ? a : b, c.edge);
        const std::uint32_t own = c.which == 0 ? g.fa.index : g.fb.index;
        const std::uint32_t other = c.which == 0 ? g.fb.index : g.fa.index;
        CAD_CHECK(c.face.index == other && (ef.first == own || ef.second == own));
      }
      // Direction: p0 before p1 along cross(na, nb).
      const Vec3 d = cad::math::cross(a.planes[a.faces[g.fa.index].surface.index].normal,
                                      b.planes[b.faces[g.fb.index].surface.index].normal);
      const Point3 q0 = r.crossings[g.p0].point, q1 = r.crossings[g.p1].point;
      CAD_CHECK(cad::math::dot(q1 - q0, d) > 0.0);
      // The midpoint is strictly inside both faces (a wrong pairing puts it in a gap of one of them).
      const Point3 mid = q0 + (q1 - q0) * 0.5;
      CAD_CHECK(strictly_inside(a, g.fa.index, mid) && strictly_inside(b, g.fb.index, mid));
      // Order: (fa, fb) ascending, then along the line within one pair.
      if (i > 0) {
        const ops::Segment& h = s.segments[i - 1];
        const bool same_pair = h.fa == g.fa && h.fb == g.fb;
        CAD_CHECK(std::make_pair(h.fa.index, h.fb.index) < std::make_pair(g.fa.index, g.fb.index) ||
                  (same_pair && cad::math::dot(q0 - r.crossings[h.p1].point, d) > 0.0));
      }
    }
    // Every crossing ends exactly two segments: one per face on either side of its edge.
    for (const int u : uses) CAD_CHECK(u == 2);
    // Swapped bodies: the same segments with fa, fb swapped and p0, p1 swapped.
    const ops::PointsResult rs = ops::boolean_points(b, a);
    CAD_REQUIRE(rs.error == ops::PointsError::none && rs.crossings.size() == r.crossings.size());
    std::map<std::tuple<int, std::uint32_t, std::uint32_t>, std::uint32_t> id_of;  // (which, edge, face) in rs
    for (std::size_t i = 0; i < rs.crossings.size(); ++i)
      id_of[{rs.crossings[i].which, rs.crossings[i].edge.index, rs.crossings[i].face.index}] = static_cast<std::uint32_t>(i);
    const ops::SegmentsResult ss = ops::boolean_segments(b, a, rs.crossings);
    CAD_REQUIRE(ss.error == E::none && ss.segments.size() == s.segments.size());
    std::map<std::tuple<std::uint32_t, std::uint32_t, std::uint32_t, std::uint32_t>, int> want;
    for (const ops::Segment& g : s.segments) {
      const ops::Crossing& c0 = r.crossings[g.p0];
      const ops::Crossing& c1 = r.crossings[g.p1];
      const std::uint32_t m0 = id_of[{1 - c0.which, c0.edge.index, c0.face.index}];
      const std::uint32_t m1 = id_of[{1 - c1.which, c1.edge.index, c1.face.index}];
      ++want[{g.fb.index, g.fa.index, m1, m0}];
    }
    for (const ops::Segment& g : ss.segments) CAD_CHECK((--want[{g.fa.index, g.fb.index, g.p0, g.p1}] == 0));
  }
  CAD_CHECK(checked >= 140 && with_segments >= 60);
}

CAD_TEST(errors) {
  const t::Body a = box(0, 0, 0, 4, 4, 4);
  const t::Body b = box(1, 1, -2, 3, 3, 6);
  const ops::PointsResult r = ops::boolean_points(a, b);
  CAD_REQUIRE(r.error == ops::PointsError::none && r.crossings.size() == 8u);
  // An odd count: without crossing 0 (B's edge 4 through A's top), the pairs (0, 2) and (0, 5) have one
  // crossing each; (0, 2) comes first.
  {
    std::vector<ops::Crossing> c(r.crossings.begin() + 1, r.crossings.end());
    const ops::SegmentsResult s = ops::boolean_segments(a, b, c);
    CAD_CHECK(s.error == E::odd_count && s.fa.index == 0u && s.fb.index == 2u && s.segments.empty());
  }
  // Two crossings at one position (crossing 0 twice): reported before the odd count it also makes.
  {
    std::vector<ops::Crossing> c = r.crossings;
    c.push_back(r.crossings[0]);
    const ops::SegmentsResult s = ops::boolean_segments(a, b, c);
    CAD_CHECK(s.error == E::same_position && s.fa.index == 0u && s.fb.index == 2u && s.segments.empty());
  }
  // Parallel faces: a made-up crossing of A's edge 8 (between A's top, face 0, and face 2) with B's top
  // (face 0): the pair (0, 0) is parallel, and comes before the pair (2, 0).
  {
    std::vector<ops::Crossing> c = r.crossings;
    c.push_back(ops::Crossing{0, t::EdgeId{8}, t::FaceId{0}, Point3{2, 0, 4}, 0.5});
    const ops::SegmentsResult s = ops::boolean_segments(a, b, c);
    CAD_CHECK(s.error == E::parallel_faces && s.fa.index == 0u && s.fb.index == 0u && s.segments.empty());
  }
  // A face pair whose single crossing is not parallel: odd_count, even when a parallel pair comes later.
  {
    const ops::Crossing x{1, t::EdgeId{8}, t::FaceId{2}, Point3{2, 0, 4}, 0.5};  // B's edge 8: B faces 0, 2
    const ops::SegmentsResult s = ops::boolean_segments(a, b, {x});
    // Pairs (2, 0) and (2, 2): (2, 0) is A's front (normal -y) with B's top: not parallel, one crossing.
    CAD_CHECK(s.error == E::odd_count && s.fa.index == 2u && s.fb.index == 0u);
  }
}
