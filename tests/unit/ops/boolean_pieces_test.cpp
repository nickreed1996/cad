// boolean_pieces_test.cpp — acceptance tests for T-115: boolean_pieces in cad/ops/boolean_pieces.hpp.
//
// - two boxes, one through the other: the exact point table and pieces of every face;
// - a plate with a through hole cut by a bar, and random convex prisms: per face the pieces' areas add up
//   to the face's area, every outer ring runs anticlockwise and every hole clockwise in the face's frame,
//   every segment on a face is an edge of its pieces in both directions, and per body the pieces' directed
//   edges pair up (each used once, its reverse once): the pieces still close the body's surface;
// - a reversed face (flipped plane, reversed = true) gives the same pieces;
// - errors: two crossings at one t on an edge (checked before any face is split), and a split failure
//   with the face and split_polygon's reason.
#include "cad/ops/boolean_pieces.hpp"
#include "cad_test.hpp"

#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <utility>
#include <vector>

#include "cad/geom/line.hpp"
#include "cad/geom/plane.hpp"
#include "cad/ops/prism.hpp"
#include "cad/ops/through_hole.hpp"

namespace ops = cad::ops;
namespace t = cad::topo;
using cad::math::Point2;
using cad::math::Point3;
using cad::math::Vec3;
using E = ops::PiecesError;
using Rings = std::vector<std::vector<std::uint32_t>>;

namespace {

const double kTol = 1e-9;

bool same(double a, double b) { return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b); }

t::Body box(double x0, double y0, double z0, double x1, double y1, double z1) {
  return ops::make_prism({{x0, y0, z0}, {x1, y0, z0}, {x1, y1, z0}, {x0, y1, z0}}, Vec3{0, 0, z1 - z0}, kTol).body;
}

std::uint64_t rng_state = 0x91EC35ULL;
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

// A 10 x 10 x 2 plate with a 4 x 4 square through hole, with planes and lines on the hole's entities.
t::Body plate() {
  const ops::PrismBuild pb = ops::make_prism({{0, 0, 0}, {10, 0, 0}, {10, 10, 0}, {0, 10, 0}}, Vec3{0, 0, 2}, kTol);
  t::Body b = pb.body;
  const std::optional<ops::ThroughHole> th =
      ops::add_through_hole(b, t::FaceId{0}, t::FaceId{1}, {{3, 3, 2}, {7, 3, 2}, {7, 7, 2}, {3, 7, 2}}, Vec3{0, 0, -2});
  for (std::size_t f = th->first_side.index; f < th->first_side.index + 4u; ++f) {
    const t::CoedgeId c = t::at(b, b.faces[f].first_loop).first;
    const Point3 p0 = t::at(b, t::start(b, c)).point;
    const Point3 p1 = t::at(b, t::end(b, c)).point;
    const Point3 p2 = t::at(b, t::end(b, t::at(b, c).next)).point;
    b.faces[f].surface = t::add_surface(b, *cad::geom::make_plane(p0, cad::math::cross(p1 - p0, p2 - p1), p1 - p0, 0.0));
  }
  for (t::Edge& e : b.edges) {
    if (!e.alive || e.curve.kind != t::CurveKind::none) continue;
    const Point3 a = t::at(b, e.v0).point;
    const Point3 z = t::at(b, e.v1).point;
    e.curve = t::add_curve(b, *cad::geom::line_through(a, z, 0.0));
    e.t0 = 0.0;
    e.t1 = cad::math::length(z - a);
  }
  return b;
}

// p in face f's frame: (dot(p - o, x), dot(p - o, y)), v negated for a reversed face.
Point2 frame(const t::Body& x, std::uint32_t f, Point3 p) {
  const cad::geom::Plane& pl = x.planes[x.faces[f].surface.index];
  const double v = cad::math::dot(p - pl.origin, pl.y_dir);
  return Point2{cad::math::dot(p - pl.origin, pl.x_dir), x.faces[f].reversed ? -v : v};
}

double ring_area(const std::vector<Point2>& r) {
  double s = 0.0;
  for (std::size_t k = 0; k < r.size(); ++k) {
    const Point2 p = r[k], q = r[(k + 1) % r.size()];
    s += p.x * q.y - q.x * p.y;
  }
  return s / 2.0;
}

// The invariants every result must have; returns the number of failed checks.
int check_invariants(const t::Body& a, const t::Body& b, const ops::PointsResult& r, const ops::SegmentsResult& s,
                     const ops::PiecesResult& p) {
  int bad = 0;
  const auto fail = [&bad](bool ok) { bad += ok ? 0 : 1; };
  const std::size_t na = a.vertices.size(), nb = b.vertices.size();
  fail(p.points.size() == na + nb + r.crossings.size());
  std::map<std::pair<std::uint32_t, std::uint32_t>, int> directed[2];
  std::size_t fi = 0;
  for (std::uint8_t w = 0; w < 2; ++w) {
    const t::Body& x = w == 0 ? a : b;
    for (std::uint32_t f = 0; f < x.faces.size(); ++f) {
      if (!x.faces[f].alive) continue;
      if (fi >= p.faces.size()) return bad + 1;
      const ops::FacePieces& fp = p.faces[fi++];
      fail(fp.which == w && fp.face.index == f && !fp.pieces.empty());
      // Face area from its own loops.
      double face_area = 0.0;
      for (t::LoopId l = x.faces[f].first_loop; l.valid(); l = t::at(x, l).next) {
        std::vector<Point2> ring;
        const t::CoedgeId c0 = t::at(x, l).first;
        t::CoedgeId c = c0;
        do {
          ring.push_back(frame(x, f, t::at(x, t::start(x, c)).point));
          c = t::at(x, c).next;
        } while (c != c0);
        face_area += ring_area(ring);
      }
      double pieces_area = 0.0;
      std::map<std::pair<std::uint32_t, std::uint32_t>, int> here;
      for (const cad::math::Piece& pc : fp.pieces) {
        for (std::size_t k = 0; k < pc.rings.size(); ++k) {
          std::vector<Point2> ring;
          for (const std::uint32_t id : pc.rings[k]) {
            if (id >= p.points.size()) return bad + 1;
            ring.push_back(frame(x, f, p.points[id]));
          }
          const double ar = ring_area(ring);
          fail(k == 0 ? ar > 0.0 : ar < 0.0);
          pieces_area += ar;
          for (std::size_t j = 0; j < pc.rings[k].size(); ++j) {
            const std::pair<std::uint32_t, std::uint32_t> e{pc.rings[k][j], pc.rings[k][(j + 1) % pc.rings[k].size()]};
            ++directed[w][e];
            ++here[e];
          }
        }
      }
      fail(std::fabs(pieces_area - face_area) <= 1e-9 * (1.0 + std::fabs(face_area)));
      // Every segment on this face is an edge of its pieces both ways.
      for (const ops::Segment& g : s.segments) {
        if ((w == 0 ? g.fa.index : g.fb.index) != f) continue;
        const std::uint32_t u = static_cast<std::uint32_t>(na + nb) + g.p0;
        const std::uint32_t v = static_cast<std::uint32_t>(na + nb) + g.p1;
        fail(here[{u, v}] == 1 && here[{v, u}] == 1);
      }
    }
  }
  fail(fi == p.faces.size());
  // Per body, each directed edge once and its reverse once.
  for (int w = 0; w < 2; ++w)
    for (const auto& [e, n] : directed[w]) {
      const auto it = directed[w].find({e.second, e.first});
      fail(n == 1 && it != directed[w].end() && it->second == 1);
    }
  return bad;
}

}  // namespace

CAD_TEST(box_through_box) {
  const t::Body a = box(0, 0, 0, 4, 4, 4);
  const t::Body b = box(1, 1, -2, 3, 3, 6);
  const ops::PointsResult r = ops::boolean_points(a, b);
  CAD_REQUIRE(r.error == ops::PointsError::none && r.crossings.size() == 8u);
  const ops::SegmentsResult s = ops::boolean_segments(a, b, r.crossings);
  CAD_REQUIRE(s.error == ops::SegmentsError::none);
  const ops::PiecesResult p = ops::boolean_pieces(a, b, r.crossings, s.segments);
  CAD_REQUIRE(p.error == E::none);
  // Points: A's 8 vertices (ids 0 .. 7), B's 8 (8 .. 15), then the 8 crossings (16 .. 23), bit for bit.
  CAD_REQUIRE(p.points.size() == 24u);
  for (std::size_t k = 0; k < 8; ++k) {
    CAD_CHECK(same(p.points[k].z, a.vertices[k].point.z) && same(p.points[8 + k].x, b.vertices[k].point.x));
    CAD_CHECK(same(p.points[16 + k].x, r.crossings[k].point.x) && same(p.points[16 + k].z, r.crossings[k].point.z));
  }
  // Pieces of every face: A's top (0) and bottom (1) are cut into a frame around a square hole and the
  // square; A's sides are whole; B's top and bottom are whole; each of B's sides is cut into three bands.
  const std::vector<std::vector<Rings>> want = {
      {{{7, 4, 5, 6}, {18, 16, 22, 20}}, {{16, 18, 20, 22}}},
      {{{0, 3, 2, 1}, {17, 19, 21, 23}}, {{19, 17, 23, 21}}},
      {{{5, 4, 0, 1}}},
      {{{6, 5, 1, 2}}},
      {{{7, 6, 2, 3}}},
      {{{4, 7, 3, 0}}},
      {{{15, 12, 13, 14}}},
      {{{8, 11, 10, 9}}},
      {{{13, 12, 16, 18}}, {{16, 17, 19, 18}}, {{17, 8, 9, 19}}},
      {{{14, 13, 18, 20}}, {{18, 19, 21, 20}}, {{19, 9, 10, 21}}},
      {{{15, 14, 20, 22}}, {{20, 21, 23, 22}}, {{21, 10, 11, 23}}},
      {{{12, 15, 22, 16}}, {{22, 23, 17, 16}}, {{23, 11, 8, 17}}},
  };
  CAD_REQUIRE(p.faces.size() == 12u);
  for (std::size_t i = 0; i < 12; ++i) {
    const ops::FacePieces& fp = p.faces[i];
    CAD_CHECK(fp.which == (i < 6 ? 0u : 1u) && fp.face.index == i % 6);
    CAD_REQUIRE(fp.pieces.size() == want[i].size());
    for (std::size_t k = 0; k < want[i].size(); ++k) CAD_CHECK(fp.pieces[k].rings == want[i][k]);
  }
  CAD_CHECK(check_invariants(a, b, r, s, p) == 0);
}

CAD_TEST(plate_with_hole_and_bar) {
  // A bar through the plate across its hole: its vertical edges cross the plate's top and bottom, and
  // the hole's top and bottom edges at y = 3 and y = 7 cross the bar's sides x = 5 and x = 6, so the
  // cuts on the top and bottom faces end on the hole loop.
  const t::Body a = plate();
  const t::Body b = box(5, 1, -1, 6, 9, 3);
  const ops::PointsResult r = ops::boolean_points(a, b);
  CAD_REQUIRE(r.error == ops::PointsError::none && !r.crossings.empty());
  const ops::SegmentsResult s = ops::boolean_segments(a, b, r.crossings);
  CAD_REQUIRE(s.error == ops::SegmentsError::none);
  const ops::PiecesResult p = ops::boolean_pieces(a, b, r.crossings, s.segments);
  CAD_REQUIRE(p.error == E::none);
  CAD_CHECK(check_invariants(a, b, r, s, p) == 0);
  // The plate's top (face 0, with the hole loop) loses the bar's two footprints [5, 6] x [1, 3] and
  // [5, 6] x [7, 9], which touch the hole: 3 pieces, the plate around one hole (the square hole joined to
  // both footprints) and the two footprints, each 1 x 2.
  CAD_REQUIRE(p.faces[0].which == 0u && p.faces[0].face.index == 0u);
  CAD_REQUIRE(p.faces[0].pieces.size() == 3u);
  int with_hole = 0, footprints = 0;
  for (const cad::math::Piece& pc : p.faces[0].pieces) {
    if (pc.rings.size() == 2u) {
      ++with_hole;
      CAD_CHECK(pc.rings[1].size() == 12u);  // the hole's 4 corners and the footprints' 8 corners
    } else {
      std::vector<Point2> ring;
      for (const std::uint32_t id : pc.rings[0]) ring.push_back(frame(a, 0, p.points[id]));
      footprints += (pc.rings.size() == 1u && std::fabs(ring_area(ring) - 2.0) <= 1e-12) ? 1 : 0;
    }
  }
  CAD_CHECK(with_hole == 1 && footprints == 2);
}

CAD_TEST(random_prisms) {
  int checked = 0;
  int cut = 0;
  for (int trial = 0; trial < 120; ++trial) {
    const t::Body a = random_prism(0, 0, 0);
    const t::Body b = random_prism(grid(2.0 * urand() - 1.0), grid(2.0 * urand() - 1.0), grid(2.0 * urand() - 1.0));
    const ops::PointsResult r = ops::boolean_points(a, b);
    if (r.error != ops::PointsError::none) continue;
    const ops::SegmentsResult s = ops::boolean_segments(a, b, r.crossings);
    CAD_REQUIRE(s.error == ops::SegmentsError::none);
    const ops::PiecesResult p = ops::boolean_pieces(a, b, r.crossings, s.segments);
    CAD_REQUIRE(p.error == E::none);
    ++checked;
    cut += s.segments.empty() ? 0 : 1;
    CAD_CHECK(check_invariants(a, b, r, s, p) == 0);
  }
  CAD_CHECK(checked >= 110 && cut >= 50);
}

CAD_TEST(reversed_face) {
  const t::Body a = box(0, 0, 0, 4, 4, 4);
  const t::Body b = box(1, 1, -2, 3, 3, 6);
  const ops::PointsResult r = ops::boolean_points(a, b);
  const ops::SegmentsResult s = ops::boolean_segments(a, b, r.crossings);
  CAD_REQUIRE(r.error == ops::PointsError::none && s.error == ops::SegmentsError::none);
  const ops::PiecesResult p = ops::boolean_pieces(a, b, r.crossings, s.segments);
  CAD_REQUIRE(p.error == E::none);
  // A's top on the flipped plane, marked reversed: the same face, so the same pieces.
  t::Body ar = a;
  const cad::geom::Plane pl = a.planes[a.faces[0].surface.index];
  ar.faces[0].surface = t::add_surface(ar, *cad::geom::make_plane(pl.origin, -pl.normal, pl.x_dir, 0.0));
  ar.faces[0].reversed = true;
  const ops::PiecesResult q = ops::boolean_pieces(ar, b, r.crossings, s.segments);
  CAD_REQUIRE(q.error == E::none && q.faces.size() == p.faces.size());
  for (std::size_t i = 0; i < p.faces.size(); ++i) {
    CAD_REQUIRE(q.faces[i].pieces.size() == p.faces[i].pieces.size());
    for (std::size_t k = 0; k < p.faces[i].pieces.size(); ++k) CAD_CHECK(q.faces[i].pieces[k].rings == p.faces[i].pieces[k].rings);
  }
}

CAD_TEST(errors) {
  const t::Body a = box(0, 0, 0, 4, 4, 4);
  const t::Body b = box(1, 1, -2, 3, 3, 6);
  const ops::PointsResult r = ops::boolean_points(a, b);
  const ops::SegmentsResult s = ops::boolean_segments(a, b, r.crossings);
  CAD_REQUIRE(r.error == ops::PointsError::none && s.error == ops::SegmentsError::none);
  // A split failure: only the first segment on A's top (from crossing 0 to crossing 2, both inside the
  // face) leaves a dangling cut.
  {
    const ops::PiecesResult p = ops::boolean_pieces(a, b, r.crossings, {s.segments[0]});
    CAD_CHECK(p.error == E::split_failed && p.which == 0u && p.face.index == 0u &&
              p.split == cad::math::SplitError::dangling && p.faces.empty());
  }
  // Two crossings at one t on B's edge 4: reported before any face is split, even with the dangling cut.
  {
    std::vector<ops::Crossing> c = r.crossings;
    c.push_back(r.crossings[0]);
    const ops::PiecesResult p = ops::boolean_pieces(a, b, c, {s.segments[0]});
    CAD_CHECK(p.error == E::same_t && p.which == 1u && p.edge.index == 4u && p.faces.empty());
  }
  // A face of b split wrongly: the segments of B's side 2 only, cut to a dangling one.
  {
    std::vector<ops::Segment> g = s.segments;
    g.erase(g.begin() + 4);  // (A face 1, B face 2): B's side 2 keeps one cut, A's bottom is left open too
    const ops::PiecesResult p = ops::boolean_pieces(a, b, r.crossings, g);
    CAD_CHECK(p.error == E::split_failed && p.which == 0u && p.face.index == 1u && p.split == cad::math::SplitError::dangling);
  }
}
