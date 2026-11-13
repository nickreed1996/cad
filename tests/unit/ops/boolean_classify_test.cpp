// boolean_classify_test.cpp — acceptance tests for T-116: classify_pieces in cad/ops/boolean_classify.hpp.
//
// - two boxes, one through the other: which pieces are inside, and three probe points bit for bit;
// - every probe equals, bit for bit, the task's formula: the centroid of the first largest ear-clip
//   triangle of the bridged piece in the face's frame, lifted back to 3D;
// - a reversed face (flipped plane, reversed = true) gives the same probes and sides;
// - a plate with a hole cut by a bar, and random convex prisms: every probe is strictly inside its piece
//   (in the face's frame), on the face's plane, and its side agrees with an exact half-space model of the
//   other (convex) body;
// - errors: a body that cannot be meshed, a piece with no interior point, a probe on the other body's
//   surface; each with the face and piece, in piece order.
#include "cad/ops/boolean_classify.hpp"
#include "cad_test.hpp"

#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "cad/math/point_in_polygon.hpp"
#include "cad/mesh/bridge_holes.hpp"
#include "cad/mesh/ear_clip.hpp"
#include "cad/math/predicates3d.hpp"
#include "cad/geom/line.hpp"
#include "cad/ops/prism.hpp"
#include "cad/ops/through_hole.hpp"

namespace ops = cad::ops;
namespace t = cad::topo;
using cad::math::Point2;
using cad::math::Point3;
using cad::math::Vec3;
using E = ops::ClassifyError;

namespace {

const double kTol = 1e-9;

bool same(double a, double b) { return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b); }

t::Body box(double x0, double y0, double z0, double x1, double y1, double z1) {
  return ops::make_prism({{x0, y0, z0}, {x1, y0, z0}, {x1, y1, z0}, {x0, y1, z0}}, Vec3{0, 0, z1 - z0}, kTol).body;
}

std::uint64_t rng_state = 0xC1A55ULL;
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

Point2 frame(const t::Body& x, std::uint32_t f, Point3 p) {
  const cad::geom::Plane& pl = x.planes[x.faces[f].surface.index];
  const double v = cad::math::dot(p - pl.origin, pl.y_dir);
  return Point2{cad::math::dot(p - pl.origin, pl.x_dir), x.faces[f].reversed ? -v : v};
}

// The probe the task's formula gives for a piece: the centroid of the first largest ear-clip triangle of
// the bridged piece in the face's frame, lifted back to 3D.
std::optional<Point3> expected_probe(const t::Body& x, std::uint32_t f, const cad::math::Piece& pc,
                                     const std::vector<Point3>& points) {
  std::vector<Point2> outer;
  for (const std::uint32_t id : pc.rings[0]) outer.push_back(frame(x, f, points[id]));
  std::vector<std::vector<Point2>> holes;
  for (std::size_t r = 1; r < pc.rings.size(); ++r) {
    holes.emplace_back();
    for (const std::uint32_t id : pc.rings[r]) holes.back().push_back(frame(x, f, points[id]));
  }
  const auto idx = cad::mesh::bridge_holes(outer, holes);
  if (!idx) return std::nullopt;
  std::vector<Point2> all = outer, ring;
  for (const auto& h : holes) all.insert(all.end(), h.begin(), h.end());
  for (const std::size_t i : *idx) ring.push_back(all[i]);
  const auto tris = cad::mesh::ear_clip(ring);
  if (!tris) return std::nullopt;
  double best = 0.0;
  std::optional<Point2> uv;
  for (const cad::mesh::TriIndex& tr : *tris) {
    const Point2 p = ring[tr.a], q = ring[tr.b], r = ring[tr.c];
    const double a2 = (q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x);
    if (a2 > best) {
      best = a2;
      uv = Point2{(p.x + q.x + r.x) / 3.0, (p.y + q.y + r.y) / 3.0};
    }
  }
  if (!uv) return std::nullopt;
  const cad::geom::Plane& pl = x.planes[x.faces[f].surface.index];
  return (pl.origin + pl.x_dir * uv->x) + pl.y_dir * (x.faces[f].reversed ? -uv->y : uv->y);
}

// Exact side of q for a convex body: outside when q is strictly beyond some face plane (orient3d against
// three vertices of the face, compared with an interior point).
bool convex_inside(const t::Body& x, Point3 q) {
  Point3 c{0, 0, 0};
  for (const t::Vertex& v : x.vertices) c = c + (v.point - Point3{0, 0, 0}) * (1.0 / static_cast<double>(x.vertices.size()));
  for (const t::Face& f : x.faces) {
    if (!f.alive) continue;
    const t::CoedgeId c0 = t::at(x, f.first_loop).first;
    const Point3 p0 = t::at(x, t::start(x, c0)).point;
    const Point3 p1 = t::at(x, t::end(x, c0)).point;
    const Point3 p2 = t::at(x, t::end(x, t::at(x, c0).next)).point;
    const int s = cad::math::orient3d(p0, p1, p2, c);
    const int o = cad::math::orient3d(p0, p1, p2, q);
    if (o != s) return false;  // beyond the plane (o == 0 never happens for the probes here)
  }
  return true;
}

struct Run {
  ops::PointsResult r;
  ops::SegmentsResult s;
  ops::PiecesResult p;
  bool ok = false;
};

Run run(const t::Body& a, const t::Body& b) {
  Run x;
  x.r = ops::boolean_points(a, b);
  if (x.r.error != ops::PointsError::none) return x;
  x.s = ops::boolean_segments(a, b, x.r.crossings);
  if (x.s.error != ops::SegmentsError::none) return x;
  x.p = ops::boolean_pieces(a, b, x.r.crossings, x.s.segments);
  x.ok = x.p.error == ops::PiecesError::none;
  return x;
}

// Probes strictly inside their pieces and on their face planes; returns the number of failed checks.
int check_probes(const t::Body& a, const t::Body& b, const ops::PiecesResult& p, const ops::ClassifyResult& c) {
  int bad = 0;
  if (c.inside.size() != p.faces.size() || c.probes.size() != p.faces.size()) return 1;
  for (std::size_t i = 0; i < p.faces.size(); ++i) {
    const ops::FacePieces& fp = p.faces[i];
    const t::Body& x = fp.which == 0 ? a : b;
    if (c.inside[i].size() != fp.pieces.size() || c.probes[i].size() != fp.pieces.size()) return bad + 1;
    const cad::geom::Plane& pl = x.planes[x.faces[fp.face.index].surface.index];
    for (std::size_t k = 0; k < fp.pieces.size(); ++k) {
      const Point3 q = c.probes[i][k];
      const std::optional<Point3> e = expected_probe(x, fp.face.index, fp.pieces[k], p.points);
      bad += (e && same(e->x, q.x) && same(e->y, q.y) && same(e->z, q.z)) ? 0 : 1;
      bad += std::fabs(cad::geom::signed_distance(pl, q)) <= 1e-12 * 16.0 ? 0 : 1;
      const Point2 q2 = frame(x, fp.face.index, q);
      for (std::size_t r = 0; r < fp.pieces[k].rings.size(); ++r) {
        std::vector<Point2> ring;
        for (const std::uint32_t id : fp.pieces[k].rings[r]) ring.push_back(frame(x, fp.face.index, p.points[id]));
        const cad::math::Containment cm = cad::math::point_in_polygon(ring, q2);
        bad += (r == 0 ? cm == cad::math::Containment::inside : cm == cad::math::Containment::outside) ? 0 : 1;
      }
    }
  }
  return bad;
}

}  // namespace

CAD_TEST(box_through_box) {
  const t::Body a = box(0, 0, 0, 4, 4, 4);
  const t::Body b = box(1, 1, -2, 3, 3, 6);
  const Run x = run(a, b);
  CAD_REQUIRE(x.ok);
  const ops::ClassifyResult c = ops::classify_pieces(a, b, x.p);
  CAD_REQUIRE(c.error == E::none);
  // A's top and bottom: the frame outside B, the square inside; A's sides outside; B's top and bottom
  // outside A; each of B's sides: the band through A inside, the bands above and below outside.
  const std::vector<std::vector<bool>> want = {{false, true}, {false, true}, {false}, {false}, {false}, {false},
                                               {false},       {false},       {false, true, false},
                                               {false, true, false},         {false, true, false},
                                               {false, true, false}};
  CAD_CHECK(c.inside == want);
  CAD_CHECK(check_probes(a, b, x.p, c) == 0);
  // The probes of A's top: centroids of the largest ear-clip triangle of each piece.
  CAD_REQUIRE(c.probes.size() == 12u && c.probes[0].size() == 2u);
  CAD_CHECK(same(c.probes[0][0].x, 2.3333333333333335) && same(c.probes[0][0].y, 0.33333333333333331) &&
            same(c.probes[0][0].z, 4.0));
  CAD_CHECK(same(c.probes[0][1].x, 1.6666666666666667) && same(c.probes[0][1].y, 1.6666666666666667) &&
            same(c.probes[0][1].z, 4.0));
  // B's side 2, the band below A: (1.6666666666666665, 1, -0.66666666666666674).
  CAD_CHECK(same(c.probes[8][2].x, 1.6666666666666665) && same(c.probes[8][2].y, 1.0) &&
            same(c.probes[8][2].z, -0.66666666666666674));
}

CAD_TEST(plate_with_hole_and_bar) {
  const t::Body a = plate();
  const t::Body b = box(5, 1, -1, 6, 9, 3);
  const Run x = run(a, b);
  CAD_REQUIRE(x.ok);
  const ops::ClassifyResult c = ops::classify_pieces(a, b, x.p);
  CAD_REQUIRE(c.error == E::none);
  CAD_CHECK(check_probes(a, b, x.p, c) == 0);
  // The plate's top: the plate around the joined hole is outside the bar, the two footprints inside.
  CAD_REQUIRE(x.p.faces[0].pieces.size() == 3u);
  int inside = 0;
  for (std::size_t k = 0; k < 3; ++k) {
    const bool foot = x.p.faces[0].pieces[k].rings.size() == 1u;
    CAD_CHECK(c.inside[0][k] == foot);
    inside += c.inside[0][k] ? 1 : 0;
  }
  CAD_CHECK(inside == 2);
  // Every piece of the bar's faces: inside exactly when its probe is in the plate's material (the
  // 10 x 10 x 2 block without the hole 3 < x, y < 7); none of the probes is on the plate's surface.
  for (std::size_t i = 0; i < x.p.faces.size(); ++i) {
    if (x.p.faces[i].which != 1) continue;
    for (std::size_t k = 0; k < x.p.faces[i].pieces.size(); ++k) {
      const Point3 q = c.probes[i][k];
      const bool in_plate = q.x > 0.0 && q.x < 10.0 && q.y > 0.0 && q.y < 10.0 && q.z > 0.0 && q.z < 2.0;
      const bool in_hole = q.x > 3.0 && q.x < 7.0 && q.y > 3.0 && q.y < 7.0;
      const bool in_material = in_plate && !in_hole;
      CAD_CHECK(c.inside[i][k] == in_material);
    }
  }
}

CAD_TEST(random_prisms) {
  int checked = 0;
  int ins = 0;
  for (int trial = 0; trial < 120; ++trial) {
    const t::Body a = random_prism(0, 0, 0);
    const t::Body b = random_prism(grid(2.0 * urand() - 1.0), grid(2.0 * urand() - 1.0), grid(2.0 * urand() - 1.0));
    const Run x = run(a, b);
    if (!x.ok) continue;
    const ops::ClassifyResult c = ops::classify_pieces(a, b, x.p);
    CAD_REQUIRE(c.error == E::none);
    ++checked;
    CAD_CHECK(check_probes(a, b, x.p, c) == 0);
    for (std::size_t i = 0; i < x.p.faces.size(); ++i) {
      const t::Body& other = x.p.faces[i].which == 0 ? b : a;
      for (std::size_t k = 0; k < c.inside[i].size(); ++k) {
        CAD_CHECK(c.inside[i][k] == convex_inside(other, c.probes[i][k]));
        ins += c.inside[i][k] ? 1 : 0;
      }
    }
  }
  CAD_CHECK(checked >= 110 && ins >= 100);
}

CAD_TEST(reversed_face) {
  // A's top on the flipped plane, marked reversed: the same face, so the same probes, bit for bit, and the
  // same sides.
  const t::Body a = box(0, 0, 0, 4, 4, 4);
  const t::Body b = box(1, 1, -2, 3, 3, 6);
  const Run x = run(a, b);
  CAD_REQUIRE(x.ok);
  const ops::ClassifyResult c = ops::classify_pieces(a, b, x.p);
  t::Body ar = a;
  const cad::geom::Plane pl = a.planes[a.faces[0].surface.index];
  ar.faces[0].surface = t::add_surface(ar, *cad::geom::make_plane(pl.origin, -pl.normal, pl.x_dir, 0.0));
  ar.faces[0].reversed = true;
  const ops::ClassifyResult d = ops::classify_pieces(ar, b, x.p);
  CAD_REQUIRE(c.error == E::none && d.error == E::none);
  CAD_CHECK(d.inside == c.inside);
  CAD_CHECK(check_probes(ar, b, x.p, d) == 0);
  for (std::size_t k = 0; k < 2; ++k)
    CAD_CHECK(same(d.probes[0][k].x, c.probes[0][k].x) && same(d.probes[0][k].y, c.probes[0][k].y) &&
              same(d.probes[0][k].z, c.probes[0][k].z));
}

CAD_TEST(errors) {
  const t::Body a = box(0, 0, 0, 4, 4, 4);
  const t::Body b = box(1, 1, -2, 3, 3, 6);
  const Run x = run(a, b);
  CAD_REQUIRE(x.ok);
  // A body that cannot be meshed: a, then b.
  {
    t::Body bb = b;
    bb.faces[2].surface = t::SurfaceRef{};
    const ops::ClassifyResult c = ops::classify_pieces(a, bb, x.p);
    CAD_CHECK(c.error == E::mesh_failed && c.which == 1u && c.face.index == 2u && c.inside.empty());
    const ops::ClassifyResult d = ops::classify_pieces(bb, bb, x.p);
    CAD_CHECK(d.error == E::mesh_failed && d.which == 0u && d.face.index == 2u);
  }
  // Two boxes touching at x = 4, and a made-up piece list: A's right side (face 3) whole, preceded by
  // A's top (face 0) whole. The top's probe is outside B; the side's probe lies on B's left side.
  {
    const t::Body bt = box(4, 0, 0, 8, 4, 4);
    ops::PiecesResult p;
    for (const t::Vertex& v : a.vertices) p.points.push_back(v.point);
    for (const t::Vertex& v : bt.vertices) p.points.push_back(v.point);
    p.faces.push_back(ops::FacePieces{0, t::FaceId{0}, {cad::math::Piece{{{7, 4, 5, 6}}}}});
    p.faces.push_back(ops::FacePieces{0, t::FaceId{3}, {cad::math::Piece{{{6, 5, 1, 2}}}}});
    const ops::ClassifyResult c = ops::classify_pieces(a, bt, p);
    CAD_CHECK(c.error == E::on_boundary && c.which == 0u && c.face.index == 3u && c.piece == 0u && c.inside.empty());
    // A piece with no interior point (three points on one line) before it: reported first, with its index.
    p.faces[0].pieces.push_back(cad::math::Piece{{{4, 5, 4}}});
    p.points.push_back(Point3{2, 0, 4});  // id 16, between vertices 4 (0, 0, 4) and 5 (4, 0, 4)
    p.faces[0].pieces.back().rings[0] = {4, 16, 5};
    const ops::ClassifyResult d = ops::classify_pieces(a, bt, p);
    CAD_CHECK(d.error == E::no_interior_point && d.which == 0u && d.face.index == 0u && d.piece == 1u);
  }
}
