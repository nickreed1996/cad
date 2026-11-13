// recess_test.cpp — acceptance tests for T-131: add_recess in cad/ops/recess.hpp.
//
// - bracket_slot: the cable_slot (rounded rectangle 40 x 12 at (50, 30), r 3) 8 deep in the top of the
//   100 x 60 x 20 block: no topological or geometric defect, every surface and curve as the contract
//   fixes it, every loop oriented (sampled along its curves) and every wall facing the recess;
// - hole: one circle (m = 1): the closed edges' frames and ranges, the seam, the orientation;
// - slot_and_holes: the bracket's slot and four holes in the same face, then a hole in the slot floor;
// - other_faces: recesses into the bottom and a side face (frames not aligned with the part axes);
// - failures_change_nothing: each error, in order, body unchanged.
#include "cad/ops/recess.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <string>
#include <vector>

#include "cad/geom/circle.hpp"
#include "cad/geom/cylinder.hpp"
#include "cad/geom/plane.hpp"
#include "cad/geom/ring2.hpp"
#include "cad/math/vec3.hpp"
#include "cad/ops/prism.hpp"
#include "cad/topo/geometry.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"

namespace t = cad::topo;
namespace g = cad::geom;
namespace ops = cad::ops;
using cad::math::Point2;
using cad::math::Point3;
using cad::math::Vec2;
using cad::math::Vec3;

namespace {

constexpr double kQ = g::kQuarterTurn;

bool same(double a, double b) { return !(a < b) && !(b < a); }
bool near(double a, double b, double tol = 1e-9) { return std::fabs(a - b) <= tol; }
bool near3(Point3 a, Point3 b, double tol = 1e-9) { return cad::math::length(a - b) <= tol; }
bool near3(Vec3 a, Vec3 b, double tol = 1e-12) { return cad::math::length(a - b) <= tol; }

t::Body block() {
  return ops::make_prism({Point3{0.0, 0.0, 0.0}, Point3{100.0, 0.0, 0.0}, Point3{100.0, 60.0, 0.0}, Point3{0.0, 60.0, 0.0}},
                         Vec3{0.0, 0.0, 20.0}, 1e-6)
      .body;
}

g::Ring slot_ring() { return g::rounded_rect_ring(Point2{50.0, 30.0}, Vec2{40.0, 12.0}, 3.0).ring; }
g::Ring hole_ring(double x, double y) { return g::circle_ring(Point2{x, y}, 2.1).ring; }

bool valid(const t::Body& b) {
  std::vector<t::Defect> d = t::check_topology(b);
  if (d.empty()) d = t::check_geometry(b);
  if (!d.empty())
    std::printf("  %zu defects, first code %d kind %d index %u\n", d.size(), static_cast<int>(d[0].code),
                static_cast<int>(d[0].kind), d[0].index);
  return d.empty();
}

// The outward normal of face f at point p (on its surface).
Vec3 outward(const t::Body& b, const t::Face& f, Point3 p) {
  Vec3 n{0.0, 0.0, 0.0};
  if (f.surface.kind == t::SurfaceKind::plane) n = b.planes[f.surface.index].normal;
  if (f.surface.kind == t::SurfaceKind::cylinder) {
    const g::Cylinder& c = b.cylinders[f.surface.index];
    const Vec3 w = p - c.frame.origin;
    const Vec3 radial = w - c.frame.normal * cad::math::dot(w, c.frame.normal);
    n = radial / cad::math::length(radial);
  }
  return f.reversed ? -n : n;
}

// The direction of coedge c at the middle of its edge.
Vec3 tangent(const t::Body& b, t::CoedgeId c, Point3& mid) {
  const t::Edge& e = t::at(b, t::at(b, c).edge);
  const double tm = 0.5 * (e.t0 + e.t1);
  mid = t::curve_point(b, e.curve, tm);
  const Vec3 d = t::curve_derivative(b, e.curve, tm);
  return t::at(b, c).reversed ? -d : d;
}

// The loop sampled along its curves in coedge order (16 points per edge), and its signed area about n.
double loop_area(const t::Body& b, t::LoopId l, Vec3 n) {
  std::vector<Point3> pts;
  const t::CoedgeId first = t::at(b, l).first;
  t::CoedgeId c = first;
  do {
    const t::Edge& e = t::at(b, t::at(b, c).edge);
    for (int j = 0; j < 16; ++j) {
      const double s = static_cast<double>(j) / 16.0;
      const double tt = t::at(b, c).reversed ? e.t1 + (e.t0 - e.t1) * s : e.t0 + (e.t1 - e.t0) * s;
      pts.push_back(t::curve_point(b, e.curve, tt));
    }
    c = t::at(b, c).next;
  } while (c != first && pts.size() < 100000);
  double a = 0.0;
  const Point3 o = pts[0];
  for (std::size_t i = 0; i < pts.size(); ++i)
    a += cad::math::dot(cad::math::cross(pts[i] - o, pts[(i + 1) % pts.size()] - o), n);
  return 0.5 * a;
}

// Every live planar face: outer loop positive about the outward normal, every other loop negative.
bool planar_loops_oriented(const t::Body& b) {
  bool ok = true;
  for (std::size_t fi = 0; fi < b.faces.size(); ++fi) {
    const t::Face& f = b.faces[fi];
    if (!f.alive || f.surface.kind != t::SurfaceKind::plane) continue;
    const Vec3 n = outward(b, f, Point3{0.0, 0.0, 0.0});
    bool outer = true;
    for (t::LoopId l = f.first_loop; l.valid(); l = t::at(b, l).next) {
      const double a = loop_area(b, l, n);
      if (outer ? !(a > 1e-9) : !(a < -1e-9)) {
        std::printf("  face %zu loop %u area %g\n", fi, l.index, a);
        ok = false;
      }
      outer = false;
    }
  }
  return ok;
}

// Every wall of the recess: the face lies below its top edge and above its bottom edge (seen along the
// coedge, left about the outward normal), and a cylinder wall's outward normal points at its axis.
bool walls_face_recess(const t::Body& b, const ops::RecessTopology& r, Vec3 up) {
  bool ok = true;
  for (std::size_t k = 0; k < r.walls.size(); ++k) {
    const t::Face& f = t::at(b, r.walls[k]);
    const t::LoopId l = f.first_loop;
    const t::CoedgeId first = t::at(b, l).first;
    t::CoedgeId c = first;
    int seen = 0;
    do {
      const t::EdgeId e = t::at(b, c).edge;
      const bool top = e == r.top_edges[k];
      const bool bottom = e == r.bottom_edges[k];
      if (top || bottom) {
        Point3 m{};
        const Vec3 tg = tangent(b, c, m);
        const Vec3 left = cad::math::cross(outward(b, f, m), tg);
        const double s = cad::math::dot(left, up);
        if (top ? !(s < 0.0) : !(s > 0.0)) ok = false;
        ++seen;
      }
      c = t::at(b, c).next;
    } while (c != first && seen < 10);
    ok = ok && seen == 2;
    if (f.surface.kind == t::SurfaceKind::cylinder) {
      const g::Cylinder& cy = b.cylinders[f.surface.index];
      Point3 m{};
      (void)tangent(b, t::at(b, l).first, m);
      const Point3 inside = m + outward(b, f, m) * 1e-3;
      const Vec3 w = inside - cy.frame.origin;
      const Vec3 radial = w - cy.frame.normal * cad::math::dot(w, cy.frame.normal);
      ok = ok && cad::math::length(radial) < cy.radius;
    }
  }
  return ok;
}

bool frame_is(const g::Plane& p, Point3 o, Vec3 x, Vec3 y, Vec3 n) {
  return near3(p.origin, o) && near3(p.x_dir, x) && near3(p.y_dir, y) && near3(p.normal, n);
}

const Vec3 kX{1.0, 0.0, 0.0}, kY{0.0, 1.0, 0.0}, kZ{0.0, 0.0, 1.0};

}  // namespace

CAD_TEST(bracket_slot) {
  t::Body b = block();
  const std::size_t planes0 = b.planes.size(), lines0 = b.lines.size();
  const ops::RecessBuild r = ops::add_recess(b, t::make_handle<t::FaceTag>(0), slot_ring(), 8.0);
  CAD_REQUIRE(r.error == ops::RecessError::none);
  CAD_CHECK(valid(b));
  CAD_CHECK(planar_loops_oriented(b));
  CAD_CHECK(walls_face_recess(b, r.topo, kZ));
  // Surfaces: the floor first, then the walls in ring order (planes for lines, cylinders for arcs).
  const t::Face& fl = t::at(b, r.topo.floor);
  CAD_CHECK(fl.surface.kind == t::SurfaceKind::plane && fl.surface.index == planes0 && !fl.reversed);
  CAD_CHECK(frame_is(b.planes[planes0], Point3{0.0, 0.0, 12.0}, kX, kY, kZ));
  CAD_CHECK(b.cylinders.size() == 4u && b.planes.size() == planes0 + 5u);
  const Point3 centers[4] = {Point3{67.0, 27.0, 20.0}, Point3{67.0, 33.0, 20.0}, Point3{33.0, 33.0, 20.0},
                             Point3{33.0, 27.0, 20.0}};
  const Vec3 wall_n[4] = {kY, -kX, -kY, kX};  // walls 0, 2, 4, 6 face the slot's inside
  for (std::uint32_t k = 0; k < 8; ++k) {
    const t::Face& w = t::at(b, r.topo.walls[k]);
    if (k % 2 == 0) {
      CAD_CHECK(w.surface.kind == t::SurfaceKind::plane && w.surface.index == planes0 + 1 + k / 2 && !w.reversed);
      CAD_CHECK(near3(b.planes[w.surface.index].normal, wall_n[k / 2]));
      CAD_CHECK(near3(b.planes[w.surface.index].origin, t::at(b, r.topo.top[k]).point));
    } else {
      CAD_CHECK(w.surface.kind == t::SurfaceKind::cylinder && w.surface.index == k / 2 && w.reversed);
      const g::Cylinder& c = b.cylinders[w.surface.index];
      CAD_CHECK(frame_is(c.frame, centers[k / 2], kX, kY, kZ) && same(c.radius, 3.0));
    }
  }
  // Curves: top edges, then bottom edges, then verticals; lines from v0 to v1 with t0 = 0.
  CAD_CHECK(b.circles.size() == 8u && b.lines.size() == lines0 + 16u);
  for (std::uint32_t k = 0; k < 8; ++k) {
    const t::Edge& te = t::at(b, r.topo.top_edges[k]);
    const t::Edge& be = t::at(b, r.topo.bottom_edges[k]);
    const t::Edge& ve = t::at(b, r.topo.verticals[k]);
    CAD_CHECK(ve.curve.kind == t::CurveKind::line && ve.curve.index == lines0 + 8 + k && same(ve.t0, 0.0) &&
              near(ve.t1, 8.0));
    if (k % 2 == 0) {
      CAD_CHECK(te.curve.kind == t::CurveKind::line && te.curve.index == lines0 + k / 2 && same(te.t0, 0.0));
      CAD_CHECK(be.curve.kind == t::CurveKind::line && be.curve.index == lines0 + 4 + k / 2 && same(be.t0, 0.0));
    } else {
      CAD_CHECK(te.curve.kind == t::CurveKind::circle && te.curve.index == k / 2);
      CAD_CHECK(be.curve.kind == t::CurveKind::circle && be.curve.index == 4 + k / 2);
      const g::Circle& bc = b.circles[be.curve.index];
      CAD_CHECK(frame_is(bc.frame, centers[k / 2] + Vec3{0.0, 0.0, -8.0}, kX, kY, kZ) && same(bc.radius, 3.0));
      const double t0 = static_cast<double>((k / 2 + 3) % 4) * kQ;  // ring edges 1, 3, 5, 7: k = 3, 0, 1, 2
      CAD_CHECK(same(be.t0, t0) && same(be.t1, t0 + kQ));
      const g::Circle& tc = b.circles[te.curve.index];
      if (k < 7) {
        CAD_CHECK(frame_is(tc.frame, centers[k / 2], kX, kY, kZ) && same(te.t0, t0) && same(te.t1, t0 + kQ));
      } else {
        // The cap's closing edge runs Q0 -> Q7, against the ring: the flipped frame, 2 pi - t1 .. 2 pi - t0.
        CAD_CHECK(frame_is(tc.frame, centers[3], kX, -kY, -kZ) && same(te.t0, kQ) && same(te.t1, 2.0 * kQ));
      }
    }
  }
}

CAD_TEST(hole) {
  t::Body b = block();
  const ops::RecessBuild r = ops::add_recess(b, t::make_handle<t::FaceTag>(0), hole_ring(10.0, 10.0), 10.0);
  CAD_REQUIRE(r.error == ops::RecessError::none);
  CAD_CHECK(valid(b));
  CAD_CHECK(planar_loops_oriented(b));
  CAD_CHECK(walls_face_recess(b, r.topo, kZ));
  const t::Face& w = t::at(b, r.topo.walls[0]);
  CAD_CHECK(w.surface.kind == t::SurfaceKind::cylinder && w.reversed);
  CAD_CHECK(frame_is(b.cylinders[w.surface.index].frame, Point3{10.0, 10.0, 20.0}, kX, kY, kZ));
  CAD_CHECK(frame_is(b.planes[t::at(b, r.topo.floor).surface.index], Point3{0.0, 0.0, 10.0}, kX, kY, kZ));
  // Both closed circles run against the ring (clockwise seen from +Z), one full turn from 0.
  const t::Edge& te = t::at(b, r.topo.top_edges[0]);
  const t::Edge& be = t::at(b, r.topo.bottom_edges[0]);
  CAD_CHECK(te.v0 == te.v1 && be.v0 == be.v1);
  CAD_CHECK(frame_is(b.circles[te.curve.index].frame, Point3{10.0, 10.0, 20.0}, kX, -kY, -kZ));
  CAD_CHECK(frame_is(b.circles[be.curve.index].frame, Point3{10.0, 10.0, 10.0}, kX, -kY, -kZ));
  CAD_CHECK(same(te.t0, 0.0) && same(te.t1, g::kTwoPi) && same(be.t0, 0.0) && same(be.t1, g::kTwoPi));
  CAD_CHECK(te.curve.index == 0u && be.curve.index == 1u);
  const t::Edge& ve = t::at(b, r.topo.verticals[0]);
  CAD_CHECK(ve.curve.kind == t::CurveKind::line && near3(t::at(b, ve.v1).point, Point3{12.1, 10.0, 10.0}));
}

CAD_TEST(slot_and_holes) {
  t::Body b = block();
  const t::FaceId top = t::make_handle<t::FaceTag>(0);
  const ops::RecessBuild s = ops::add_recess(b, top, slot_ring(), 8.0);
  CAD_REQUIRE(s.error == ops::RecessError::none);
  for (const Point2 p : {Point2{10.0, 10.0}, Point2{90.0, 10.0}, Point2{10.0, 50.0}, Point2{90.0, 50.0}}) {
    const ops::RecessBuild h = ops::add_recess(b, top, hole_ring(p.x, p.y), 10.0);
    CAD_REQUIRE(h.error == ops::RecessError::none);
    CAD_CHECK(walls_face_recess(b, h.topo, kZ));
  }
  // A hole in the slot's floor (z = 12), 3 deep.
  const ops::RecessBuild f = ops::add_recess(b, s.topo.floor, hole_ring(50.0, 30.0), 3.0);
  CAD_REQUIRE(f.error == ops::RecessError::none);
  CAD_CHECK(near3(t::at(b, f.topo.bottom[0]).point, Point3{52.1, 30.0, 9.0}));
  CAD_CHECK(valid(b));
  CAD_CHECK(planar_loops_oriented(b));
  CAD_CHECK(walls_face_recess(b, s.topo, kZ) && walls_face_recess(b, f.topo, kZ));
}

CAD_TEST(other_faces) {
  // The bottom (face 1, outward -Z) and the side over base edge 0 (face 2, outward -Y), with the ring
  // given in each face's own plane frame.
  for (std::uint32_t fi : {1u, 2u}) {
    t::Body b = block();
    const t::FaceId face = t::make_handle<t::FaceTag>(fi);
    const g::Plane p = b.planes[t::at(b, face).surface.index];
    const std::array<double, 2> c = g::project(p, fi == 1u ? Point3{50.0, 30.0, 0.0} : Point3{50.0, 0.0, 10.0});
    const g::Ring ring = g::rounded_rect_ring(Point2{c[0], c[1]}, Vec2{6.0, 6.0}, 1.0).ring;
    const ops::RecessBuild r = ops::add_recess(b, face, ring, 4.0);
    CAD_REQUIRE(r.error == ops::RecessError::none);
    CAD_CHECK(valid(b));
    CAD_CHECK(planar_loops_oriented(b));
    CAD_CHECK(walls_face_recess(b, r.topo, p.normal));
    const Point3 want = fi == 1u ? Point3{0.0, 0.0, 4.0} : Point3{0.0, 4.0, 0.0};
    const Vec3 d = t::at(b, r.topo.bottom[0]).point - t::at(b, r.topo.top[0]).point;
    CAD_CHECK(near3(Point3{0.0, 0.0, 0.0} + d, want));
  }
  // A circle into a side.
  t::Body b = block();
  const t::FaceId face = t::make_handle<t::FaceTag>(3);
  const g::Plane p = b.planes[t::at(b, face).surface.index];
  const std::array<double, 2> c = g::project(p, Point3{100.0, 30.0, 10.0});
  const ops::RecessBuild r = ops::add_recess(b, face, g::circle_ring(Point2{c[0], c[1]}, 2.0).ring, 5.0);
  CAD_REQUIRE(r.error == ops::RecessError::none);
  CAD_CHECK(valid(b) && planar_loops_oriented(b) && walls_face_recess(b, r.topo, p.normal));
  CAD_CHECK(near3(t::at(b, r.topo.bottom[0]).point, g::point_at(p, c[0] + 2.0, c[1]) + p.normal * -5.0));
}

CAD_TEST(failures_change_nothing) {
  using E = ops::RecessError;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  auto unchanged = [](t::Body& b, t::FaceId f, const g::Ring& ring, double depth, E want) {
    const t::Body before = b;
    const ops::RecessBuild r = ops::add_recess(b, f, ring, depth);
    return r.error == want && b.faces.size() == before.faces.size() && b.edges.size() == before.edges.size() &&
           b.vertices.size() == before.vertices.size() && b.planes.size() == before.planes.size() &&
           b.lines.size() == before.lines.size() && b.loops.size() == before.loops.size() &&
           b.coedges.size() == before.coedges.size() && b.circles.empty() && b.cylinders.empty() &&
           r.topo.walls.empty();
  };
  t::Body b = block();
  CAD_CHECK(unchanged(b, t::make_handle<t::FaceTag>(6), g::Ring{}, nan, E::bad_face));
  CAD_CHECK(unchanged(b, t::FaceId{}, slot_ring(), 8.0, E::bad_face));
  t::Body dead = block();
  dead.faces[0].alive = false;
  CAD_CHECK(unchanged(dead, t::make_handle<t::FaceTag>(0), slot_ring(), 8.0, E::bad_face));
  t::Body none = block();
  none.faces[0].surface = t::SurfaceRef{};
  CAD_CHECK(unchanged(none, t::make_handle<t::FaceTag>(0), g::Ring{}, nan, E::not_planar));
  t::Body far = block();
  far.faces[0].surface.index = 99;
  CAD_CHECK(unchanged(far, t::make_handle<t::FaceTag>(0), slot_ring(), 8.0, E::not_planar));
  t::Body rev = block();
  rev.faces[0].reversed = true;
  CAD_CHECK(unchanged(rev, t::make_handle<t::FaceTag>(0), g::Ring{}, nan, E::reversed_face));
  for (const double d : {0.0, -0.0, -1.0, nan, inf}) CAD_CHECK(unchanged(b, t::make_handle<t::FaceTag>(0), g::Ring{}, d, E::bad_depth));
  CAD_CHECK(unchanged(b, t::make_handle<t::FaceTag>(0), g::Ring{}, 8.0, E::bad_ring));
  g::Ring one_line;
  one_line.edges.push_back(g::RingEdge{});
  CAD_CHECK(unchanged(b, t::make_handle<t::FaceTag>(0), one_line, 8.0, E::bad_ring));
  t::Body noloop = block();
  noloop.loops[noloop.faces[0].first_loop.index].first = t::CoedgeId{};
  CAD_CHECK(unchanged(noloop, t::make_handle<t::FaceTag>(0), slot_ring(), 8.0, E::topology));
  // A cylinder face is not planar: the wall of a hole.
  t::Body h = block();
  const ops::RecessBuild hr = ops::add_recess(h, t::make_handle<t::FaceTag>(0), hole_ring(10.0, 10.0), 5.0);
  CAD_REQUIRE(hr.error == E::none);
  const ops::RecessBuild again = ops::add_recess(h, hr.topo.walls[0], hole_ring(0.0, 0.0), 1.0);
  CAD_CHECK(again.error == E::not_planar);
}
