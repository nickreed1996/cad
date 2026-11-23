// rounded_polygon_ring_test.cpp — acceptance tests for T-235: rounded_polygon_ring in
// cad/geom/rounded_polygon_ring.hpp, a polygon whose convex corners are rounded with one radius (the
// inside corners of a polygon pocket, which a milling cutter cannot leave sharp).
//
// - a square: 4 arcs and 4 lines with the exact corners, centers and angles of a rounded rectangle;
//   a clockwise list gives the same ring;
// - a triangle: every arc is tangent to both of its sides and turns by pi minus the corner's angle;
// - an L: the corner that turns the other way (a reflex corner) stays sharp;
// - errors: polygon_ring's own come first and unchanged, then bad_radius, then too_round when the
//   rounded parts of a side leave it no length; a failed ring has no edges;
// - the ring cuts as a recess: a valid body whose removed volume is the ring's area times the depth.
#include "cad/geom/rounded_polygon_ring.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <span>
#include <vector>

#include "cad/geom/plane.hpp"
#include "cad/geom/polygon_ring.hpp"
#include "cad/geom/ring2.hpp"
#include "cad/math/point2.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/mesh/curved_mesh.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/ops/recess.hpp"
#include "cad/ops/recess_check.hpp"
#include "cad/ops/stock.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"

namespace g = cad::geom;
using cad::math::Point2;
using Pts = std::vector<Point2>;

namespace {

constexpr double kPi = std::numbers::pi;
constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kNan = std::numeric_limits<double>::quiet_NaN();

g::RingResult ring_of(const Pts& p, double r) {
  return g::rounded_polygon_ring(std::span<const Point2>(p.data(), p.size()), r);
}

bool near(double a, double b) { return std::fabs(a - b) < 1e-12; }
bool at(Point2 p, double x, double y) { return near(p.x, x) && near(p.y, y); }
double dist(Point2 a, Point2 b) { return std::sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y)); }

// Edge e is an arc of radius r from (sx, sy) about (cx, cy) from angle t0 to t1.
bool arc_is(const g::RingEdge& e, double sx, double sy, double cx, double cy, double r, double t0, double t1) {
  return e.arc && at(e.start, sx, sy) && at(e.center, cx, cy) && near(e.radius, r) && near(e.t0, t0) && near(e.t1, t1);
}

// Edge e is a line from (sx, sy) with the arc fields at their defaults.
bool line_is(const g::RingEdge& e, double sx, double sy) {
  const auto zero = [](double v) { return !(v > 0.0) && !(v < 0.0); };
  return !e.arc && at(e.start, sx, sy) && zero(e.radius) && zero(e.t0) && zero(e.t1) && zero(e.center.x) &&
         zero(e.center.y);
}

bool fails(const Pts& p, double r, g::RingError e) {
  const g::RingResult res = ring_of(p, r);
  return res.error == e && res.ring.edges.empty();
}

// The distance from c to the line through a and b.
double line_dist(Point2 c, Point2 a, Point2 b) {
  return std::fabs((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)) / dist(a, b);
}

const Pts kSquare = {{0.0, 0.0}, {10.0, 0.0}, {10.0, 10.0}, {0.0, 10.0}};
// An L: 20 x 20 with the +X+Y quarter missing; the corner at (10, 10) is the reflex one.
const Pts kEll = {{0.0, 0.0}, {20.0, 0.0}, {20.0, 10.0}, {10.0, 10.0}, {10.0, 20.0}, {0.0, 20.0}};

}  // namespace

CAD_TEST(square) {
  const g::RingResult r = ring_of(kSquare, 2.0);
  CAD_REQUIRE(r.error == g::RingError::none && r.ring.edges.size() == 8u);
  const std::vector<g::RingEdge>& e = r.ring.edges;
  // Corner k comes first, then the side that leaves it.
  CAD_CHECK(arc_is(e[0], 0.0, 2.0, 2.0, 2.0, 2.0, kPi, 1.5 * kPi) && line_is(e[1], 2.0, 0.0));
  CAD_CHECK(arc_is(e[2], 8.0, 0.0, 8.0, 2.0, 2.0, 1.5 * kPi, 2.0 * kPi) && line_is(e[3], 10.0, 2.0));
  CAD_CHECK(arc_is(e[4], 10.0, 8.0, 8.0, 8.0, 2.0, 0.0, 0.5 * kPi) && line_is(e[5], 8.0, 10.0));
  CAD_CHECK(arc_is(e[6], 2.0, 10.0, 2.0, 8.0, 2.0, 0.5 * kPi, kPi) && line_is(e[7], 0.0, 8.0));
  CAD_CHECK(std::fabs(g::ring_area(r.ring) - (100.0 - (4.0 - kPi) * 4.0)) < 1e-9);
  const g::Box2 box = g::ring_box(r.ring);
  CAD_CHECK(at(box.lo, 0.0, 0.0) && at(box.hi, 10.0, 10.0));

  // Clockwise: polygon_ring keeps the first point and turns the rest round, so the same ring.
  const g::RingResult cw = ring_of({{0.0, 0.0}, {0.0, 10.0}, {10.0, 10.0}, {10.0, 0.0}}, 2.0);
  CAD_REQUIRE(cw.error == g::RingError::none && cw.ring.edges.size() == 8u);
  CAD_CHECK(arc_is(cw.ring.edges[0], 0.0, 2.0, 2.0, 2.0, 2.0, kPi, 1.5 * kPi) && line_is(cw.ring.edges[1], 2.0, 0.0));
  CAD_CHECK(arc_is(cw.ring.edges[6], 2.0, 10.0, 2.0, 8.0, 2.0, 0.5 * kPi, kPi) && line_is(cw.ring.edges[7], 0.0, 8.0));

  // A square not at the origin and a small radius.
  const g::RingResult s = ring_of({{-5.0, 3.0}, {-1.0, 3.0}, {-1.0, 7.0}, {-5.0, 7.0}}, 0.25);
  CAD_REQUIRE(s.error == g::RingError::none && s.ring.edges.size() == 8u);
  CAD_CHECK(arc_is(s.ring.edges[2], -1.25, 3.0, -1.25, 3.25, 0.25, 1.5 * kPi, 2.0 * kPi) &&
            line_is(s.ring.edges[3], -1.0, 3.25));
}

CAD_TEST(triangle_tangency) {
  const Pts tri = {{-10.0, -5.0}, {12.0, -3.0}, {1.0, 9.0}};
  for (const double rad : {0.5, 2.0, 3.0}) {
    const g::RingResult r = ring_of(tri, rad);
    CAD_REQUIRE(r.error == g::RingError::none && r.ring.edges.size() == 6u);
    double turned = 0.0;
    for (std::size_t k = 0; k < 3; ++k) {
      const g::RingEdge& arc = r.ring.edges[2 * k];
      const g::RingEdge& line = r.ring.edges[2 * k + 1];
      CAD_REQUIRE(arc.arc && !line.arc);
      const Point2 v = tri[k];
      const Point2 p = tri[(k + 2) % 3];
      const Point2 q = tri[(k + 1) % 3];
      CAD_CHECK(near(arc.radius, rad));
      // The arc starts on the side that arrives and ends (the line's start) on the side that leaves.
      CAD_CHECK(line_dist(arc.start, p, v) < 1e-12 && line_dist(line.start, v, q) < 1e-12);
      CAD_CHECK(near(dist(arc.start, arc.center), rad) && near(dist(line.start, arc.center), rad));
      // Tangent: the center is one radius from both sides, and both ends are equally far from the corner.
      CAD_CHECK(std::fabs(line_dist(arc.center, p, v) - rad) < 1e-12 && std::fabs(line_dist(arc.center, v, q) - rad) < 1e-12);
      CAD_CHECK(near(dist(arc.start, v), dist(line.start, v)));
      // The angles: the start and the end are where t0 and t1 say, 0 <= t0 < 2 pi, t0 < t1.
      CAD_CHECK(arc.t0 >= 0.0 && arc.t0 < 2.0 * kPi && arc.t1 > arc.t0);
      CAD_CHECK(at(arc.start, arc.center.x + rad * std::cos(arc.t0), arc.center.y + rad * std::sin(arc.t0)));
      CAD_CHECK(at(line.start, arc.center.x + rad * std::cos(arc.t1), arc.center.y + rad * std::sin(arc.t1)));
      turned += arc.t1 - arc.t0;
    }
    // Once round.
    CAD_CHECK(std::fabs(turned - 2.0 * kPi) < 1e-12);
    CAD_CHECK(g::ring_area(r.ring) < 143.0 && g::ring_area(r.ring) > 143.0 - 10.0 * rad * rad);
  }
  // An arc that starts just below the +X direction: t0 is kept below 2 pi.
  const g::RingResult d = ring_of({{0.0, 0.0}, {10.0, -10.0}, {20.0, 0.0}, {10.0, 10.0}}, 1.0);
  CAD_REQUIRE(d.error == g::RingError::none && d.ring.edges.size() == 8u);
  const double h = 0.5 * std::sqrt(2.0);
  // The corner at (20, 0): the arc runs from (20 - h, -h) about (20 - 2 h, 0), from -45 to +45 degrees.
  CAD_CHECK(arc_is(d.ring.edges[4], 20.0 - h, -h, 20.0 - 2.0 * h, 0.0, 1.0, 1.75 * kPi, 2.25 * kPi));
  CAD_CHECK(line_is(d.ring.edges[5], 20.0 - h, h));
}

CAD_TEST(reflex_corner_stays_sharp) {
  const g::RingResult r = ring_of(kEll, 2.0);
  CAD_REQUIRE(r.error == g::RingError::none && r.ring.edges.size() == 11u);
  const std::vector<g::RingEdge>& e = r.ring.edges;
  CAD_CHECK(arc_is(e[0], 0.0, 2.0, 2.0, 2.0, 2.0, kPi, 1.5 * kPi) && line_is(e[1], 2.0, 0.0));
  CAD_CHECK(arc_is(e[2], 18.0, 0.0, 18.0, 2.0, 2.0, 1.5 * kPi, 2.0 * kPi) && line_is(e[3], 20.0, 2.0));
  CAD_CHECK(arc_is(e[4], 20.0, 8.0, 18.0, 8.0, 2.0, 0.0, 0.5 * kPi) && line_is(e[5], 18.0, 10.0));
  // The reflex corner: one line from the corner itself, no arc.
  CAD_CHECK(line_is(e[6], 10.0, 10.0));
  CAD_CHECK(arc_is(e[7], 10.0, 18.0, 8.0, 18.0, 2.0, 0.0, 0.5 * kPi) && line_is(e[8], 8.0, 20.0));
  CAD_CHECK(arc_is(e[9], 2.0, 20.0, 2.0, 18.0, 2.0, 0.5 * kPi, kPi) && line_is(e[10], 0.0, 18.0));
  CAD_CHECK(std::fabs(g::ring_area(r.ring) - (300.0 - 5.0 * (4.0 - kPi))) < 1e-9);

  // Listed clockwise the reflex corner is still the one that stays sharp.
  const g::RingResult cw = ring_of({{0.0, 0.0}, {0.0, 20.0}, {10.0, 20.0}, {10.0, 10.0}, {20.0, 10.0}, {20.0, 0.0}}, 2.0);
  CAD_REQUIRE(cw.error == g::RingError::none && cw.ring.edges.size() == 11u);
  CAD_CHECK(line_is(cw.ring.edges[6], 10.0, 10.0) && cw.ring.edges[7].arc && cw.ring.edges[4].arc);
}

CAD_TEST(errors) {
  // polygon_ring's own errors, unchanged and first — even with a bad radius.
  CAD_CHECK(fails({{0.0, 0.0}, {1.0, 0.0}}, 1.0, g::RingError::too_few));
  CAD_CHECK(fails({{0.0, 0.0}, {1.0, 0.0}}, 0.0, g::RingError::too_few));
  CAD_CHECK(fails({{0.0, 0.0}, {kNan, 0.0}, {1.0, 1.0}}, 1.0, g::RingError::bad_point));
  CAD_CHECK(fails({{0.0, 0.0}, {5.0, 0.0}, {10.0, 0.0}, {10.0, 10.0}}, -1.0, g::RingError::degenerate));
  CAD_CHECK(fails({{0.0, 0.0}, {10.0, 10.0}, {10.0, 0.0}, {0.0, 10.0}}, 1.0, g::RingError::crossing));
  // The radius.
  for (const double bad : {0.0, -0.0, -2.0, kInf, -kInf, kNan}) {
    CAD_CHECK(fails(kSquare, bad, g::RingError::bad_radius));
  }
  // Two corners of radius 5 leave a side of 10 no length; a little less fits.
  CAD_CHECK(fails(kSquare, 5.0, g::RingError::too_round));
  CAD_CHECK(fails(kSquare, 7.0, g::RingError::too_round));
  CAD_CHECK(ring_of(kSquare, 4.999).error == g::RingError::none);
  // A reflex corner takes nothing from its sides: the side of 3 from (20, 30) to the reflex corner
  // (20, 27) holds one rounded corner of anything below 3, where a side between two rounded corners
  // (the step below) holds only half its length.
  const Pts notch = {{0.0, 0.0}, {30.0, 0.0}, {30.0, 30.0}, {20.0, 30.0}, {20.0, 27.0}, {0.0, 27.0}};
  CAD_CHECK(ring_of(notch, 2.999).error == g::RingError::none);
  CAD_CHECK(fails(notch, 3.0, g::RingError::too_round));
  CAD_CHECK(ring_of(kEll, 4.999).error == g::RingError::none);
  CAD_CHECK(fails(kEll, 5.0, g::RingError::too_round));
  // A sharp corner needs a long run: the thin triangle's corner at (40, 0) has an angle of about
  // 5.7 degrees, so radius 1 needs about 20 of each side there and radius 2 about 40.
  const Pts thin = {{0.0, 0.0}, {40.0, 0.0}, {0.0, 4.0}};
  CAD_CHECK(ring_of(thin, 1.0).error == g::RingError::none);
  CAD_CHECK(fails(thin, 2.0, g::RingError::too_round));
  // Only one bad side is enough, wherever it is in the list.
  const Pts step = {{0.0, 0.0}, {30.0, 0.0}, {30.0, 30.0}, {27.0, 30.0}, {27.0, 10.0}, {0.0, 10.0}};
  CAD_CHECK(ring_of(step, 1.4).error == g::RingError::none);
  CAD_CHECK(fails(step, 1.5, g::RingError::too_round));
}

CAD_TEST(cuts_as_a_recess) {
  const double tol = 1e-6;
  const std::vector<Pts> polys = {
      {{-10.0, -5.0}, {12.0, -3.0}, {1.0, 9.0}},
      {{-10.0, -10.0}, {-10.0, 10.0}, {0.0, 10.0}, {0.0, 0.0}, {10.0, 0.0}, {10.0, -10.0}},
      {{2.0, 0.0}, {10.0, 10.0}, {-10.0, 10.0}, {-10.0, -10.0}, {10.0, -10.0}},
  };
  const std::size_t edges[] = {6u, 11u, 9u};
  for (const double nz : {1.0, -1.0}) {
    for (std::size_t k = 0; k < polys.size(); ++k) {
      cad::topo::Body b = cad::ops::make_stock({100.0, 60.0, 20.0}, tol).body;
      cad::topo::FaceId f{};
      for (std::uint32_t i = 0; i < b.faces.size(); ++i) {
        const cad::topo::Face& face = b.faces[i];
        if (!face.alive || face.reversed || face.surface.kind != cad::topo::SurfaceKind::plane) continue;
        const cad::math::Vec3 n = b.planes[face.surface.index].normal;
        if (std::fabs(n.x) < 1e-12 && std::fabs(n.y) < 1e-12 && std::fabs(n.z - nz) < 1e-12) {
          f = cad::topo::make_handle<cad::topo::FaceTag>(i);
          break;
        }
      }
      CAD_REQUIRE(f.valid());
      const g::Plane plane = b.planes[b.faces[f.index].surface.index];
      Pts in_face;
      for (const Point2 q : polys[k]) {
        const auto c = g::project(plane, cad::math::Point3{50.0 + q.x, 30.0 + q.y, nz > 0.0 ? 20.0 : 0.0});
        in_face.push_back(Point2{c[0], c[1]});
      }
      const g::RingResult r = ring_of(in_face, 1.5);
      CAD_REQUIRE(r.error == g::RingError::none);
      CAD_CHECK(r.ring.edges.size() == edges[k]);
      const double area = g::ring_area(r.ring);
      const g::RingResult sharp = g::polygon_ring(std::span<const Point2>(in_face.data(), in_face.size()));
      CAD_REQUIRE(sharp.error == g::RingError::none);
      CAD_CHECK(area > 0.0 && area < g::ring_area(sharp.ring));
      CAD_REQUIRE(cad::ops::check_recess(b, f, r.ring, 5.0, tol).error == cad::ops::PlacementError::none);
      const cad::ops::RecessBuild rb = cad::ops::add_recess(b, f, r.ring, 5.0);
      CAD_REQUIRE(rb.error == cad::ops::RecessError::none);
      CAD_CHECK(cad::topo::check_topology(b).empty());
      CAD_CHECK(cad::topo::check_geometry(b).empty());
      const cad::mesh::CurvedMesh cm = cad::mesh::mesh_body(b, 256);
      CAD_REQUIRE(cm.error == cad::mesh::CurvedMeshError::none);
      CAD_CHECK(std::fabs(cad::mesh::mesh_volume(cm.mesh) - (120000.0 - 5.0 * area)) < 0.02);
    }
  }
}
