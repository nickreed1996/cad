// outline_pocket_test.cpp — acceptance tests for T-400: outline_pocket in cad/ops/outline_pocket.hpp,
// the recess of an outline of lines and arcs (D-056 point 5) whose arcs all bulge out of the pocket.
//
// - a slot and a D shape (two edges) from every access direction, listed either way round: a valid
//   body, the volume of the block less depth x area, wall k under the outline's edge
//   (reversed ? n - 1 - k : k) — a plane through a line's ends, a cylinder about an arc's center —
//   and reversed flipping with the listing; some faces see the part axes mirrored;
// - an arc that turns into the pocket (clockwise in the anticlockwise ring) is clockwise_arc, before
//   the body is looked at, whichever way the outline is listed;
// - errors in order: tolerance, depth, access, the ring's (before the body), no vertices, no face,
//   placement; the input body is not changed; the new error's name.
#include "cad/ops/outline_pocket.hpp"
#include "cad_test.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <vector>

#include "cad/geom/cylinder.hpp"
#include "cad/geom/outline_ring.hpp"
#include "cad/geom/plane.hpp"
#include "cad/geom/ring2.hpp"
#include "cad/math/point2.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/mesh/curved_mesh.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/ops/error_names.hpp"
#include "cad/ops/recess_op.hpp"
#include "cad/ops/stock.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"

namespace t = cad::topo;
namespace g = cad::geom;
namespace ops = cad::ops;
using cad::math::Point2;
using cad::math::Point3;
using cad::math::Vec3;
using E = ops::RecessOpError;
using Edges = std::vector<g::OutlineEdge>;

namespace {

const double kTol = 1e-6;
const double kPi = 3.14159265358979323846;
const double kInf = std::numeric_limits<double>::infinity();
const double kNan = std::numeric_limits<double>::quiet_NaN();

bool near(double a, double b, double tol = 1e-9) { return std::fabs(a - b) <= tol; }
bool valid(const t::Body& b) { return t::check_topology(b).empty() && t::check_geometry(b).empty(); }

// A block 100 x 60 x 40: every pair of part axes has room for the test outlines (u 14..42, v 10..30).
t::Body stock() { return ops::make_stock({100.0, 60.0, 40.0}, kTol).body; }

ops::RecessOpResult cut(const t::Body& b, Vec3 access, const Edges& e, double depth, double tol = kTol) {
  return ops::outline_pocket(b, access, std::span<const g::OutlineEdge>(e.data(), e.size()), depth, tol);
}

double volume(const t::Body& b) {
  const cad::mesh::CurvedMesh cm = cad::mesh::mesh_body(b, 1024);
  return cm.error == cad::mesh::CurvedMeshError::none ? cad::mesh::mesh_volume(cm.mesh) : -1.0;
}

g::OutlineEdge line(double u, double v) { return g::OutlineEdge{Point2{u, v}, false, Point2{}, true}; }
g::OutlineEdge arc(double u, double v, double cu, double cv, bool ccw) {
  return g::OutlineEdge{Point2{u, v}, true, Point2{cu, cv}, ccw};
}

// A slot 28 x 12: two lines and two half circles of radius 6 bulging out.
const Edges kSlot = {line(20, 12), arc(36, 12, 36, 18, true), line(36, 24), arc(20, 24, 20, 18, true)};
const double kSlotArea = 16.0 * 12.0 + 36.0 * kPi;
// A D: the line from (20, 12) to (40, 12) and the upper half circle of radius 10 back.
const Edges kD = {line(20, 12), arc(40, 12, 30, 12, true)};
const double kDArea = 50.0 * kPi;
// A rectangle with a half circle bump into it from its top side: the arc runs clockwise.
const Edges kDent = {line(20, 10), line(42, 10), line(42, 30), arc(36, 30, 31, 30, false), line(26, 30), line(20, 30)};

// The same outline walked the other way (the first point stays first).
Edges backwards(const Edges& e) {
  const std::size_t n = e.size();
  Edges r(n);
  for (std::size_t i = 0; i < n; ++i) {
    const g::OutlineEdge& from = e[n - 1 - i];
    r[i].start = (i == 0) ? e[0].start : e[n - i].start;
    r[i].arc = from.arc;
    r[i].center = from.center;
    r[i].ccw = !from.ccw;
  }
  return r;
}

Point3 at3(int axis, int ai, int bi, double level, Point2 q) {
  std::array<double, 3> c{};
  c[static_cast<std::size_t>(axis)] = level;
  c[static_cast<std::size_t>(ai)] = q.x;
  c[static_cast<std::size_t>(bi)] = q.y;
  return Point3{c[0], c[1], c[2]};
}

// Wall k stands on the outline's edge e = (reversed ? n - 1 - k : k): a plane through both ends of a
// line at both levels; a reversed cylinder (the pocket inside it) of the arc's radius about the arc's
// center.
bool walls_follow(const ops::RecessOpResult& r, const Edges& ed, int axis, int ai, int bi, double top, double bottom) {
  const std::size_t n = ed.size();
  if (r.topo.walls.size() != n) return false;
  for (std::size_t k = 0; k < n; ++k) {
    const t::Face& face = t::at(r.body, r.topo.walls[k]);
    const std::size_t e = r.reversed ? n - 1 - k : k;
    const g::OutlineEdge& x = ed[e];
    const Point2 to = ed[(e + 1) % n].start;
    if (!x.arc) {
      if (face.surface.kind != t::SurfaceKind::plane) return false;
      const g::Plane& pl = r.body.planes[face.surface.index];
      for (const double level : {top, bottom})
        for (const Point2 p : {x.start, to})
          if (!near(g::signed_distance(pl, at3(axis, ai, bi, level, p)), 0.0)) return false;
      continue;
    }
    if (face.surface.kind != t::SurfaceKind::cylinder || !face.reversed) return false;
    const g::Cylinder& c = r.body.cylinders[face.surface.index];
    if (!near(c.radius, std::hypot(x.start.x - x.center.x, x.start.y - x.center.y))) return false;
    const Vec3 d = at3(axis, ai, bi, top, x.center) - c.frame.origin;
    const Vec3 across = d - c.frame.normal * cad::math::dot(d, c.frame.normal);
    if (!near(cad::math::length(across), 0.0)) return false;
  }
  return true;
}

}  // namespace

CAD_TEST(every_access) {
  struct Case {
    Vec3 access;
    int axis, ai, bi;
    double top, bottom;  // the level of the face cut into, and 5 below it
  };
  const Case cases[] = {
      {Vec3{0.0, 0.0, 1.0}, 2, 0, 1, 40.0, 35.0},  {Vec3{0.0, 0.0, -1.0}, 2, 0, 1, 0.0, 5.0},
      {Vec3{0.0, 1.0, 0.0}, 1, 0, 2, 60.0, 55.0},  {Vec3{0.0, -1.0, 0.0}, 1, 0, 2, 0.0, 5.0},
      {Vec3{1.0, 0.0, 0.0}, 0, 1, 2, 100.0, 95.0}, {Vec3{-1.0, 0.0, 0.0}, 0, 1, 2, 0.0, 5.0},
  };
  const double full = 100.0 * 60.0 * 40.0;
  std::size_t flipped = 0;
  for (const Case& c : cases) {
    for (const Edges* shape : {&kSlot, &kD}) {
      const double area = shape == &kSlot ? kSlotArea : kDArea;
      const Edges& fwd = *shape;
      const Edges back = backwards(fwd);
      const ops::RecessOpResult a = cut(stock(), c.access, fwd, 5.0);
      const ops::RecessOpResult b = cut(stock(), c.access, back, 5.0);
      CAD_REQUIRE(a.error == E::none && b.error == E::none);
      CAD_CHECK(valid(a.body) && valid(b.body));
      CAD_CHECK(walls_follow(a, fwd, c.axis, c.ai, c.bi, c.top, c.bottom));
      CAD_CHECK(walls_follow(b, back, c.axis, c.ai, c.bi, c.top, c.bottom));
      CAD_CHECK(a.reversed != b.reversed);
      if (a.reversed) ++flipped;
      const double want = full - 5.0 * area;
      CAD_CHECK(near(volume(a.body), want, 1e-4 * 5.0 * area) && near(volume(b.body), want, 1e-4 * 5.0 * area));
      CAD_CHECK(a.topo.walls.size() == fwd.size() && a.body.faces.size() == 6u + 1u + fwd.size());
      const g::Plane& fl = a.body.planes[t::at(a.body, a.topo.floor).surface.index];
      CAD_CHECK(near(g::signed_distance(fl, at3(c.axis, c.ai, c.bi, c.bottom, fwd[0].start)), 0.0));
    }
  }
  CAD_CHECK(flipped > 0u && flipped < 12u);
}

CAD_TEST(the_input_body_is_kept) {
  const t::Body b = stock();
  const ops::RecessOpResult r = cut(b, Vec3{0.0, 0.0, 1.0}, kSlot, 8.0);
  CAD_REQUIRE(r.error == E::none);
  CAD_CHECK(b.faces.size() == 6u && valid(b) && r.body.faces.size() == 6u + 5u);
  CAD_CHECK(r.face.valid() && !r.reversed);  // make_stock's top face runs along +X, +Y
}

CAD_TEST(a_clockwise_arc) {
  const Vec3 up{0.0, 0.0, 1.0};
  for (const Edges& e : {kDent, backwards(kDent)}) {
    const ops::RecessOpResult r = cut(stock(), up, e, 5.0);
    CAD_CHECK(r.error == E::clockwise_arc && !r.face.valid() && r.body.faces.empty() && !r.reversed);
    // Before the body is looked at.
    CAD_CHECK(cut(t::Body{}, up, e, 5.0).error == E::clockwise_arc);
    CAD_CHECK(cut(stock(), Vec3{-1.0, 0.0, 0.0}, e, 5.0).error == E::clockwise_arc);
  }
  CAD_CHECK(ops::error_name(E::clockwise_arc) == "clockwise_arc");
  // Values past clockwise_arc were added later (T-433's through-hole errors); a value past them all:
  CAD_CHECK(ops::error_name(static_cast<E>(255)) == "unknown");
  CAD_CHECK(ops::error_name(E::build) == "build");
}

CAD_TEST(errors) {
  const Vec3 up{0.0, 0.0, 1.0};
  const t::Body b = stock();
  for (const double bad : {0.0, -1.0, kInf, kNan}) {
    CAD_CHECK(cut(b, up, kSlot, 5.0, bad).error == E::bad_tolerance);
    CAD_CHECK(cut(b, up, kSlot, bad).error == E::bad_depth);
  }
  CAD_CHECK(cut(b, Vec3{0.0, 0.6, 0.8}, kSlot, 5.0).error == E::bad_access);
  CAD_CHECK(cut(b, Vec3{0.0, 0.0, 2.0}, {}, -1.0, -1.0).error == E::bad_tolerance);
  CAD_CHECK(cut(b, Vec3{0.0, 0.0, 2.0}, {}, -1.0).error == E::bad_depth);
  CAD_CHECK(cut(b, Vec3{0.0, 0.0, 2.0}, kDent, 5.0).error == E::bad_access);
  const auto ring_fails = [&](const t::Body& body, const Edges& e, g::RingError want) {
    const ops::RecessOpResult r = cut(body, up, e, 5.0);
    return r.error == E::ring && r.ring == want && !r.face.valid() && r.body.faces.empty() && !r.reversed;
  };
  CAD_CHECK(ring_fails(b, {}, g::RingError::too_few));
  CAD_CHECK(ring_fails(b, {line(20, 12), line(40, 12)}, g::RingError::too_few));
  CAD_CHECK(ring_fails(b, {line(20, 12), arc(40, 12, 31, 12, true)}, g::RingError::bad_arc));
  CAD_CHECK(ring_fails(b, {line(20, 12), line(kNan, 12), line(30, 20)}, g::RingError::bad_point));
  // The ring before the body: an empty body with a bad ring is the ring's error.
  CAD_CHECK(ring_fails(t::Body{}, {}, g::RingError::too_few));
  CAD_CHECK(cut(t::Body{}, up, kSlot, 5.0).error == E::no_vertices);
  {  // No face under the first point: it is off the part.
    const Edges off = {line(-5, 12), arc(15, 12, 5, 12, true)};
    const ops::RecessOpResult r = cut(b, up, off, 5.0);
    CAD_CHECK(r.error == E::no_face && !r.face.valid() && r.body.faces.empty());
  }
  {  // Placement: the first point on the part, the arc reaching the side x = 100; and too deep.
    const Edges over2 = {line(80, 20), arc(100, 20, 90, 20, true)};
    const ops::RecessOpResult r = cut(b, Vec3{0.0, 0.0, 1.0}, over2, 5.0);
    CAD_CHECK(r.error == E::placement && r.placement.error != ops::PlacementError::none && r.face.valid() &&
              r.body.faces.empty() && !r.reversed);
    const ops::RecessOpResult d = cut(b, up, kSlot, 45.0);
    CAD_CHECK(d.error == E::placement && d.face.valid() && d.body.faces.empty());
  }
}
