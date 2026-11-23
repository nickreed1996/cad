// polygon_pocket_test.cpp — acceptance tests for T-220: polygon_pocket in cad/ops/polygon_pocket.hpp,
// the recess of the inline profile `polygon` (SPEC §4.2.4): a pocket whose outline is polygon_ring's
// (T-217) through the given points, and RecessOpResult::reversed.
//
// - a triangle in the milled top: valid body, the face found, 3 planar walls, the floor, the volume;
// - every access direction, points listed anticlockwise and clockwise, a concave outline: the
//   footprint where D-012's part axes say, the volume, and wall k under the file's edge
//   (reversed ? n - 1 - k : k) — the edge from point e to point e + 1;
// - reversed is false for points anticlockwise in the face's own frame and true for clockwise ones,
//   so listing the same points the other way round flips it;
// - errors: tolerance, depth, access, the ring's (before the body is looked at), no vertices, no face
//   under the first point, placement; the input body is not changed; the other recess ops leave
//   reversed false.
#include "cad/ops/polygon_pocket.hpp"
#include "cad_test.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <vector>

#include "cad/geom/plane.hpp"
#include "cad/geom/ring2.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/mesh/curved_mesh.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/ops/face_mill.hpp"
#include "cad/ops/recess_op.hpp"
#include "cad/ops/stock.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"

namespace t = cad::topo;
namespace g = cad::geom;
namespace ops = cad::ops;
using cad::math::Point3;
using cad::math::Vec3;
using E = ops::RecessOpError;
using Pts = std::vector<std::array<double, 2>>;

namespace {

const double kTol = 1e-6;
const double kInf = std::numeric_limits<double>::infinity();
const double kNan = std::numeric_limits<double>::quiet_NaN();

bool near(double a, double b, double tol = 1e-9) { return std::fabs(a - b) <= tol; }

bool valid(const t::Body& b) { return t::check_topology(b).empty() && t::check_geometry(b).empty(); }

// A block 100 x 60 x 40: every pair of part axes has room for the test polygons.
t::Body stock() { return ops::make_stock({100.0, 60.0, 40.0}, kTol).body; }

ops::RecessOpResult cut(const t::Body& b, Vec3 access, const Pts& p, double depth, double tol = kTol) {
  return ops::polygon_pocket(b, access, std::span<const std::array<double, 2>>(p.data(), p.size()), depth, tol);
}

double volume(const t::Body& b) {
  const cad::mesh::CurvedMesh cm = cad::mesh::mesh_body(b, 64);
  return cm.error == cad::mesh::CurvedMeshError::none ? cad::mesh::mesh_volume(cm.mesh) : -1.0;
}

Pts reversed_list(const Pts& p) { return Pts(p.rbegin(), p.rend()); }

// Twice the signed area of p.
double area2(const Pts& p) {
  double a = 0.0;
  for (std::size_t i = 0; i < p.size(); ++i) {
    const auto& u = p[i];
    const auto& v = p[(i + 1) % p.size()];
    a += u[0] * v[1] - v[0] * u[1];
  }
  return a;
}

// The part point of profile point q at `level` on `axis`, the profile axes being ai and bi.
Point3 at3(int axis, int ai, int bi, double level, const std::array<double, 2>& q) {
  std::array<double, 3> c{};
  c[static_cast<std::size_t>(axis)] = level;
  c[static_cast<std::size_t>(ai)] = q[0];
  c[static_cast<std::size_t>(bi)] = q[1];
  return Point3{c[0], c[1], c[2]};
}

// Every wall is a plane, and wall k holds both ends of the file's edge (reversed ? n - 1 - k : k),
// at the top level and one depth below it.
bool walls_follow_file(const ops::RecessOpResult& r, const Pts& p, int axis, int ai, int bi, double top, double bottom) {
  const std::size_t n = p.size();
  if (r.topo.walls.size() != n) return false;
  for (std::size_t k = 0; k < n; ++k) {
    const t::Face& face = t::at(r.body, r.topo.walls[k]);
    if (face.surface.kind != t::SurfaceKind::plane) return false;
    const g::Plane& pl = r.body.planes[face.surface.index];
    const std::size_t e = r.reversed ? n - 1 - k : k;
    for (const double level : {top, bottom}) {
      if (!near(g::signed_distance(pl, at3(axis, ai, bi, level, p[e])), 0.0)) return false;
      if (!near(g::signed_distance(pl, at3(axis, ai, bi, level, p[(e + 1) % n])), 0.0)) return false;
    }
    // And no other corner of the file lies on it (the test polygons have no three corners on a line).
    for (std::size_t i = 0; i < n; ++i) {
      if (i == e || i == (e + 1) % n) continue;
      if (near(g::signed_distance(pl, at3(axis, ai, bi, top, p[i])), 0.0, 1e-3)) return false;
    }
  }
  return true;
}

// The top ring's vertices are exactly the file's points at `level`, in some order.
bool footprint(const ops::RecessOpResult& r, const Pts& p, int axis, int ai, int bi, double level) {
  if (r.topo.top.size() != p.size()) return false;
  for (const auto& q : p) {
    const Point3 want = at3(axis, ai, bi, level, q);
    bool found = false;
    for (const t::VertexId v : r.topo.top) {
      const Point3 have = t::at(r.body, v).point;
      if (near(have.x, want.x) && near(have.y, want.y) && near(have.z, want.z)) found = true;
    }
    if (!found) return false;
  }
  return true;
}

const Pts kTri = {{30.0, 20.0}, {52.0, 22.0}, {41.0, 34.0}};  // anticlockwise in (u, v); area 143
// Concave, anticlockwise, fits every pair of part axes of the block (u in 20..40, v in 10..30).
const Pts kEll = {{20.0, 10.0}, {40.0, 10.0}, {40.0, 20.0}, {30.0, 21.0}, {31.0, 30.0}, {20.0, 30.0}};

}  // namespace

CAD_TEST(in_the_milled_top) {
  const ops::FaceMillResult fm = ops::face_mill(stock(), Vec3{0.0, 0.0, 1.0}, 1.0, kTol);
  CAD_REQUIRE(fm.error == ops::FaceMillError::none && fm.floor.size() == 1u);
  const ops::RecessOpResult p = cut(fm.body, Vec3{0.0, 0.0, 1.0}, kTri, 8.0);
  CAD_REQUIRE(p.error == E::none);
  CAD_CHECK(p.face.index == fm.floor[0]);
  CAD_CHECK(valid(p.body));
  CAD_REQUIRE(p.topo.walls.size() == 3u);
  const g::Plane& fl = p.body.planes[t::at(p.body, p.topo.floor).surface.index];
  CAD_CHECK(near(fl.origin.z, 31.0) && near(fl.normal.z, 1.0));
  CAD_CHECK(footprint(p, kTri, 2, 0, 1, 39.0));
  CAD_CHECK(walls_follow_file(p, kTri, 2, 0, 1, 39.0, 31.0));
  // The top face of a block made by make_stock has its frame along +X, +Y: anticlockwise stays.
  CAD_CHECK(!p.reversed);
  std::size_t live = 0;
  for (const t::Face& f : p.body.faces) live += f.alive ? 1u : 0u;
  CAD_CHECK(live == 6u + 4u);
  CAD_CHECK(near(volume(p.body), 100.0 * 60.0 * 39.0 - 8.0 * 143.0, 1e-6));
  // Listed the other way round: the same pocket, reversed.
  const ops::RecessOpResult c = cut(fm.body, Vec3{0.0, 0.0, 1.0}, reversed_list(kTri), 8.0);
  CAD_REQUIRE(c.error == E::none);
  CAD_CHECK(c.reversed && valid(c.body) && walls_follow_file(c, reversed_list(kTri), 2, 0, 1, 39.0, 31.0));
  CAD_CHECK(near(volume(c.body), 100.0 * 60.0 * 39.0 - 8.0 * 143.0, 1e-6));
  // The input body is not changed.
  CAD_CHECK(fm.body.faces.size() + 4u == p.body.faces.size() && valid(fm.body));
}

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
    for (const Pts& base : {kTri, kEll}) {
      // The triangle does not fit the (y, z) and (x, z) faces at its place; move it into 20..42 x 10..24.
      Pts pts = base;
      if (base.size() == 3u)
        for (auto& q : pts) q = {q[0] - 10.0, q[1] - 10.0};
      const ops::RecessOpResult a = cut(stock(), c.access, pts, 5.0);
      const ops::RecessOpResult b = cut(stock(), c.access, reversed_list(pts), 5.0);
      CAD_REQUIRE(a.error == E::none && b.error == E::none);
      CAD_CHECK(valid(a.body) && valid(b.body));
      CAD_CHECK(footprint(a, pts, c.axis, c.ai, c.bi, c.top) && footprint(b, pts, c.axis, c.ai, c.bi, c.top));
      CAD_CHECK(walls_follow_file(a, pts, c.axis, c.ai, c.bi, c.top, c.bottom));
      CAD_CHECK(walls_follow_file(b, reversed_list(pts), c.axis, c.ai, c.bi, c.top, c.bottom));
      // The same points the other way round are seen the other way round.
      CAD_CHECK(a.reversed != b.reversed);
      if (a.reversed) ++flipped;
      const double want = full - 5.0 * 0.5 * std::fabs(area2(pts));
      CAD_CHECK(near(volume(a.body), want, 1e-6) && near(volume(b.body), want, 1e-6));
      // The floor is one depth below the face.
      const g::Plane& fl = a.body.planes[t::at(a.body, a.topo.floor).surface.index];
      CAD_CHECK(near(g::signed_distance(fl, at3(c.axis, c.ai, c.bi, c.bottom, pts[0])), 0.0));
    }
  }
  // Some faces see the part axes mirrored: an anticlockwise list in (u, v) is not anticlockwise in
  // every face's own frame, and not clockwise in every one either.
  CAD_CHECK(flipped > 0u && flipped < 12u);
}

CAD_TEST(errors) {
  const Vec3 up{0.0, 0.0, 1.0};
  const t::Body b = stock();
  for (const double bad : {0.0, -1.0, kInf, kNan}) {
    CAD_CHECK(cut(b, up, kTri, 5.0, bad).error == E::bad_tolerance);
    CAD_CHECK(cut(b, up, kTri, bad).error == E::bad_depth);
  }
  CAD_CHECK(cut(b, Vec3{0.0, 0.6, 0.8}, kTri, 5.0).error == E::bad_access);
  CAD_CHECK(cut(b, Vec3{0.0, 0.0, 2.0}, kTri, 5.0).error == E::bad_access);
  // The order of the first three, and all three before the ring.
  CAD_CHECK(cut(b, Vec3{0.0, 0.0, 2.0}, {}, -1.0, -1.0).error == E::bad_tolerance);
  CAD_CHECK(cut(b, Vec3{0.0, 0.0, 2.0}, {}, -1.0).error == E::bad_depth);
  CAD_CHECK(cut(b, Vec3{0.0, 0.0, 2.0}, {}, 5.0).error == E::bad_access);
  // The ring's errors, with the RingError; no face is named.
  const auto ring_fails = [&](const Pts& p, g::RingError want) {
    const ops::RecessOpResult r = cut(b, up, p, 5.0);
    return r.error == E::ring && r.ring == want && !r.face.valid() && r.body.faces.empty() && !r.reversed;
  };
  CAD_CHECK(ring_fails({}, g::RingError::too_few));
  CAD_CHECK(ring_fails({{30.0, 20.0}, {50.0, 20.0}}, g::RingError::too_few));
  CAD_CHECK(ring_fails({{30.0, 20.0}, {kNan, 20.0}, {40.0, 30.0}}, g::RingError::bad_point));
  CAD_CHECK(ring_fails({{30.0, 20.0}, {40.0, 20.0}, {50.0, 20.0}, {40.0, 30.0}}, g::RingError::degenerate));
  CAD_CHECK(ring_fails({{30.0, 20.0}, {50.0, 40.0}, {50.0, 20.0}, {30.0, 40.0}}, g::RingError::crossing));
  // The ring comes before the body is looked at: an empty body with a bad ring is the ring's error.
  CAD_CHECK(cut(t::Body{}, up, {}, 5.0).error == E::ring);
  CAD_CHECK(cut(t::Body{}, up, kTri, 5.0).error == E::no_vertices);
  // No face under the first point: off the part, although the other two are on it.
  {
    const ops::RecessOpResult r = cut(b, up, {{-5.0, 20.0}, {30.0, 10.0}, {30.0, 30.0}}, 5.0);
    CAD_CHECK(r.error == E::no_face && !r.face.valid() && r.body.faces.empty());
  }
  // Placement: the first point on the part, another off it; and a pocket deeper than the part.
  {
    const ops::RecessOpResult r = cut(b, up, {{30.0, 10.0}, {130.0, 20.0}, {30.0, 30.0}}, 5.0);
    CAD_CHECK(r.error == E::placement && r.placement.error != ops::PlacementError::none && r.face.valid() &&
              r.body.faces.empty() && !r.reversed);
    const ops::RecessOpResult d = cut(b, up, kTri, 45.0);
    CAD_CHECK(d.error == E::placement && d.face.valid() && d.body.faces.empty());
  }
  // The other recess ops leave reversed false.
  CAD_CHECK(!ops::round_hole(b, up, {50.0, 30.0}, 3.0, 5.0, kTol).reversed);
  CAD_CHECK(!ops::slot_pocket(b, up, {50.0, 30.0}, {20.0, 6.0}, 5.0, kTol).reversed);
  CAD_CHECK(!ops::RecessOpResult{}.reversed);
}
