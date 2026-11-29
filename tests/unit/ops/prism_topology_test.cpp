// prism_topology_test.cpp — acceptance tests for T-073: cad::ops::prism_topology in
// cad/ops/prism.hpp, the Euler-operator skeleton of a prism over an n-sided base.
//
// - the box over a 2 x 1 rectangle, height 3: every edge's v0 and v1, every face's vertex cycle from
//   its loop's first coedge, the shell's face order and every vertex point, as the fixed sequence of
//   Euler operators produces them;
// - triangles, hexagons and a 12-gon with slanted heights: counts V 2n, E 3n, F n + 2, L n + 2,
//   check_topology empty, V - E + 2F - L = 2, face 0 the top, face 1 the bottom, face 2 + k the side
//   from base point k to k + 1, each face's cycle anticlockwise seen from outside;
// - fewer than three base points: std::nullopt.
#include "cad/ops/prism.hpp"
#include "cad/topo/validate.hpp"
#include "cad_test.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <optional>
#include <vector>

namespace t = cad::topo;
using cad::math::Point3;
using cad::math::Vec3;
using Ids = std::vector<std::uint32_t>;

namespace {

const double kTol = 1e-7;

// The same bits: exact equality without -Wfloat-equal.
bool eq(double a, double b) { return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b); }
bool eq(Point3 a, Point3 b) { return eq(a.x, b.x) && eq(a.y, b.y) && eq(a.z, b.z); }

// The start vertices of a face's ring, from its first loop's first coedge.
Ids cycle(const t::Body& b, std::uint32_t f) {
  Ids r;
  const t::CoedgeId first = t::at(b, t::at(b, t::FaceId{f}).first_loop).first;
  t::CoedgeId c = first;
  do {
    r.push_back(t::start(b, c).index);
    c = t::at(b, c).next;
  } while (c != first && r.size() < 100);
  return r;
}

// Newell's normal of the cycle's points (not normalized).
Vec3 newell(const t::Body& b, const Ids& cyc) {
  Vec3 n{0, 0, 0};
  for (std::size_t i = 0; i < cyc.size(); ++i) {
    const Point3 p = b.vertices[cyc[i]].point;
    const Point3 q = b.vertices[cyc[(i + 1) % cyc.size()]].point;
    n.x += (p.y - q.y) * (p.z + q.z);
    n.y += (p.z - q.z) * (p.x + q.x);
    n.z += (p.x - q.x) * (p.y + q.y);
  }
  return n;
}

Point3 centroid(const t::Body& b, const Ids& ids) {
  double x = 0, y = 0, z = 0;
  for (std::uint32_t i : ids) {
    x += b.vertices[i].point.x;
    y += b.vertices[i].point.y;
    z += b.vertices[i].point.z;
  }
  const double n = static_cast<double>(ids.size());
  return Point3{x / n, y / n, z / n};
}

// A regular n-gon of radius r around (cx, cy, 0), anticlockwise seen from +Z.
std::vector<Point3> ngon(std::size_t n, double r, double cx, double cy) {
  std::vector<Point3> p;
  for (std::size_t k = 0; k < n; ++k) {
    const double a = 6.283185307179586 * static_cast<double>(k) / static_cast<double>(n);
    p.push_back(Point3{cx + r * std::cos(a), cy + r * std::sin(a), 0.0});
  }
  return p;
}

// The checks every prism must pass.
bool prism_ok(const std::vector<Point3>& base, Vec3 h) {
  const std::optional<t::Body> ob = cad::ops::prism_topology(base, h, kTol);
  if (!ob) return false;
  const t::Body& b = *ob;
  const std::size_t n = base.size();
  bool ok = b.vertices.size() == 2 * n && b.edges.size() == 3 * n && b.faces.size() == n + 2 &&
            b.loops.size() == n + 2 && b.coedges.size() == 6 * n && b.shells.size() == 1 && b.lumps.size() == 1;
  ok = ok && t::check_topology(b).empty();
  ok = ok && eq(b.tol, kTol);
  if (!ok) return false;
  for (std::size_t k = 0; k < n; ++k) {
    const Point3 top = base[k] + h;
    ok = ok && eq(b.vertices[k].point, base[k]) && eq(b.vertices[n + k].point, top);
    ok = ok && eq(b.vertices[k].tol, kTol) && eq(b.vertices[n + k].tol, kTol) && eq(b.edges[k].tol, kTol);
  }
  Ids all;
  for (std::uint32_t i = 0; i < 2 * n; ++i) all.push_back(i);
  const Point3 mid = centroid(b, all);
  for (std::uint32_t f = 0; f < n + 2; ++f) {
    const Ids cyc = cycle(b, f);
    // Which vertices each face has: top = n..2n-1, bottom = 0..n-1, side k = {k, k+1, n+k+1, n+k}.
    Ids want;
    if (f == 0) {
      for (std::uint32_t i = 0; i < n; ++i) want.push_back(static_cast<std::uint32_t>(n) + i);
    } else if (f == 1) {
      for (std::uint32_t i = 0; i < n; ++i) want.push_back(i);
    } else {
      const std::uint32_t k = f - 2, k1 = static_cast<std::uint32_t>((k + 1) % n), nn = static_cast<std::uint32_t>(n);
      want = {k, k1, nn + k1, nn + k};
    }
    Ids got = cyc, w = want;
    std::sort(got.begin(), got.end());
    std::sort(w.begin(), w.end());
    ok = ok && got == w;
    // Anticlockwise from outside: the Newell normal points away from the middle of the prism.
    const Vec3 nv = newell(b, cyc);
    const Point3 c = centroid(b, cyc);
    ok = ok && (nv.x * (c.x - mid.x) + nv.y * (c.y - mid.y) + nv.z * (c.z - mid.z)) > 0.0;
  }
  long v = 0, e = 0, fc = 0, l = 0;
  for (const auto& x : b.vertices) v += x.alive;
  for (const auto& x : b.edges) e += x.alive;
  for (const auto& x : b.faces) fc += x.alive;
  for (const auto& x : b.loops) l += x.alive;
  return ok && v - e + 2 * fc - l == 2;
}

}  // namespace

CAD_TEST(box_exact) {
  const std::optional<t::Body> ob =
      cad::ops::prism_topology({{0, 0, 0}, {2, 0, 0}, {2, 1, 0}, {0, 1, 0}}, Vec3{0, 0, 3}, kTol);
  CAD_REQUIRE(ob.has_value());
  const t::Body& b = *ob;
  CAD_CHECK(t::check_topology(b).empty());
  const std::uint32_t ev[12][2] = {{0, 1}, {1, 2}, {2, 3}, {3, 0}, {0, 4}, {1, 5},
                                   {2, 6}, {3, 7}, {4, 5}, {5, 6}, {6, 7}, {7, 4}};
  CAD_REQUIRE(b.edges.size() == 12);
  for (std::uint32_t i = 0; i < 12; ++i) CAD_CHECK(b.edges[i].v0.index == ev[i][0] && b.edges[i].v1.index == ev[i][1]);
  CAD_CHECK((cycle(b, 0) == Ids{7, 4, 5, 6}));  // top
  CAD_CHECK((cycle(b, 1) == Ids{0, 3, 2, 1}));  // bottom
  CAD_CHECK((cycle(b, 2) == Ids{5, 4, 0, 1}));  // y = 0
  CAD_CHECK((cycle(b, 3) == Ids{6, 5, 1, 2}));  // x = 2
  CAD_CHECK((cycle(b, 4) == Ids{7, 6, 2, 3}));  // y = 1
  CAD_CHECK((cycle(b, 5) == Ids{4, 7, 3, 0}));  // x = 0
  Ids shell;
  for (t::FaceId f = b.shells[0].first_face; f.valid() && shell.size() < 10; f = t::at(b, f).next) shell.push_back(f.index);
  CAD_CHECK((shell == Ids{0, 5, 4, 3, 2, 1}));
  for (std::uint32_t f = 0; f < 6; ++f) CAD_CHECK(b.faces[f].first_loop.index == f && b.loops[f].face.index == f);
  CAD_CHECK(eq(b.vertices[6].point, Point3{2, 1, 3}));
  // Topology only: no surface or curve is assigned yet.
  for (const auto& f : b.faces) CAD_CHECK(f.surface.kind == t::SurfaceKind::none);
  for (const auto& e : b.edges) CAD_CHECK(e.curve.kind == t::CurveKind::none);
  CAD_CHECK(prism_ok({{0, 0, 0}, {2, 0, 0}, {2, 1, 0}, {0, 1, 0}}, Vec3{0, 0, 3}));
}

CAD_TEST(other_bases) {
  CAD_CHECK(prism_ok({{0, 0, 0}, {1, 0, 0}, {0, 1, 0}}, Vec3{0, 0, 1}));
  CAD_CHECK(prism_ok(ngon(3, 2.0, 5.0, -1.0), Vec3{0.5, 0.25, 4.0}));
  CAD_CHECK(prism_ok(ngon(6, 1.0, 0.0, 0.0), Vec3{0, 0, 0.5}));
  CAD_CHECK(prism_ok(ngon(12, 10.0, 1.0, 2.0), Vec3{-1.0, 2.0, 7.0}));
  for (std::size_t n = 3; n <= 20; ++n) CAD_CHECK(prism_ok(ngon(n, 3.0, 0.0, 0.0), Vec3{0, 0, 2}));
}

CAD_TEST(too_few_points) {
  CAD_CHECK(!cad::ops::prism_topology({}, Vec3{0, 0, 1}, kTol).has_value());
  CAD_CHECK(!cad::ops::prism_topology({{0, 0, 0}}, Vec3{0, 0, 1}, kTol).has_value());
  // Two points are a prism since T-397 (a ring of a line and an arc); ring_prism_two_test.cpp covers them.
}
