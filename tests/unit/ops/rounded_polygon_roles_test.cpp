// rounded_polygon_roles_test.cpp — acceptance tests for T-238: rounded_polygon_roles in
// cad/ops/roles.hpp, the roles of the faces of a polygon pocket with rounded corners
// (rounded_polygon_pocket, T-236).
//
// - `wall[e]` is the planar wall under the file's edge e (from point e to point e + 1, counted from
//   1) and `corner[p]` the cylinder at the file's point p — checked on the geometry, for every access
//   direction and for points listed either way round;
// - a reflex corner has no `corner[...]`: its number is simply missing;
// - the floor is `floor`, every other face "";
// - with no rounded corner at all the roles are polygon_roles'.
#include "cad/ops/roles.hpp"
#include "cad_test.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

#include "cad/geom/cylinder.hpp"
#include "cad/geom/plane.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/ops/polygon_pocket.hpp"
#include "cad/ops/recess_op.hpp"
#include "cad/ops/stock.hpp"
#include "cad/topo/body.hpp"

namespace t = cad::topo;
namespace g = cad::geom;
namespace ops = cad::ops;
using cad::math::Point3;
using cad::math::Vec3;
using Pts = std::vector<std::array<double, 2>>;

namespace {

const double kTol = 1e-6;

bool near(double a, double b, double tol = 1e-9) { return std::fabs(a - b) <= tol; }

t::Body stock() { return ops::make_stock({100.0, 60.0, 40.0}, kTol).body; }

Point3 at3(int axis, double level, const std::array<double, 2>& q) {
  if (axis == 0) return Point3{level, q[0], q[1]};
  if (axis == 1) return Point3{q[0], level, q[1]};
  return Point3{q[0], q[1], level};
}

// The index of the face whose role is `role`, or -1; -2 if two faces have it.
int face_with(const std::vector<std::string>& roles, const std::string& role) {
  int found = -1;
  for (std::size_t f = 0; f < roles.size(); ++f) {
    if (roles[f] != role) continue;
    if (found != -1) return -2;
    found = static_cast<int>(f);
  }
  return found;
}

double axis_dist(const t::Body& b, int f, Point3 p) {
  const g::Cylinder& c = b.cylinders[b.faces[static_cast<std::size_t>(f)].surface.index];
  const Vec3 d = p - c.frame.origin;
  const Vec3 n = c.frame.normal;
  return cad::math::length(d - n * cad::math::dot(d, n));
}

// Triangle and concave outline, anticlockwise in (u, v); in kEll the corner at (30, 21) — point 4 —
// is the reflex one.
const Pts kTri = {{30.0, 20.0}, {52.0, 22.0}, {41.0, 34.0}};
const Pts kEll = {{20.0, 10.0}, {40.0, 10.0}, {40.0, 20.0}, {30.0, 21.0}, {31.0, 30.0}, {20.0, 30.0}};

struct Dir {
  Vec3 access;
  int axis;
  double top;
};
const Dir kDirs[] = {
    {{0.0, 0.0, 1.0}, 2, 40.0}, {{0.0, 0.0, -1.0}, 2, 0.0}, {{0.0, 1.0, 0.0}, 1, 60.0},
    {{0.0, -1.0, 0.0}, 1, 0.0}, {{1.0, 0.0, 0.0}, 0, 100.0}, {{-1.0, 0.0, 0.0}, 0, 0.0},
};

// The roles of pocket r, cut from points p, are right: checked on the geometry. `reflex` is the
// file number (from 1) of the one reflex point, 0 for none.
bool roles_right(const ops::RecessOpResult& r, const Pts& p, const Dir& d, double radius, std::size_t reflex) {
  const std::vector<std::string> roles = ops::rounded_polygon_roles(r.body, r.topo, r.reversed);
  const std::size_t n = p.size();
  if (roles.size() != r.body.faces.size()) return false;
  std::size_t named = 0;
  for (const std::string& s : roles)
    if (!s.empty()) ++named;
  // The floor, n walls, and a corner for every point but the reflex one.
  if (named != 1 + n + (reflex == 0 ? n : n - 1)) return false;
  if (face_with(roles, "floor") != static_cast<int>(r.topo.floor.index)) return false;
  for (std::size_t e = 1; e <= n; ++e) {
    const int f = face_with(roles, "wall[" + std::to_string(e) + "]");
    if (f < 0) return false;
    const t::Face& face = r.body.faces[static_cast<std::size_t>(f)];
    if (face.surface.kind != t::SurfaceKind::plane) return false;
    const g::Plane& pl = r.body.planes[face.surface.index];
    // Through the file's points e and e + 1 (from 1), and through no other.
    for (std::size_t i = 0; i < n; ++i) {
      const bool on = near(g::signed_distance(pl, at3(d.axis, d.top, p[i])), 0.0, 1e-9);
      const bool want = i == e - 1 || i == e % n;
      if (on != want) return false;
    }
  }
  for (std::size_t q = 1; q <= n; ++q) {
    const int f = face_with(roles, "corner[" + std::to_string(q) + "]");
    if (q == reflex) {
      if (f != -1) return false;
      continue;
    }
    if (f < 0) return false;
    if (r.body.faces[static_cast<std::size_t>(f)].surface.kind != t::SurfaceKind::cylinder) return false;
    // The cylinder at point q: its axis is nearer that point than any other point of the file.
    const double dq = axis_dist(r.body, f, at3(d.axis, d.top, p[q - 1]));
    if (!(dq > radius)) return false;
    for (std::size_t i = 0; i < n; ++i)
      if (i != q - 1 && !(axis_dist(r.body, f, at3(d.axis, d.top, p[i])) > dq + 1.0)) return false;
  }
  return true;
}

}  // namespace

CAD_TEST(triangle_from_the_top) {
  const ops::RecessOpResult r =
      ops::rounded_polygon_pocket(stock(), Vec3{0.0, 0.0, 1.0}, std::span<const std::array<double, 2>>(kTri.data(), 3), 5.0, 1.5, kTol);
  CAD_REQUIRE(r.error == ops::RecessOpError::none && r.topo.walls.size() == 6u && !r.reversed);
  const std::vector<std::string> roles = ops::rounded_polygon_roles(r.body, r.topo, false);
  CAD_REQUIRE(roles.size() == r.body.faces.size());
  // The walls follow the ring: corner 1, wall 1, corner 2, wall 2, corner 3, wall 3.
  const char* want[] = {"corner[1]", "wall[1]", "corner[2]", "wall[2]", "corner[3]", "wall[3]"};
  for (std::size_t k = 0; k < 6; ++k) CAD_CHECK(roles[r.topo.walls[k].index] == want[k]);
  CAD_CHECK(roles[r.topo.floor.index] == "floor");
  for (std::size_t f = 0; f < 6; ++f) CAD_CHECK(roles[f].empty());  // the stock's faces
  // Told the list ran the other way, the same walls are numbered from the other end: the ring's
  // corner 0 is still the file's point 1, its side 0 the file's closing edge.
  const std::vector<std::string> rev = ops::rounded_polygon_roles(r.body, r.topo, true);
  const char* want_rev[] = {"corner[1]", "wall[3]", "corner[3]", "wall[2]", "corner[2]", "wall[1]"};
  for (std::size_t k = 0; k < 6; ++k) CAD_CHECK(rev[r.topo.walls[k].index] == want_rev[k]);
  CAD_CHECK(rev[r.topo.floor.index] == "floor");
}

CAD_TEST(every_direction_and_winding) {
  int reversed_seen = 0;
  for (const Dir& d : kDirs) {
    for (const bool flip : {false, true}) {
      {
        const Pts p = flip ? Pts(kTri.rbegin(), kTri.rend()) : kTri;
        const ops::RecessOpResult r = ops::rounded_polygon_pocket(
            stock(), d.access, std::span<const std::array<double, 2>>(p.data(), p.size()), 5.0, 1.25, kTol);
        CAD_REQUIRE(r.error == ops::RecessOpError::none);
        CAD_CHECK(roles_right(r, p, d, 1.25, 0));
        if (r.reversed) ++reversed_seen;
      }
      {
        const Pts p = flip ? Pts(kEll.rbegin(), kEll.rend()) : kEll;
        // The reflex point (30, 21) is the file's point 4, or point 3 of the list turned round.
        const ops::RecessOpResult r = ops::rounded_polygon_pocket(
            stock(), d.access, std::span<const std::array<double, 2>>(p.data(), p.size()), 5.0, 1.25, kTol);
        CAD_REQUIRE(r.error == ops::RecessOpError::none && r.topo.walls.size() == 11u);
        CAD_CHECK(roles_right(r, p, d, 1.25, flip ? 3u : 4u));
        if (r.reversed) ++reversed_seen;
      }
    }
  }
  CAD_CHECK(reversed_seen == 12);
}

CAD_TEST(no_rounded_corner) {
  // A sharp polygon pocket has planar walls only: the roles are polygon_roles'.
  for (const bool reversed : {false, true}) {
    const ops::RecessOpResult r =
        ops::polygon_pocket(stock(), Vec3{0.0, 0.0, 1.0}, std::span<const std::array<double, 2>>(kEll.data(), 6), 5.0, kTol);
    CAD_REQUIRE(r.error == ops::RecessOpError::none);
    CAD_CHECK(ops::rounded_polygon_roles(r.body, r.topo, reversed) == ops::polygon_roles(r.body, r.topo, reversed));
  }
}
