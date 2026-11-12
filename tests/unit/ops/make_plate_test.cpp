// make_plate_test.cpp — acceptance tests for T-103: make_plate in cad/ops/plate.hpp.
//
// - errors: make_prism's error (and crossing) first, then check_plate_holes' result, body and cuts
//   empty;
// - no holes: the body is make_prism's, record for record;
// - the fixed sequence: the body equals make_prism, then per hole add_through_hole with the hole raised
//   by height and depth -height, the side planes and the new edges' lines by the formulas of the task,
//   record for record (doubles compared by bits);
// - a plate with one square hole: counts, validity, side normals into the hole, volume;
// - random plates in random frames: validity, genus, volume, and a closed oriented mesh.
#include "cad/ops/plate.hpp"
#include "cad_test.hpp"

#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <string>
#include <vector>

#include "cad/geom/line.hpp"
#include "cad/geom/plane.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/mesh/body_mesh.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/ops/prism.hpp"
#include "cad/ops/through_hole.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"
#include "cad/topo/volume.hpp"

namespace t = cad::topo;
namespace ops = cad::ops;
using cad::math::Point3;
using cad::math::Vec3;
using Poly = std::vector<Point3>;

namespace {

const double kTol = 1e-7;

std::uint64_t bits(double x) { return std::bit_cast<std::uint64_t>(x); }

Poly sq(double x0, double y0, double x1, double y1, double z = 0.0) {
  return {{x0, y0, z}, {x1, y0, z}, {x1, y1, z}, {x0, y1, z}};
}

// Every field of every record and every plane and line, as text (doubles as hex floats): equal text
// means equal bodies.
std::string dump(const t::Body& b) {
  std::string s;
  char buf[512];
  auto h = [](std::uint32_t i) { return std::to_string(i == t::kInvalidIndex ? -1LL : static_cast<long long>(i)); };
  std::snprintf(buf, sizeof buf, "tol %a first_lump %s\n", b.tol, h(b.first_lump.index).c_str());
  s += buf;
  for (const auto& r : b.lumps) s += "L " + h(r.first_shell.index) + " " + h(r.next.index) + " " + std::to_string(r.alive) + "\n";
  for (const auto& r : b.shells)
    s += "S " + h(r.lump.index) + " " + h(r.first_face.index) + " " + h(r.next.index) + " " + std::to_string(r.alive) + "\n";
  for (const auto& r : b.faces)
    s += "F " + std::to_string(static_cast<int>(r.surface.kind)) + " " + h(r.surface.index) + " " + std::to_string(r.reversed) +
         " " + h(r.shell.index) + " " + h(r.first_loop.index) + " " + h(r.next.index) + " " + std::to_string(r.alive) + "\n";
  for (const auto& r : b.loops)
    s += "O " + h(r.face.index) + " " + h(r.first.index) + " " + h(r.vertex.index) + " " + h(r.next.index) + " " +
         std::to_string(r.alive) + "\n";
  for (const auto& r : b.coedges)
    s += "C " + h(r.edge.index) + " " + h(r.loop.index) + " " + h(r.next.index) + " " + h(r.prev.index) + " " +
         h(r.partner.index) + " " + std::to_string(r.reversed) + " " + std::to_string(r.alive) + "\n";
  for (const auto& r : b.edges) {
    std::snprintf(buf, sizeof buf, "E %d %s %a %a %s %s %s %a %d\n", static_cast<int>(r.curve.kind), h(r.curve.index).c_str(), r.t0,
                  r.t1, h(r.v0.index).c_str(), h(r.v1.index).c_str(), h(r.coedge.index).c_str(), r.tol, r.alive ? 1 : 0);
    s += buf;
  }
  for (const auto& r : b.vertices) {
    std::snprintf(buf, sizeof buf, "V %a %a %a %a %d\n", r.point.x, r.point.y, r.point.z, r.tol, r.alive ? 1 : 0);
    s += buf;
  }
  for (const auto& p : b.planes) {
    std::snprintf(buf, sizeof buf, "P %a %a %a | %a %a %a | %a %a %a | %a %a %a\n", p.origin.x, p.origin.y, p.origin.z,
                  p.x_dir.x, p.x_dir.y, p.x_dir.z, p.y_dir.x, p.y_dir.y, p.y_dir.z, p.normal.x, p.normal.y, p.normal.z);
    s += buf;
  }
  for (const auto& l : b.lines) {
    std::snprintf(buf, sizeof buf, "N %a %a %a | %a %a %a\n", l.origin.x, l.origin.y, l.origin.z, l.dir.x, l.dir.y, l.dir.z);
    s += buf;
  }
  s += "counts " + std::to_string(b.cylinders.size() + b.cones.size() + b.spheres.size() + b.tori.size() + b.circles.size()) +
       "\n";
  return s;
}

// The sequence of the task written out by hand.
t::Body by_hand(const Poly& base, const std::vector<Poly>& holes, Vec3 height, std::vector<ops::ThroughHole>& cuts) {
  t::Body b = ops::make_prism(base, height, kTol).body;
  for (const Poly& q : holes) {
    Poly top;
    for (const Point3& p : q) top.push_back(p + height);
    const std::size_t e0 = b.edges.size();
    const ops::ThroughHole th = *ops::add_through_hole(b, t::FaceId{0}, t::FaceId{1}, top, -height);
    for (std::size_t k = 0; k < q.size(); ++k) {
      const Vec3 d = top[(k + 1) % q.size()] - top[k];
      b.faces[th.first_side.index + k].surface =
          t::add_surface(b, *cad::geom::make_plane(top[k], cad::math::cross(d, -height), d, 0.0));
    }
    for (std::size_t i = e0; i < b.edges.size(); ++i) {
      t::Edge& e = b.edges[i];
      if (!e.alive) continue;
      const Point3 a = t::at(b, e.v0).point;
      const Point3 z = t::at(b, e.v1).point;
      e.curve = t::add_curve(b, *cad::geom::line_through(a, z, 0.0));
      e.t0 = 0.0;
      e.t1 = cad::math::length(z - a);
    }
    cuts.push_back(th);
  }
  return b;
}

bool same_cut(const ops::ThroughHole& a, const ops::ThroughHole& b) {
  return a.top_loop == b.top_loop && a.bottom_loop == b.bottom_loop && a.first_side == b.first_side &&
         a.first_top == b.first_top;
}

bool empty_body(const t::Body& b) {
  return b.faces.empty() && b.edges.empty() && b.vertices.empty() && b.planes.empty() && b.lines.empty();
}

std::uint64_t rng_state = 0x91A7EULL;
double urand() {
  rng_state = rng_state * 6364136223846793005ULL + 1442695040888963407ULL;
  return static_cast<double>(rng_state >> 11) * 0x1.0p-53;
}

// A regular m-gon about (cx, cy), anticlockwise about +z.
Poly ngon(std::size_t m, double cx, double cy, double r, double phase) {
  Poly p;
  for (std::size_t k = 0; k < m; ++k) {
    const double a = phase + 6.283185307179586 * static_cast<double>(k) / static_cast<double>(m);
    p.push_back(Point3{cx + r * std::cos(a), cy + r * std::sin(a), 0.0});
  }
  return p;
}

double area_xy(const Poly& p) {
  double a = 0.0;
  for (std::size_t k = 0; k < p.size(); ++k) {
    const Point3& u = p[k];
    const Point3& v = p[(k + 1) % p.size()];
    a += u.x * v.y - v.x * u.y;
  }
  return 0.5 * a;
}

}  // namespace

CAD_TEST(errors) {
  const Vec3 up{0, 0, 2};
  // make_prism's error first, with its crossing; holes are not looked at.
  ops::PlateBuild r = ops::make_plate({{0, 0, 0}, {1, 0, 0}}, {sq(2, 2, 4, 4)}, up, kTol);
  CAD_CHECK(r.error == ops::PlateError::prism && r.prism == ops::PrismError::too_few_points);
  CAD_CHECK(r.holes.error == ops::PlateHolesError::none && empty_body(r.body) && r.cuts.empty());
  const Poly bow{{1, 1, 0}, {5, 5, 0}, {5, 1, 0}, {1, 2, 0}};  // crossing, with an area
  r = ops::make_plate(bow, {Poly{}}, up, kTol);
  CAD_CHECK(r.error == ops::PlateError::prism && r.prism == ops::PrismError::self_intersecting);
  const cad::math::EdgePair want_x = ops::make_prism(bow, up, kTol).crossing;
  CAD_CHECK(r.crossing.i == want_x.i && r.crossing.j == want_x.j && !(r.crossing.i == 0 && r.crossing.j == 0));
  r = ops::make_plate(sq(0, 0, 10, 10), {}, Vec3{0, 0, -2}, kTol);
  CAD_CHECK(r.error == ops::PlateError::prism && r.prism == ops::PrismError::clockwise && empty_body(r.body));
  // Then check_plate_holes, its whole result.
  const std::vector<std::vector<Poly>> bad{{Poly{{1, 1, 0}}},
                                           {sq(1, 1, 2, 2), sq(4, 4, 6, 6, 1.0)},
                                           {sq(1, 1, 9, 9), sq(3, 3, 4, 4)},
                                           {sq(8, 8, 9, 9), sq(2, 2, 5, 5), sq(5, 5, 7, 7)},
                                           {sq(8, 4, 12, 6)}};
  for (const auto& holes : bad) {
    r = ops::make_plate(sq(0, 0, 10, 10), holes, up, kTol);
    const ops::PlateHolesCheck want = ops::check_plate_holes(sq(0, 0, 10, 10), holes, kTol);
    CAD_CHECK(want.error != ops::PlateHolesError::none);
    CAD_CHECK(r.error == ops::PlateError::holes && r.prism == ops::PrismError::none);
    CAD_CHECK(r.holes.error == want.error && r.holes.hole == want.hole && r.holes.other == want.other);
    CAD_CHECK(r.crossing.i == 0 && r.crossing.j == 0 && empty_body(r.body) && r.cuts.empty());
  }
}

CAD_TEST(no_holes_is_the_prism) {
  const Poly base{{0, 0, 0}, {7, 0, 0}, {9, 4, 0}, {3, 6, 0}, {-1, 3, 0}};
  const ops::PlateBuild r = ops::make_plate(base, {}, Vec3{0.5, -0.25, 3}, kTol);
  CAD_REQUIRE(r.error == ops::PlateError::none);
  CAD_CHECK(r.prism == ops::PrismError::none && r.holes.error == ops::PlateHolesError::none && r.cuts.empty());
  CAD_CHECK(dump(r.body) == dump(ops::make_prism(base, Vec3{0.5, -0.25, 3}, kTol).body));
}

CAD_TEST(fixed_sequence) {
  struct Case {
    Poly base;
    std::vector<Poly> holes;
    Vec3 height;
  };
  const std::vector<Case> cases{
      {sq(0, 0, 10, 10), {sq(2, 2, 4, 4)}, Vec3{0, 0, 2}},
      {sq(0, 0, 10, 10), {sq(1, 1, 3, 3), ngon(5, 7, 2.5, 1.5, 0.3), ngon(3, 5, 7.5, 1.5, 0.1)}, Vec3{0.25, 0.5, 2}},
      {Poly{{0, 0, 0}, {12, 0, 0}, {12, 6, 0}, {6, 9, 0}, {0, 6, 0}},
       {ngon(6, 3, 3, 2, 0.0), ngon(4, 9, 3, 1.5, 0.7)},
       Vec3{0, 0, 0.5}},
  };
  for (const Case& c : cases) {
    const ops::PlateBuild r = ops::make_plate(c.base, c.holes, c.height, kTol);
    CAD_REQUIRE(r.error == ops::PlateError::none);
    std::vector<ops::ThroughHole> want_cuts;
    const t::Body want = by_hand(c.base, c.holes, c.height, want_cuts);
    CAD_CHECK(dump(r.body) == dump(want));
    CAD_REQUIRE(r.cuts.size() == want_cuts.size());
    for (std::size_t h = 0; h < r.cuts.size(); ++h) CAD_CHECK(same_cut(r.cuts[h], want_cuts[h]));
  }
}

CAD_TEST(square_hole) {
  const Vec3 up{0, 0, 2};
  const ops::PlateBuild r = ops::make_plate(sq(0, 0, 10, 10), {sq(2, 2, 4, 4)}, up, kTol);
  CAD_REQUIRE(r.error == ops::PlateError::none);
  const t::Body& b = r.body;
  CAD_CHECK(t::check_topology(b).empty());
  CAD_CHECK(t::check_geometry(b).empty());
  long v = 0, e = 0, f = 0;
  for (const auto& x : b.vertices) v += x.alive ? 1 : 0;
  for (const auto& x : b.edges) e += x.alive ? 1 : 0;
  for (const auto& x : b.faces) f += x.alive ? 1 : 0;
  CAD_CHECK(v == 16 && e == 24 && f == 10);
  // Every live face and edge has its geometry.
  for (const auto& x : b.faces)
    if (x.alive) CAD_CHECK(x.surface.kind == t::SurfaceKind::plane);
  for (const auto& x : b.edges)
    if (x.alive) CAD_CHECK(x.curve.kind == t::CurveKind::line);
  // The hole's top points are the hole raised by height, exactly; its sides face into the hole.
  CAD_REQUIRE(r.cuts.size() == 1u);
  const ops::ThroughHole& th = r.cuts[0];
  const Poly hole = sq(2, 2, 4, 4);
  for (std::uint32_t k = 0; k < 4; ++k) {
    const Point3 p = t::at(b, t::VertexId{th.first_top.index + k}).point;
    CAD_CHECK(bits(p.z) == bits(2.0) && bits(p.x) == bits(hole[k].x) && bits(p.y) == bits(hole[k].y));
    const t::Face& side = t::at(b, t::FaceId{th.first_side.index + k});
    const cad::geom::Plane& pl = b.planes[side.surface.index];
    CAD_CHECK(cad::math::dot(pl.normal, Point3{3, 3, 1} - pl.origin) > 0.5);
  }
  const std::optional<double> vol = t::polyhedron_volume(b);
  CAD_REQUIRE(vol.has_value());
  CAD_CHECK(std::fabs(*vol - 192.0) <= 1e-12);
}

CAD_TEST(random_plates) {
  for (int trial = 0; trial < 60; ++trial) {
    // A 2x2 grid of cells over a 10 x 10 base; a hole in some cells, none touching.
    const double th = 0.5 + 3.0 * urand();
    const Poly base = sq(0, 0, 10, 10);
    std::vector<Poly> holes;
    for (int cell = 0; cell < 4; ++cell) {
      if (urand() < 0.3) continue;
      const double cx = 2.5 + 5.0 * static_cast<double>(cell % 2);
      const double cy = 2.5 + 5.0 * static_cast<double>(cell / 2);
      holes.push_back(ngon(3 + static_cast<std::size_t>(urand() * 6.0), cx, cy, 0.5 + 1.5 * urand(), 6.0 * urand()));
    }
    double want = area_xy(base) * th;
    for (const Poly& hl : holes) want -= area_xy(hl) * th;
    const double ang = 6.0 * urand();
    const double tilt = 1.5 * urand();
    auto rot = [&](Point3 p) {
      const double x1 = p.x * std::cos(ang) - p.y * std::sin(ang);
      const double y1 = p.x * std::sin(ang) + p.y * std::cos(ang);
      const double y2 = y1 * std::cos(tilt) - p.z * std::sin(tilt);
      const double z2 = y1 * std::sin(tilt) + p.z * std::cos(tilt);
      return Point3{x1 + 3.0, y2 - 1.0, z2 + 0.5};
    };
    const Vec3 hv = rot(Point3{0.0, 0.0, th}) - rot(Point3{0.0, 0.0, 0.0});
    Poly rb;
    for (const Point3& p : base) rb.push_back(rot(p));
    std::vector<Poly> rh;
    for (const Poly& hl : holes) {
      Poly q;
      for (const Point3& p : hl) q.push_back(rot(p));
      rh.push_back(q);
    }
    const ops::PlateBuild r = ops::make_plate(rb, rh, hv, kTol);
    CAD_REQUIRE(r.error == ops::PlateError::none);
    const t::Body& b = r.body;
    CAD_CHECK(t::check_topology(b).empty());
    CAD_CHECK(t::check_geometry(b).empty());
    long v = 0, e = 0, f = 0, l = 0;
    for (const auto& x : b.vertices) v += x.alive ? 1 : 0;
    for (const auto& x : b.edges) e += x.alive ? 1 : 0;
    for (const auto& x : b.faces) f += x.alive ? 1 : 0;
    for (const auto& x : b.loops) l += x.alive ? 1 : 0;
    CAD_CHECK(v - e + 2 * f - l == 2 - 2 * static_cast<long>(holes.size()));
    CAD_CHECK(r.cuts.size() == holes.size());
    const std::optional<double> vol = t::polyhedron_volume(b);
    CAD_REQUIRE(vol.has_value());
    CAD_CHECK(std::fabs(*vol - want) <= 1e-9 * want);
    const cad::mesh::MeshBuild mb = cad::mesh::mesh_polyhedron(b);
    CAD_REQUIRE(mb.error == cad::mesh::MeshError::none);
    CAD_CHECK(cad::mesh::is_closed_oriented(mb.mesh));
    CAD_CHECK(std::fabs(cad::mesh::mesh_volume(mb.mesh) - want) <= 1e-9 * want);
  }
}
