// rim_chamfer_test.cpp — acceptance tests for T-310: add_rim_chamfer in cad/ops/rim_chamfer.hpp
// (D-027) — a 45 degree chamfer on a full-circle edge between a plane face and a coaxial cylinder.
//
// - the rim of a round boss, at either end and at both: the end circle shrinks, the wall's face
//   becomes a cone and a new face keeps the cylinder; a valid body with the right volume;
// - the mouth of a round hole: the opening widens and the cone is reversed;
// - a stepped shaft: its two ends and the outer rim of its shoulder take a chamfer; the inside
//   corner under the shoulder is refused as concave, and so is the bottom of a hole;
// - the checks in order, each leaving the body as it was.
#include "cad/ops/rim_chamfer.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

#include "cad/geom/circle.hpp"
#include "cad/geom/cone.hpp"
#include "cad/geom/cylinder.hpp"
#include "cad/geom/plane.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/mesh/curved_mesh.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/ops/cylinder_solid.hpp"
#include "cad/ops/recess_op.hpp"
#include "cad/ops/stock.hpp"
#include "cad/ops/turned_solid.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"

namespace t = cad::topo;
namespace g = cad::geom;
namespace ops = cad::ops;
using cad::math::Point3;
using cad::math::Vec3;
using E = ops::RimChamferError;

namespace {

const double kTol = 1e-6;
const double kPi = 3.14159265358979323846;
const double kInf = std::numeric_limits<double>::infinity();
const double kNan = std::numeric_limits<double>::quiet_NaN();

bool near(double a, double b, double tol = 1e-9) { return std::fabs(a - b) <= tol; }
bool at_point(Point3 p, double x, double y, double z) { return near(p.x, x) && near(p.y, y) && near(p.z, z); }
bool same(Vec3 a, double x, double y, double z) { return a.x == x && a.y == y && a.z == z; }

bool valid(const t::Body& b) { return t::check_topology(b).empty() && t::check_geometry(b).empty(); }

double volume(const t::Body& b) {
  const cad::mesh::CurvedMesh cm = cad::mesh::mesh_body(b, 512);
  if (cm.error != cad::mesh::CurvedMeshError::none || !cad::mesh::is_closed_oriented(cm.mesh)) return -1.0;
  return cad::mesh::mesh_volume(cm.mesh);
}

// The volume of a frustum of radii a and b and height h.
double frustum(double a, double b, double h) { return kPi * h * (a * a + a * b + b * b) / 3.0; }

std::size_t live_faces(const t::Body& b) {
  std::size_t n = 0;
  for (const t::Face& f : b.faces) n += f.alive ? 1u : 0u;
  return n;
}

// The closed circle edge of plane face f with this radius; invalid when there is none.
t::EdgeId rim_of(const t::Body& b, t::FaceId f, double radius) {
  for (t::LoopId l = t::at(b, f).first_loop; l.valid(); l = t::at(b, l).next) {
    const t::CoedgeId c0 = t::at(b, l).first;
    t::CoedgeId c = c0;
    do {
      const t::Edge& e = t::at(b, t::at(b, c).edge);
      if (e.v0 == e.v1 && e.curve.kind == t::CurveKind::circle && near(b.circles[e.curve.index].radius, radius))
        return t::at(b, c).edge;
      c = t::at(b, c).next;
    } while (!(c == c0));
  }
  return t::EdgeId{};
}

// The plane face whose outward normal has this z and whose plane is at height z0.
t::FaceId plane_at(const t::Body& b, double z0, double nz) {
  for (std::size_t f = 0; f < b.faces.size(); ++f) {
    const t::Face& fa = b.faces[f];
    if (!fa.alive || fa.surface.kind != t::SurfaceKind::plane) continue;
    const g::Plane& P = b.planes[fa.surface.index];
    if (near(P.origin.z, z0) && near((fa.reversed ? -1.0 : 1.0) * P.normal.z, nz)) return t::make_handle<t::FaceTag>(static_cast<std::uint32_t>(f));
  }
  return t::FaceId{};
}

// A boss about (50, 30): radius 20, z 0 .. 20. Volume 8000 pi.
t::Body boss() { return ops::make_cylinder_solid(g::Plane{}, 50.0, 30.0, 20.0, 20.0, kTol).body; }

// A shaft about the z axis: radius 10 for z 0 .. 20, radius 6 for z 20 .. 50.
t::Body shaft() {
  const std::vector<ops::TurnSection> s = {{10.0, 10.0, 20.0}, {6.0, 6.0, 30.0}};
  return ops::make_turned_solid(g::Plane{}, 0.0, 0.0, s, kTol).body;
}

// add_rim_chamfer refused with `e` and changed nothing.
bool refused(const t::Body& before, t::EdgeId rim, double size, E e, double tol = kTol) {
  t::Body b = before;
  const ops::RimChamferBuild r = ops::add_rim_chamfer(b, rim, size, tol);
  return r.error == e && !r.chamfer.valid() && !r.wall.valid() && !r.edge.valid() && !r.vertex.valid() &&
         b.faces.size() == before.faces.size() && b.edges.size() == before.edges.size() &&
         b.vertices.size() == before.vertices.size() && b.coedges.size() == before.coedges.size() &&
         b.cones.size() == before.cones.size() && b.circles.size() == before.circles.size() &&
         b.lines.size() == before.lines.size() && valid(b) && near(volume(b), volume(before), 1e-9);
}

}  // namespace

CAD_TEST(the_rim_of_a_boss) {
  const t::Body b0 = boss();
  CAD_REQUIRE(b0.faces.size() == 3u && valid(b0));
  const double cut = kPi * 400.0 * 2.0 - frustum(20.0, 18.0, 2.0);  // what a 2 mm chamfer removes
  {  // the top rim (z = 20)
    t::Body b = b0;
    const t::FaceId top = plane_at(b, 20.0, 1.0);
    const t::EdgeId rim = rim_of(b, top, 20.0);
    CAD_REQUIRE(top.valid() && rim.valid());
    const ops::RimChamferBuild r = ops::add_rim_chamfer(b, rim, 2.0, kTol);
    CAD_REQUIRE(r.error == E::none && valid(b));
    CAD_CHECK(b.faces.size() == 4u && r.wall.index == 3u && r.chamfer.index < 3u && !(r.chamfer == top));
    CAD_CHECK(r.vertex.index == b.vertices.size() - 1u && r.edge.index == b.edges.size() - 1u);
    // The cone: not reversed (a boss), its frame at the narrow end — the rim — opening downward.
    const t::Face& cf = t::at(b, r.chamfer);
    CAD_REQUIRE(cf.surface.kind == t::SurfaceKind::cone && !cf.reversed);
    const g::Cone& k = b.cones[cf.surface.index];
    CAD_CHECK(at_point(k.frame.origin, 50.0, 30.0, 20.0) && same(k.frame.normal, 0.0, 0.0, -1.0) && near(k.radius, 18.0) &&
              near(k.half_angle, kPi / 4.0));
    // A right-handed frame: x_dir, then y_dir = normal x x_dir.
    CAD_CHECK(same(k.frame.x_dir, 1.0, 0.0, 0.0) && same(k.frame.y_dir, 0.0, -1.0, 0.0));
    // What is left of the wall is still the cylinder.
    const t::Face& wf = t::at(b, r.wall);
    CAD_REQUIRE(wf.surface.kind == t::SurfaceKind::cylinder && !wf.reversed);
    CAD_CHECK(near(b.cylinders[wf.surface.index].radius, 20.0));
    // The rim shrank; the new circle is where the cone meets the wall.
    const t::Edge& re = t::at(b, rim);
    CAD_CHECK(near(b.circles[re.curve.index].radius, 18.0) && near(t::at(b, re.v0).point.z, 20.0));
    const Point3 q = t::at(b, re.v0).point;
    CAD_CHECK(near(std::hypot(q.x - 50.0, q.y - 30.0), 18.0));
    const t::Edge& me = t::at(b, r.edge);
    CAD_REQUIRE(me.curve.kind == t::CurveKind::circle && me.v0 == r.vertex && me.v1 == r.vertex);
    CAD_CHECK(near(b.circles[me.curve.index].radius, 20.0) && at_point(b.circles[me.curve.index].frame.origin, 50.0, 30.0, 18.0));
    const Point3 mp = t::at(b, r.vertex).point;
    CAD_CHECK(near(mp.z, 18.0) && near(std::hypot(mp.x - 50.0, mp.y - 30.0), 20.0));
    const double exact = kPi * 8000.0 - cut;
    const double v = volume(b);
    CAD_CHECK(v > 0.0 && std::fabs(v - exact) < 1e-4 * exact);
  }
  {  // the bottom rim (z = 0): the cone opens upward
    t::Body b = b0;
    const t::EdgeId rim = rim_of(b, plane_at(b, 0.0, -1.0), 20.0);
    CAD_REQUIRE(rim.valid());
    const ops::RimChamferBuild r = ops::add_rim_chamfer(b, rim, 2.0, kTol);
    CAD_REQUIRE(r.error == E::none && valid(b));
    const g::Cone& k = b.cones[t::at(b, r.chamfer).surface.index];
    CAD_CHECK(at_point(k.frame.origin, 50.0, 30.0, 0.0) && same(k.frame.normal, 0.0, 0.0, 1.0) && near(k.radius, 18.0));
    CAD_CHECK(near(t::at(b, r.vertex).point.z, 2.0));
    const double exact = kPi * 8000.0 - cut;
    const double v = volume(b);
    CAD_CHECK(v > 0.0 && std::fabs(v - exact) < 1e-4 * exact);
  }
  {  // the same end face stored the other way round: its plane's normal negated and the face
     // reversed. The outward normal is what counts, so the result is the same.
    t::Body b = b0;
    const t::FaceId top = plane_at(b, 20.0, 1.0);
    g::Plane& P = b.planes[t::at(b, top).surface.index];
    P.y_dir = -P.y_dir;
    P.normal = -P.normal;
    t::at(b, top).reversed = true;
    CAD_REQUIRE(valid(b) && plane_at(b, 20.0, 1.0) == top);
    const ops::RimChamferBuild r = ops::add_rim_chamfer(b, rim_of(b, top, 20.0), 2.0, kTol);
    CAD_REQUIRE(r.error == E::none && valid(b));
    const g::Cone& k = b.cones[t::at(b, r.chamfer).surface.index];
    CAD_CHECK(at_point(k.frame.origin, 50.0, 30.0, 20.0) && same(k.frame.normal, 0.0, 0.0, -1.0) && near(k.radius, 18.0));
    CAD_CHECK(near(t::at(b, r.vertex).point.z, 18.0));
    const double exact = kPi * 8000.0 - cut;
    const double v = volume(b);
    CAD_CHECK(v > 0.0 && std::fabs(v - exact) < 1e-4 * exact);
  }
  {  // one end, then the circle where its cone meets the wall: neither face there is a plane
    t::Body b = b0;
    const ops::RimChamferBuild r = ops::add_rim_chamfer(b, rim_of(b, plane_at(b, 20.0, 1.0), 20.0), 2.0, kTol);
    CAD_REQUIRE(r.error == E::none);
    CAD_CHECK(refused(b, r.edge, 1.0, E::not_rim));
  }
  {  // both ends, then the first again: its wall is a cone now, so its rim is no rim of a cylinder
    t::Body b = b0;
    const t::EdgeId top = rim_of(b, plane_at(b, 20.0, 1.0), 20.0), bottom = rim_of(b, plane_at(b, 0.0, -1.0), 20.0);
    CAD_REQUIRE(ops::add_rim_chamfer(b, top, 2.0, kTol).error == E::none);
    const ops::RimChamferBuild r = ops::add_rim_chamfer(b, bottom, 3.0, kTol);
    CAD_REQUIRE(r.error == E::none && valid(b) && b.faces.size() == 5u);
    const double exact = kPi * 8000.0 - cut - (kPi * 400.0 * 3.0 - frustum(20.0, 17.0, 3.0));
    const double v = volume(b);
    CAD_CHECK(v > 0.0 && std::fabs(v - exact) < 1e-4 * exact);
    CAD_CHECK(refused(b, top, 1.0, E::not_rim));
    // The new circle between a cone and the cylinder is no rim either: neither face is a plane.
    CAD_CHECK(refused(b, r.edge, 1.0, E::not_rim));
  }
}

CAD_TEST(the_mouth_of_a_hole) {
  const t::Body s = ops::make_stock({100.0, 60.0, 20.0}, kTol).body;
  {
    ops::RecessOpResult h = ops::round_hole(s, Vec3{0.0, 0.0, 1.0}, {50.0, 30.0}, 3.0, 10.0, kTol);
    CAD_REQUIRE(h.error == ops::RecessOpError::none);
    const t::EdgeId rim = h.topo.top_edges[0];
    const ops::RimChamferBuild r = ops::add_rim_chamfer(h.body, rim, 1.0, kTol);
    CAD_REQUIRE(r.error == E::none && valid(h.body) && h.body.faces.size() == 9u);
    CAD_CHECK(r.chamfer == h.topo.walls[0] && r.wall.index == 8u);
    // The cone: reversed (a hole), its frame at the narrow end 1 below the face, opening upward.
    const t::Face& cf = t::at(h.body, r.chamfer);
    CAD_REQUIRE(cf.surface.kind == t::SurfaceKind::cone && cf.reversed);
    const g::Cone& k = h.body.cones[cf.surface.index];
    CAD_CHECK(at_point(k.frame.origin, 50.0, 30.0, 19.0) && same(k.frame.normal, 0.0, 0.0, 1.0) && near(k.radius, 3.0) &&
              near(k.half_angle, kPi / 4.0));
    CAD_CHECK(same(k.frame.x_dir, 1.0, 0.0, 0.0) && same(k.frame.y_dir, 0.0, 1.0, 0.0));
    CAD_CHECK(t::at(h.body, r.wall).surface.kind == t::SurfaceKind::cylinder && t::at(h.body, r.wall).reversed);
    // The opening widened to radius 4.
    CAD_CHECK(near(h.body.circles[t::at(h.body, rim).curve.index].radius, 4.0));
    CAD_CHECK(at_point(t::at(h.body, h.topo.top[0]).point, 54.0, 30.0, 20.0) && at_point(t::at(h.body, r.vertex).point, 53.0, 30.0, 19.0));
    const double exact = 120000.0 - kPi * 9.0 * 9.0 - frustum(4.0, 3.0, 1.0);
    const double v = volume(h.body);
    CAD_CHECK(v > 0.0 && std::fabs(v - exact) < 1e-6 * exact);
  }
  {  // from below and from the side: the cone opens along the face's own outward normal
    ops::RecessOpResult h = ops::round_hole(s, Vec3{0.0, 0.0, -1.0}, {30.0, 20.0}, 2.0, 8.0, kTol);
    CAD_REQUIRE(h.error == ops::RecessOpError::none);
    ops::RimChamferBuild r = ops::add_rim_chamfer(h.body, h.topo.top_edges[0], 0.5, kTol);
    CAD_REQUIRE(r.error == E::none && valid(h.body));
    const g::Cone& k = h.body.cones[t::at(h.body, r.chamfer).surface.index];
    CAD_CHECK(at_point(k.frame.origin, 30.0, 20.0, 0.5) && same(k.frame.normal, 0.0, 0.0, -1.0) && near(k.radius, 2.0));
    ops::RecessOpResult x = ops::round_hole(s, Vec3{1.0, 0.0, 0.0}, {25.0, 10.0}, 2.0, 8.0, kTol);
    CAD_REQUIRE(x.error == ops::RecessOpError::none);
    r = ops::add_rim_chamfer(x.body, x.topo.top_edges[0], 0.5, kTol);
    CAD_REQUIRE(r.error == E::none && valid(x.body));
    const g::Cone& kx = x.body.cones[t::at(x.body, r.chamfer).surface.index];
    CAD_CHECK(at_point(kx.frame.origin, 99.5, 25.0, 10.0) && same(kx.frame.normal, 1.0, 0.0, 0.0));
    const double exact = 120000.0 - kPi * 4.0 * 7.5 - frustum(2.5, 2.0, 0.5);
    const double v = volume(x.body);
    CAD_CHECK(v > 0.0 && std::fabs(v - exact) < 1e-6 * exact);
  }
  {  // the bottom of the hole is an inside corner
    const ops::RecessOpResult h = ops::round_hole(s, Vec3{0.0, 0.0, 1.0}, {50.0, 30.0}, 3.0, 10.0, kTol);
    CAD_REQUIRE(h.error == ops::RecessOpError::none);
    CAD_CHECK(refused(h.body, h.topo.bottom_edges[0], 1.0, E::concave));
  }
}

CAD_TEST(a_stepped_shaft) {
  const t::Body b0 = shaft();
  CAD_REQUIRE(!b0.faces.empty() && valid(b0));
  const double whole = kPi * (100.0 * 20.0 + 36.0 * 30.0);
  const t::FaceId start = plane_at(b0, 0.0, -1.0), shoulder = plane_at(b0, 20.0, 1.0), end = plane_at(b0, 50.0, 1.0);
  CAD_REQUIRE(start.valid() && shoulder.valid() && end.valid());
  struct Case {
    t::FaceId face;
    double radius, z_mid;
  };
  // The start's rim, the shoulder's outer rim and the end's rim: 1 mm each.
  for (const Case& c : {Case{start, 10.0, 1.0}, Case{shoulder, 10.0, 19.0}, Case{end, 6.0, 49.0}}) {
    t::Body b = b0;
    const t::EdgeId rim = rim_of(b, c.face, c.radius);
    CAD_REQUIRE(rim.valid());
    const ops::RimChamferBuild r = ops::add_rim_chamfer(b, rim, 1.0, kTol);
    CAD_REQUIRE(r.error == E::none && valid(b) && live_faces(b) == live_faces(b0) + 1u);
    CAD_CHECK(near(t::at(b, r.vertex).point.z, c.z_mid) && near(b.circles[t::at(b, rim).curve.index].radius, c.radius - 1.0));
    CAD_CHECK(t::at(b, r.chamfer).surface.kind == t::SurfaceKind::cone && !t::at(b, r.chamfer).reversed);
    const double exact = whole - (kPi * c.radius * c.radius - frustum(c.radius, c.radius - 1.0, 1.0));
    const double v = volume(b);
    CAD_CHECK(v > 0.0 && std::fabs(v - exact) < 1e-4 * exact);
  }
  // The shoulder's inner circle is where the thin section rises from it: an inside corner.
  CAD_CHECK(refused(b0, rim_of(b0, shoulder, 6.0), 1.0, E::concave));
  // All three, one after another.
  t::Body b = b0;
  CAD_REQUIRE(ops::add_rim_chamfer(b, rim_of(b, start, 10.0), 1.0, kTol).error == E::none);
  CAD_REQUIRE(ops::add_rim_chamfer(b, rim_of(b, shoulder, 10.0), 1.0, kTol).error == E::none);
  CAD_REQUIRE(ops::add_rim_chamfer(b, rim_of(b, end, 6.0), 1.0, kTol).error == E::none);
  CAD_CHECK(valid(b) && live_faces(b) == live_faces(b0) + 3u);
  const double exact = whole - 2.0 * (kPi * 100.0 - frustum(10.0, 9.0, 1.0)) - (kPi * 36.0 - frustum(6.0, 5.0, 1.0));
  const double v = volume(b);
  CAD_CHECK(v > 0.0 && std::fabs(v - exact) < 1e-4 * exact);
}

CAD_TEST(the_checks_in_order) {
  const t::Body b0 = boss();
  const t::EdgeId rim = rim_of(b0, plane_at(b0, 20.0, 1.0), 20.0);
  CAD_REQUIRE(rim.valid());
  // The edge first, whatever the size: out of range, or not a closed circle.
  CAD_CHECK(refused(b0, t::make_handle<t::EdgeTag>(static_cast<std::uint32_t>(b0.edges.size())), kNan, E::bad_edge));
  CAD_CHECK(refused(b0, t::make_handle<t::EdgeTag>(4000000000u), kNan, E::bad_edge));
  CAD_CHECK(refused(b0, t::EdgeId{}, 1.0, E::bad_edge));
  {
    // The boss's seam is a line from one rim's vertex to the other's.
    t::EdgeId seam{};
    for (std::size_t e = 0; e < b0.edges.size(); ++e)
      if (b0.edges[e].alive && !(b0.edges[e].v0 == b0.edges[e].v1)) seam = t::make_handle<t::EdgeTag>(static_cast<std::uint32_t>(e));
    CAD_REQUIRE(seam.valid());
    CAD_CHECK(refused(b0, seam, kNan, E::bad_edge));
    // The corner of a rounded pocket is an arc of a circle, not a full one.
    const ops::RecessOpResult pk = ops::rounded_pocket(ops::make_stock({100.0, 60.0, 20.0}, kTol).body, Vec3{0.0, 0.0, 1.0},
                                                        {50.0, 30.0}, {40.0, 12.0}, 3.0, 8.0, kTol);
    CAD_REQUIRE(pk.error == ops::RecessOpError::none);
    int arcs = 0;
    for (const t::EdgeId e : pk.topo.top_edges) {
      if (t::at(pk.body, e).curve.kind != t::CurveKind::circle) continue;
      ++arcs;
      CAD_CHECK(refused(pk.body, e, 0.5, E::bad_edge));
    }
    CAD_CHECK(arcs == 4);
    // A block has no circle at all.
    const t::Body s = ops::make_stock({100.0, 60.0, 20.0}, kTol).body;
    CAD_CHECK(refused(s, t::make_handle<t::EdgeTag>(0), 1.0, E::bad_edge));
  }
  // The size: finite and more than tol.
  for (const double size : {0.0, -1.0, kInf, -kInf, kNan, kTol, 0.5 * kTol}) CAD_CHECK(refused(b0, rim, size, E::bad_size));
  CAD_CHECK(refused(b0, rim, 0.5, E::bad_size, 1.0));
  // Too big: it must leave more than tol of the wall (20 high) and of the end face (radius 20).
  CAD_CHECK(refused(b0, rim, 20.0, E::too_big));
  CAD_CHECK(refused(b0, rim, 25.0, E::too_big));
  CAD_CHECK(refused(b0, rim, 20.0 - 0.5 * kTol, E::too_big));
  {
    t::Body b = b0;
    CAD_CHECK(ops::add_rim_chamfer(b, rim, 19.9, kTol).error == E::none && valid(b));
  }
  {  // a flat disc, radius 20 and 5 high: the wall runs out first; a pin, radius 2 and 20 high: the end face does
    const t::Body disc = ops::make_cylinder_solid(g::Plane{}, 0.0, 0.0, 20.0, 5.0, kTol).body;
    const t::EdgeId dr = rim_of(disc, plane_at(disc, 5.0, 1.0), 20.0);
    CAD_CHECK(refused(disc, dr, 5.0, E::too_big) && refused(disc, dr, 6.0, E::too_big));
    t::Body d = disc;
    CAD_CHECK(ops::add_rim_chamfer(d, dr, 4.9, kTol).error == E::none && valid(d));
    const t::Body pin = ops::make_cylinder_solid(g::Plane{}, 0.0, 0.0, 2.0, 20.0, kTol).body;
    const t::EdgeId pr = rim_of(pin, plane_at(pin, 20.0, 1.0), 2.0);
    CAD_CHECK(refused(pin, pr, 2.0, E::too_big) && refused(pin, pr, 3.0, E::too_big));
    t::Body p = pin;
    CAD_CHECK(ops::add_rim_chamfer(p, pr, 1.9, kTol).error == E::none && valid(p));
  }
  {  // a hole's mouth may widen as far as the wall's height allows: there is no end face to use up
    const t::Body s = ops::make_stock({100.0, 60.0, 20.0}, kTol).body;
    const ops::RecessOpResult h = ops::round_hole(s, Vec3{0.0, 0.0, 1.0}, {50.0, 30.0}, 3.0, 10.0, kTol);
    CAD_REQUIRE(h.error == ops::RecessOpError::none);
    CAD_CHECK(refused(h.body, h.topo.top_edges[0], 10.0, E::too_big));
    t::Body b = h.body;
    CAD_CHECK(ops::add_rim_chamfer(b, h.topo.top_edges[0], 9.0, kTol).error == E::none && valid(b));
  }
}
