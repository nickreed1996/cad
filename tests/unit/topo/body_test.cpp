// body_test.cpp — acceptance tests for T-055: entity records and Body in cad/topo/body.hpp.
//
// - records: defaults, plain trivially copyable aggregates, field order (aggregate initialization);
// - add / at / in_range per entity kind: sequential handles per array, independent between kinds;
// - add_surface / add_curve: {kind, index within that kind's array}, value stored;
// - start / end of a coedge, with and without reversed;
// - a tetrahedron and a cube built through the API (tests/unit/topo/polyhedron_fixture.hpp): counts,
//   rings chain end-to-start, partners use the same edge in opposite senses;
// - a Body is a value: a copy edited does not change the original.
#include "cad/topo/body.hpp"
#include "cad_test.hpp"
#include "polyhedron_fixture.hpp"

#include <cstdint>
#include <type_traits>

namespace t = cad::topo;
namespace g = cad::geom;
using cad::math::Point3;
using cad::math::Vec3;

static_assert(std::is_trivially_copyable_v<t::Vertex> && std::is_aggregate_v<t::Vertex>);
static_assert(std::is_trivially_copyable_v<t::Edge> && std::is_aggregate_v<t::Edge>);
static_assert(std::is_trivially_copyable_v<t::Coedge> && std::is_aggregate_v<t::Coedge>);
static_assert(std::is_trivially_copyable_v<t::Loop> && std::is_aggregate_v<t::Loop>);
static_assert(std::is_trivially_copyable_v<t::Face> && std::is_aggregate_v<t::Face>);
static_assert(std::is_trivially_copyable_v<t::Shell> && std::is_aggregate_v<t::Shell>);
static_assert(std::is_trivially_copyable_v<t::Lump> && std::is_aggregate_v<t::Lump>);
static_assert(std::is_trivially_copyable_v<t::SurfaceRef> && std::is_trivially_copyable_v<t::CurveRef>);
static_assert(std::is_same_v<std::underlying_type_t<t::SurfaceKind>, std::uint8_t>);
static_assert(std::is_same_v<std::underlying_type_t<t::CurveKind>, std::uint8_t>);
static_assert(static_cast<int>(t::SurfaceKind::none) == 0 && static_cast<int>(t::SurfaceKind::torus) == 5);
static_assert(static_cast<int>(t::CurveKind::none) == 0 && static_cast<int>(t::CurveKind::ellipse) == 3);
static_assert(std::is_same_v<decltype(t::add(std::declval<t::Body&>(), t::Edge{})), t::EdgeId>);
static_assert(std::is_same_v<decltype(t::add(std::declval<t::Body&>(), t::Lump{})), t::LumpId>);
static_assert(std::is_same_v<decltype(t::at(std::declval<const t::Body&>(), t::FaceId{})), const t::Face&>);
static_assert(std::is_same_v<decltype(t::at(std::declval<t::Body&>(), t::FaceId{})), t::Face&>);
static_assert(noexcept(t::at(std::declval<const t::Body&>(), t::LoopId{})));
static_assert(noexcept(t::in_range(std::declval<const t::Body&>(), t::VertexId{})));
static_assert(noexcept(t::start(std::declval<const t::Body&>(), t::CoedgeId{})));

CAD_TEST(record_defaults) {
  const t::Vertex v{};
  CAD_CHECK(v.alive);
  CAD_CHECK_EXACT(v.tol, 0.0);
  CAD_CHECK_EXACT(v.point.x, 0.0);
  const t::Edge e{};
  CAD_CHECK(e.curve.kind == t::CurveKind::none && e.curve.index == t::kInvalidIndex);
  CAD_CHECK(!e.v0.valid() && !e.v1.valid() && !e.coedge.valid() && e.alive);
  CAD_CHECK_EXACT(e.t0, 0.0);
  CAD_CHECK_EXACT(e.t1, 0.0);
  const t::Coedge c{};
  CAD_CHECK(!c.edge.valid() && !c.loop.valid() && !c.next.valid() && !c.prev.valid() && !c.partner.valid());
  CAD_CHECK(!c.reversed && c.alive);
  const t::Loop l{};
  CAD_CHECK(!l.face.valid() && !l.first.valid() && !l.vertex.valid() && !l.next.valid() && l.alive);
  const t::Face f{};
  CAD_CHECK(f.surface.kind == t::SurfaceKind::none && f.surface.index == t::kInvalidIndex);
  CAD_CHECK(!f.reversed && !f.shell.valid() && !f.first_loop.valid() && !f.next.valid() && f.alive);
  const t::Shell s{};
  CAD_CHECK(!s.lump.valid() && !s.first_face.valid() && !s.next.valid() && s.alive);
  const t::Lump u{};
  CAD_CHECK(!u.first_shell.valid() && !u.next.valid() && u.alive);
  const t::Body b{};
  CAD_CHECK_EXACT(b.tol, 0.0);
  CAD_CHECK(!b.first_lump.valid());
  CAD_CHECK(b.vertices.empty() && b.faces.empty() && b.planes.empty() && b.ellipses.empty());
}

CAD_TEST(field_order) {
  // Aggregate initialization in the documented order.
  const t::Edge e{t::CurveRef{t::CurveKind::circle, 4}, 1.5, 2.5, t::VertexId{1}, t::VertexId{2}, t::CoedgeId{3}, 0.25, false};
  CAD_CHECK(e.curve.kind == t::CurveKind::circle && e.curve.index == 4u);
  CAD_CHECK_EXACT(e.t0, 1.5);
  CAD_CHECK_EXACT(e.t1, 2.5);
  CAD_CHECK(e.v0.index == 1u && e.v1.index == 2u && e.coedge.index == 3u);
  CAD_CHECK_EXACT(e.tol, 0.25);
  CAD_CHECK(!e.alive);
  const t::Coedge c{t::EdgeId{1}, t::LoopId{2}, t::CoedgeId{3}, t::CoedgeId{4}, t::CoedgeId{5}, true, false};
  CAD_CHECK(c.edge.index == 1u && c.loop.index == 2u && c.next.index == 3u && c.prev.index == 4u && c.partner.index == 5u);
  CAD_CHECK(c.reversed && !c.alive);
  const t::Loop l{t::FaceId{1}, t::CoedgeId{2}, t::VertexId{3}, t::LoopId{4}, false};
  CAD_CHECK(l.face.index == 1u && l.first.index == 2u && l.vertex.index == 3u && l.next.index == 4u && !l.alive);
  const t::Face f{t::SurfaceRef{t::SurfaceKind::cone, 2}, true, t::ShellId{1}, t::LoopId{2}, t::FaceId{3}, false};
  CAD_CHECK(f.surface.kind == t::SurfaceKind::cone && f.surface.index == 2u && f.reversed);
  CAD_CHECK(f.shell.index == 1u && f.first_loop.index == 2u && f.next.index == 3u && !f.alive);
  const t::Shell s{t::LumpId{1}, t::FaceId{2}, t::ShellId{3}, false};
  CAD_CHECK(s.lump.index == 1u && s.first_face.index == 2u && s.next.index == 3u && !s.alive);
  const t::Lump u{t::ShellId{1}, t::LumpId{2}, false};
  CAD_CHECK(u.first_shell.index == 1u && u.next.index == 2u && !u.alive);
  const t::Vertex v{Point3{1, 2, 3}, 0.5, false};
  CAD_CHECK_EXACT(v.point.z, 3.0);
  CAD_CHECK_EXACT(v.tol, 0.5);
  CAD_CHECK(!v.alive);
}

CAD_TEST(add_at_in_range) {
  t::Body b;
  CAD_CHECK(!t::in_range(b, t::VertexId{0}));
  CAD_CHECK(!t::in_range(b, t::VertexId{}));
  const t::VertexId v0 = t::add(b, t::Vertex{Point3{1, 2, 3}, 0.1, true});
  const t::VertexId v1 = t::add(b, t::Vertex{Point3{4, 5, 6}, 0.2, false});
  CAD_CHECK(v0.index == 0u && v1.index == 1u);
  CAD_CHECK(b.vertices.size() == 2u);
  CAD_CHECK_EXACT(t::at(b, v1).point.y, 5.0);
  CAD_CHECK_EXACT(t::at(b, v1).tol, 0.2);
  CAD_CHECK(!t::at(b, v1).alive);  // stored as given
  t::at(b, v0).point = Point3{7, 8, 9};
  const t::Body& cb = b;
  CAD_CHECK_EXACT(t::at(cb, v0).point.x, 7.0);
  CAD_CHECK(t::in_range(b, v1));
  CAD_CHECK(!t::in_range(b, t::VertexId{2}));
  // Each kind counts on its own.
  const t::EdgeId e0 = t::add(b, t::Edge{});
  const t::FaceId f0 = t::add(b, t::Face{});
  const t::FaceId f1 = t::add(b, t::Face{});
  const t::LoopId l0 = t::add(b, t::Loop{});
  const t::CoedgeId c0 = t::add(b, t::Coedge{});
  const t::ShellId s0 = t::add(b, t::Shell{});
  const t::LumpId u0 = t::add(b, t::Lump{});
  const t::LumpId u1 = t::add(b, t::Lump{});
  CAD_CHECK(e0.index == 0u && f0.index == 0u && f1.index == 1u && l0.index == 0u && c0.index == 0u);
  CAD_CHECK(s0.index == 0u && u0.index == 0u && u1.index == 1u);
  CAD_CHECK(t::in_range(b, e0) && !t::in_range(b, t::EdgeId{1}));
  CAD_CHECK(t::in_range(b, f1) && !t::in_range(b, t::FaceId{2}));
  CAD_CHECK(t::in_range(b, l0) && !t::in_range(b, t::LoopId{1}));
  CAD_CHECK(t::in_range(b, c0) && !t::in_range(b, t::CoedgeId{1}));
  CAD_CHECK(t::in_range(b, s0) && !t::in_range(b, t::ShellId{1}));
  CAD_CHECK(t::in_range(b, u1) && !t::in_range(b, t::LumpId{2}));
  CAD_CHECK(!t::in_range(b, t::FaceId{}) && !t::in_range(b, t::EdgeId{}) && !t::in_range(b, t::LumpId{}));
  t::at(b, f1).reversed = true;
  t::at(b, s0).first_face = f1;
  t::at(b, u1).first_shell = s0;
  t::at(b, l0).face = f1;
  t::at(b, c0).loop = l0;
  t::at(b, e0).t1 = 3.5;
  CAD_CHECK(t::at(cb, f1).reversed && !t::at(cb, f0).reversed);
  CAD_CHECK(t::at(cb, s0).first_face == f1);
  CAD_CHECK(t::at(cb, u1).first_shell == s0 && !t::at(cb, u0).first_shell.valid());
  CAD_CHECK(t::at(cb, l0).face == f1);
  CAD_CHECK(t::at(cb, c0).loop == l0);
  CAD_CHECK_EXACT(t::at(cb, e0).t1, 3.5);
}

CAD_TEST(geometry_refs) {
  t::Body b;
  const t::SurfaceRef p0 = t::add_surface(b, g::Plane{});
  const t::SurfaceRef p1 = t::add_surface(b, g::Plane{Point3{0, 0, 7}, Vec3{1, 0, 0}, Vec3{0, 1, 0}, Vec3{0, 0, 1}});
  const t::SurfaceRef cy = t::add_surface(b, g::Cylinder{g::Plane{}, 2.0});
  const t::SurfaceRef co = t::add_surface(b, g::Cone{g::Plane{}, 1.0, 0.5});
  const t::SurfaceRef sp = t::add_surface(b, g::Sphere{g::Plane{}, 3.0});
  const t::SurfaceRef to = t::add_surface(b, g::Torus{g::Plane{}, 5.0, 1.0});
  const t::SurfaceRef cy1 = t::add_surface(b, g::Cylinder{g::Plane{}, 4.0});
  CAD_CHECK(p0.kind == t::SurfaceKind::plane && p0.index == 0u);
  CAD_CHECK(p1.kind == t::SurfaceKind::plane && p1.index == 1u);
  CAD_CHECK(cy.kind == t::SurfaceKind::cylinder && cy.index == 0u);
  CAD_CHECK(cy1.kind == t::SurfaceKind::cylinder && cy1.index == 1u);
  CAD_CHECK(co.kind == t::SurfaceKind::cone && co.index == 0u);
  CAD_CHECK(sp.kind == t::SurfaceKind::sphere && sp.index == 0u);
  CAD_CHECK(to.kind == t::SurfaceKind::torus && to.index == 0u);
  CAD_CHECK(b.planes.size() == 2u && b.cylinders.size() == 2u && b.cones.size() == 1u);
  CAD_CHECK(b.spheres.size() == 1u && b.tori.size() == 1u);
  CAD_CHECK_EXACT(b.planes[1].origin.z, 7.0);
  CAD_CHECK_EXACT(b.cylinders[1].radius, 4.0);
  CAD_CHECK_EXACT(b.cones[0].half_angle, 0.5);
  CAD_CHECK_EXACT(b.spheres[0].radius, 3.0);
  CAD_CHECK_EXACT(b.tori[0].minor, 1.0);
  const t::CurveRef l0 = t::add_curve(b, g::Line{Point3{1, 1, 1}, Vec3{0, 0, 2}});
  const t::CurveRef c0 = t::add_curve(b, g::Circle{g::Plane{}, 6.0});
  const t::CurveRef c1 = t::add_curve(b, g::Circle{g::Plane{}, 8.0});
  const t::CurveRef e0 = t::add_curve(b, g::Ellipse{g::Plane{}, 3.0, 2.0});
  CAD_CHECK(l0.kind == t::CurveKind::line && l0.index == 0u);
  CAD_CHECK(c0.kind == t::CurveKind::circle && c0.index == 0u);
  CAD_CHECK(c1.kind == t::CurveKind::circle && c1.index == 1u);
  CAD_CHECK(e0.kind == t::CurveKind::ellipse && e0.index == 0u);
  CAD_CHECK_EXACT(b.lines[0].dir.z, 2.0);
  CAD_CHECK_EXACT(b.circles[1].radius, 8.0);
  CAD_CHECK_EXACT(b.ellipses[0].minor, 2.0);
}

CAD_TEST(start_end) {
  t::Body b;
  const t::VertexId a = t::add(b, t::Vertex{});
  const t::VertexId z = t::add(b, t::Vertex{});
  const t::EdgeId e = t::add(b, t::Edge{t::CurveRef{}, 0.0, 1.0, a, z, t::CoedgeId{}, 0.0, true});
  const t::CoedgeId fwd = t::add(b, t::Coedge{e, t::LoopId{}, t::CoedgeId{}, t::CoedgeId{}, t::CoedgeId{}, false, true});
  const t::CoedgeId rev = t::add(b, t::Coedge{e, t::LoopId{}, t::CoedgeId{}, t::CoedgeId{}, t::CoedgeId{}, true, true});
  CAD_CHECK(t::start(b, fwd) == a && t::end(b, fwd) == z);
  CAD_CHECK(t::start(b, rev) == z && t::end(b, rev) == a);
}

namespace {
void check_closed(const t::Body& b, std::size_t nv, std::size_t ne, std::size_t nf) {
  CAD_CHECK(b.vertices.size() == nv && b.edges.size() == ne && b.faces.size() == nf);
  CAD_CHECK(b.loops.size() == nf && b.coedges.size() == 2 * ne && b.planes.size() == nf && b.lines.size() == ne);
  int bad = 0;
  for (std::uint32_t i = 0; i < b.coedges.size(); ++i) {
    const t::CoedgeId c{i};
    const t::Coedge& r = t::at(b, c);
    bad += t::end(b, c) == t::start(b, r.next) ? 0 : 1;
    bad += t::at(b, r.next).prev == c ? 0 : 1;
    bad += t::at(b, r.partner).partner == c ? 0 : 1;
    bad += t::at(b, r.partner).edge == r.edge ? 0 : 1;
    bad += t::start(b, r.partner) == t::end(b, c) ? 0 : 1;
  }
  CAD_CHECK(bad == 0);
}
}  // namespace

CAD_TEST(polyhedra) {
  const t::Body tet = topo_test::tetrahedron(1e-9);
  check_closed(tet, 4, 6, 4);
  CAD_CHECK_EXACT(tet.tol, 1e-9);
  CAD_CHECK(tet.first_lump == t::LumpId{0});
  // Face 0 is the bottom (z = 0), outward -Z: its plane's normal is -Z.
  CAD_CHECK_EXACT(tet.planes[t::at(tet, t::FaceId{0}).surface.index].normal.z, -1.0);
  const t::Body cube = topo_test::cube(1e-9);
  check_closed(cube, 8, 12, 6);
  // Shell's face list: 0 -> 1 -> ... -> 5 -> invalid.
  t::FaceId f = t::at(cube, t::ShellId{0}).first_face;
  int n = 0;
  while (f.valid() && n < 10) {
    CAD_CHECK(f.index == static_cast<std::uint32_t>(n));
    f = t::at(cube, f).next;
    ++n;
  }
  CAD_CHECK(n == 6);
}

CAD_TEST(body_is_a_value) {
  const t::Body a = topo_test::cube(1e-9);
  t::Body c = a;
  t::at(c, t::VertexId{0}).point.x = 42.0;
  t::add(c, t::Face{});
  CAD_CHECK_EXACT(t::at(a, t::VertexId{0}).point.x, 0.0);
  CAD_CHECK(a.faces.size() == 6u && c.faces.size() == 7u);
}
