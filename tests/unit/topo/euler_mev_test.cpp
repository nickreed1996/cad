// euler_mev_test.cpp — acceptance tests for T-062: the Euler operators mvfs and mev in
// cad/topo/euler.hpp.
//
// - mvfs: the five new entities, their handles (append order), every field, the lump list, and a
//   body that passes check_topology;
// - mev from an isolated-vertex loop and after a coedge: handles, every field, the ring order, the
//   chain of vertices, check_topology after every step, and the Euler count V - E + 2F - L = 2;
// - every failed precondition returns nullopt and leaves the body exactly as it was.
#include "cad/topo/euler.hpp"
#include "cad/topo/validate.hpp"
#include "cad_test.hpp"

#include <cstdint>
#include <cstdio>
#include <optional>
#include <string>
#include <vector>

namespace t = cad::topo;
using cad::math::Point3;

namespace {

const double kTol = 1e-7;

// Every field of every record, as text (doubles as hex floats): equal text means equal bodies.
std::string dump(const t::Body& b) {
  std::string s;
  char buf[256];
  auto h = [](std::uint32_t i) { return std::to_string(static_cast<long long>(i == t::kInvalidIndex ? -1 : static_cast<long long>(i))); };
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
  return s;
}

bool valid(const t::Body& b) {
  const std::vector<t::Defect> d = t::check_topology(b);
  if (!d.empty()) std::printf("  %zu defects, first code %d kind %d index %u\n", d.size(), static_cast<int>(d[0].code),
                              static_cast<int>(d[0].kind), d[0].index);
  return d.empty();
}

// The ring of a loop as coedge indices, starting at first (at most 1000 steps).
std::vector<std::uint32_t> ring(const t::Body& b, t::LoopId l) {
  std::vector<std::uint32_t> r;
  const t::CoedgeId first = t::at(b, l).first;
  if (!first.valid()) return r;
  t::CoedgeId c = first;
  do {
    r.push_back(c.index);
    c = t::at(b, c).next;
  } while (c != first && r.size() < 1000);
  return r;
}

// V - E + 2F - L over the live entities (one shell here).
long euler(const t::Body& b) {
  long v = 0, e = 0, f = 0, l = 0;
  for (const auto& x : b.vertices) v += x.alive ? 1 : 0;
  for (const auto& x : b.edges) e += x.alive ? 1 : 0;
  for (const auto& x : b.faces) f += x.alive ? 1 : 0;
  for (const auto& x : b.loops) l += x.alive ? 1 : 0;
  return v - e + 2 * f - l;
}

}  // namespace

CAD_TEST(mvfs_fields) {
  t::Body b;
  b.tol = kTol;
  const t::MvfsResult r = t::mvfs(b, Point3{1.5, -2.0, 0.25});
  CAD_CHECK(r.lump.index == 0 && r.shell.index == 0 && r.face.index == 0 && r.loop.index == 0 && r.vertex.index == 0);
  CAD_CHECK(b.lumps.size() == 1 && b.shells.size() == 1 && b.faces.size() == 1 && b.loops.size() == 1 &&
            b.vertices.size() == 1 && b.edges.empty() && b.coedges.empty());
  CAD_CHECK(b.first_lump == r.lump);
  CAD_CHECK(dump(b) ==
            dump([&] {
              t::Body w;
              w.tol = kTol;
              w.first_lump = t::LumpId{0};
              w.lumps.push_back(t::Lump{t::ShellId{0}, t::LumpId{}, true});
              w.shells.push_back(t::Shell{t::LumpId{0}, t::FaceId{0}, t::ShellId{}, true});
              w.faces.push_back(t::Face{t::SurfaceRef{}, false, t::ShellId{0}, t::LoopId{0}, t::FaceId{}, true});
              w.loops.push_back(t::Loop{t::FaceId{0}, t::CoedgeId{}, t::VertexId{0}, t::LoopId{}, true});
              w.vertices.push_back(t::Vertex{Point3{1.5, -2.0, 0.25}, kTol, true});
              return w;
            }()));
  CAD_CHECK(valid(b));
  CAD_CHECK(euler(b) == 2);
}

CAD_TEST(mvfs_appends_to_lump_list) {
  t::Body b;
  b.tol = kTol;
  const t::MvfsResult a = t::mvfs(b, Point3{0, 0, 0});
  const t::MvfsResult c = t::mvfs(b, Point3{1, 0, 0});
  const t::MvfsResult d = t::mvfs(b, Point3{2, 0, 0});
  CAD_CHECK(c.lump.index == 1 && c.shell.index == 1 && c.face.index == 1 && c.loop.index == 1 && c.vertex.index == 1);
  CAD_CHECK(d.lump.index == 2 && d.vertex.index == 2);
  CAD_CHECK(b.first_lump == a.lump);
  CAD_CHECK(t::at(b, a.lump).next == c.lump);
  CAD_CHECK(t::at(b, c.lump).next == d.lump);
  CAD_CHECK(!t::at(b, d.lump).next.valid());
  CAD_CHECK(t::at(b, d.shell).lump == d.lump && t::at(b, d.face).shell == d.shell && t::at(b, d.loop).face == d.face);
  CAD_CHECK(valid(b));
}

CAD_TEST(mev_from_isolated_vertex) {
  t::Body b;
  b.tol = kTol;
  const t::MvfsResult m = t::mvfs(b, Point3{0, 0, 0});
  const std::optional<t::MevResult> r = t::mev(b, m.loop, t::CoedgeId{}, Point3{3, 4, 5});
  CAD_CHECK(r.has_value());
  if (!r) return;
  CAD_CHECK(r->vertex.index == 1 && r->edge.index == 0 && r->c1.index == 0 && r->c2.index == 1);
  t::Body w;  // expected, built by hand
  w.tol = kTol;
  w.first_lump = t::LumpId{0};
  w.lumps.push_back(t::Lump{t::ShellId{0}, t::LumpId{}, true});
  w.shells.push_back(t::Shell{t::LumpId{0}, t::FaceId{0}, t::ShellId{}, true});
  w.faces.push_back(t::Face{t::SurfaceRef{}, false, t::ShellId{0}, t::LoopId{0}, t::FaceId{}, true});
  w.loops.push_back(t::Loop{t::FaceId{0}, t::CoedgeId{0}, t::VertexId{}, t::LoopId{}, true});  // no vertex now
  w.vertices.push_back(t::Vertex{Point3{0, 0, 0}, kTol, true});
  w.vertices.push_back(t::Vertex{Point3{3, 4, 5}, kTol, true});
  w.edges.push_back(t::Edge{t::CurveRef{}, 0.0, 0.0, t::VertexId{0}, t::VertexId{1}, t::CoedgeId{0}, kTol, true});
  w.coedges.push_back(t::Coedge{t::EdgeId{0}, t::LoopId{0}, t::CoedgeId{1}, t::CoedgeId{1}, t::CoedgeId{1}, false, true});
  w.coedges.push_back(t::Coedge{t::EdgeId{0}, t::LoopId{0}, t::CoedgeId{0}, t::CoedgeId{0}, t::CoedgeId{0}, true, true});
  CAD_CHECK(dump(b) == dump(w));
  CAD_CHECK(valid(b));
  CAD_CHECK(euler(b) == 2);
}

CAD_TEST(mev_after_coedges) {
  // A path 0 - 1 - 2 by mev after c1, then a branch 0 - 3 by mev after the first c2 (which ends at
  // vertex 0), then a spur 2 - 4 after the last c1. Ring order and validity after each step.
  t::Body b;
  b.tol = kTol;
  const t::MvfsResult m = t::mvfs(b, Point3{0, 0, 0});
  const t::MevResult a = *t::mev(b, m.loop, t::CoedgeId{}, Point3{1, 0, 0});  // c0 (0->1), c1 (1->0)
  CAD_CHECK(valid(b));
  const std::optional<t::MevResult> c = t::mev(b, m.loop, a.c1, Point3{2, 0, 0});  // after c0: from 1
  CAD_CHECK(c.has_value());
  if (!c) return;
  CAD_CHECK(c->vertex.index == 2 && c->edge.index == 1 && c->c1.index == 2 && c->c2.index == 3);
  CAD_CHECK(t::at(b, c->edge).v0.index == 1 && t::at(b, c->edge).v1.index == 2);
  CAD_CHECK((ring(b, m.loop) == std::vector<std::uint32_t>{0, 2, 3, 1}));
  CAD_CHECK(valid(b));
  const std::optional<t::MevResult> d = t::mev(b, m.loop, a.c2, Point3{0, 1, 0});  // after c1: from 0
  CAD_CHECK(d.has_value());
  if (!d) return;
  CAD_CHECK(t::at(b, d->edge).v0.index == 0 && t::at(b, d->edge).v1.index == 3);
  CAD_CHECK((ring(b, m.loop) == std::vector<std::uint32_t>{0, 2, 3, 1, 4, 5}));
  CAD_CHECK(valid(b));
  const std::optional<t::MevResult> e = t::mev(b, m.loop, c->c1, Point3{3, 0, 0});  // after c2: from 2
  CAD_CHECK(e.has_value());
  if (!e) return;
  CAD_CHECK(t::at(b, e->edge).v0.index == 2 && t::at(b, e->edge).v1.index == 4);
  CAD_CHECK((ring(b, m.loop) == std::vector<std::uint32_t>{0, 2, 6, 7, 3, 1, 4, 5}));
  CAD_CHECK(valid(b));
  CAD_CHECK(euler(b) == 2);
  // prev links mirror next.
  for (std::uint32_t i = 0; i < 8; ++i) CAD_CHECK(t::at(b, t::at(b, t::CoedgeId{i}).next).prev.index == i);
  // New entities take the body's tolerance and the point given.
  CAD_CHECK_EXACT(t::at(b, e->vertex).tol, kTol);
  CAD_CHECK_EXACT(t::at(b, e->edge).tol, kTol);
  CAD_CHECK_EXACT(t::at(b, e->vertex).point.x, 3.0);
}

CAD_TEST(mev_after_only_coedge) {
  // A loop whose ring is one coedge (closed edge at vertex 0, built by hand): after it, the spur goes
  // in between it and itself.
  t::Body b;
  b.tol = kTol;
  const t::MvfsResult m = t::mvfs(b, Point3{0, 0, 0});
  const t::EdgeId e = t::add(b, t::Edge{t::CurveRef{}, 0.0, 0.0, m.vertex, m.vertex, t::CoedgeId{0}, kTol, true});
  t::add(b, t::Coedge{e, m.loop, t::CoedgeId{0}, t::CoedgeId{0}, t::CoedgeId{0}, false, true});
  t::at(b, m.loop).first = t::CoedgeId{0};
  t::at(b, m.loop).vertex = t::VertexId{};
  const std::optional<t::MevResult> r = t::mev(b, m.loop, t::CoedgeId{0}, Point3{1, 1, 1});
  CAD_CHECK(r.has_value());
  if (!r) return;
  CAD_CHECK((ring(b, m.loop) == std::vector<std::uint32_t>{0, 1, 2}));
  CAD_CHECK(t::at(b, t::CoedgeId{0}).prev.index == 2);
  CAD_CHECK(t::at(b, r->edge).v0 == m.vertex);
}

CAD_TEST(mev_preconditions) {
  t::Body base;
  base.tol = kTol;
  const t::MvfsResult m0 = t::mvfs(base, Point3{0, 0, 0});
  const t::MvfsResult m1 = t::mvfs(base, Point3{5, 0, 0});
  const t::MevResult a = *t::mev(base, m0.loop, t::CoedgeId{}, Point3{1, 0, 0});
  const std::string before = dump(base);
  auto fails = [&](t::Body b, t::LoopId l, t::CoedgeId after) {
    const std::string d0 = dump(b);
    const bool none = !t::mev(b, l, after, Point3{9, 9, 9}).has_value();
    return none && dump(b) == d0;
  };
  CAD_CHECK(fails(base, t::LoopId{1000}, t::CoedgeId{}));            // loop out of range
  CAD_CHECK(fails(base, t::LoopId{}, t::CoedgeId{}));                // loop invalid
  {
    t::Body b = base;
    t::at(b, m1.loop).alive = false;                                 // dead loop
    CAD_CHECK(fails(b, m1.loop, t::CoedgeId{}));
  }
  CAD_CHECK(fails(base, m0.loop, t::CoedgeId{}));                    // after invalid, loop not isolated
  {
    t::Body b = base;
    t::at(b, m0.loop).vertex = t::VertexId{0};                       // first set and a good vertex too:
    CAD_CHECK(fails(b, m0.loop, t::CoedgeId{}));                     // still not an isolated-vertex loop
  }
  {
    t::Body b = base;
    t::at(b, m1.loop).vertex = t::VertexId{1000};                    // isolated, vertex out of range
    CAD_CHECK(fails(b, m1.loop, t::CoedgeId{}));
  }
  CAD_CHECK(fails(base, m1.loop, a.c1));                             // after in another loop
  CAD_CHECK(fails(base, m0.loop, t::CoedgeId{1000}));                // after out of range
  {
    t::Body b = base;
    t::at(b, a.c2).alive = false;                                    // dead after
    CAD_CHECK(fails(b, m0.loop, a.c2));
  }
  CAD_CHECK(dump(base) == before);
  // And the same calls succeed where they should.
  t::Body ok = base;
  CAD_CHECK(t::mev(ok, m1.loop, t::CoedgeId{}, Point3{6, 0, 0}).has_value());
  CAD_CHECK(t::mev(ok, m0.loop, a.c2, Point3{0, 2, 0}).has_value());
  CAD_CHECK(valid(ok));
}

CAD_TEST(long_build_stays_valid) {
  // 200 spurs, each after a coedge chosen by a fixed rule: valid after every step, counts by the
  // table, V - E + 2F - L = 2 throughout.
  t::Body b;
  b.tol = kTol;
  const t::MvfsResult m = t::mvfs(b, Point3{0, 0, 0});
  CAD_CHECK(t::mev(b, m.loop, t::CoedgeId{}, Point3{1, 0, 0}).has_value());
  int bad = 0;
  std::uint64_t s = 62;
  for (int k = 0; k < 200; ++k) {
    s = s * 6364136223846793005ULL + 1442695040888963407ULL;
    const std::uint32_t pick = static_cast<std::uint32_t>((s >> 33) % b.coedges.size());
    const std::size_t v0 = b.vertices.size(), e0 = b.edges.size(), c0 = b.coedges.size();
    const std::optional<t::MevResult> r = t::mev(b, m.loop, t::CoedgeId{pick}, Point3{static_cast<double>(k), 1.0, 0.0});
    bad += r && b.vertices.size() == v0 + 1 && b.edges.size() == e0 + 1 && b.coedges.size() == c0 + 2 ? 0 : 1;
    bad += t::check_topology(b).empty() ? 0 : 1;
    bad += euler(b) == 2 ? 0 : 1;
  }
  CAD_CHECK(bad == 0);
  CAD_CHECK(b.coedges.size() == 402);
  CAD_CHECK(ring(b, m.loop).size() == 402);
}
