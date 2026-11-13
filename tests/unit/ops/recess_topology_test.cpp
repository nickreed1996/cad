// recess_topology_test.cpp — acceptance tests for T-130: add_recess_topology in
// cad/ops/recess_topology.hpp.
//
// - exact_sequence: the bracket's rounded slot (m = 8) and a hole (m = 1) on a box's top, compared field
//   by field with a body built by calling the Euler operators with the arguments the task fixes;
// - rings: m = 1, 2, 3, 4, 8: the ring of every new loop, the ends of every new edge, vertex points,
//   counts, no topological defect;
// - two_recesses: a slot and then a hole in the same face: loop order, second bridge anchor;
// - failures_change_nothing: each precondition, body unchanged.
#include "cad/ops/recess_topology.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <string>
#include <vector>

#include "cad/math/vec3.hpp"
#include "cad/ops/prism.hpp"
#include "cad/topo/euler.hpp"
#include "cad/topo/validate.hpp"

namespace t = cad::topo;
namespace ops = cad::ops;
using cad::math::Point3;
using cad::math::Vec3;
using Ring = std::vector<std::uint32_t>;

namespace {

// Every field of every record, as text (doubles as hex floats): equal text means equal bodies.
std::string dump(const t::Body& b) {
  std::string s;
  char buf[256];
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
  return s;
}

bool valid(const t::Body& b) {
  const std::vector<t::Defect> d = t::check_topology(b);
  if (!d.empty())
    std::printf("  %zu defects, first code %d kind %d index %u\n", d.size(), static_cast<int>(d[0].code),
                static_cast<int>(d[0].kind), d[0].index);
  return d.empty();
}

// The 100 x 60 x 20 block; face 0 is the top (z = 20).
t::Body block() {
  return ops::make_prism({Point3{0.0, 0.0, 0.0}, Point3{100.0, 0.0, 0.0}, Point3{100.0, 60.0, 0.0}, Point3{0.0, 60.0, 0.0}},
                         Vec3{0.0, 0.0, 20.0}, 1e-6)
      .body;
}

// The start vertex of each coedge of a loop, from `first` along `next`.
Ring ring_of(const t::Body& b, t::LoopId l) {
  Ring r;
  const t::CoedgeId first = t::at(b, l).first;
  t::CoedgeId c = first;
  do {
    r.push_back(t::start(b, c).index);
    c = t::at(b, c).next;
  } while (c != first && r.size() < 1000);
  return r;
}

std::vector<t::LoopId> loops_of(const t::Body& b, t::FaceId f) {
  std::vector<t::LoopId> out;
  for (t::LoopId l = t::at(b, f).first_loop; l.valid() && out.size() < 100; l = t::at(b, l).next) out.push_back(l);
  return out;
}

std::size_t live_count(const auto& v) {
  std::size_t n = 0;
  for (const auto& r : v) n += r.alive ? 1u : 0u;
  return n;
}

bool same_point(Point3 a, Point3 b) { return !(a.x < b.x) && !(b.x < a.x) && !(a.y < b.y) && !(b.y < a.y) && !(a.z < b.z) && !(b.z < a.z); }

// The bracket's cable_slot ring at z = 20 (the vertices of rounded_rect_ring((50, 30), (40, 12), 3)).
const std::vector<Point3> kSlot = {Point3{33.0, 24.0, 20.0}, Point3{67.0, 24.0, 20.0}, Point3{70.0, 27.0, 20.0},
                                   Point3{70.0, 33.0, 20.0}, Point3{67.0, 36.0, 20.0}, Point3{33.0, 36.0, 20.0},
                                   Point3{30.0, 33.0, 20.0}, Point3{30.0, 27.0, 20.0}};
const Vec3 kDown{0.0, 0.0, -8.0};

// The sequence the task fixes, called directly.
t::Body by_hand(const std::vector<Point3>& ring, Vec3 depth) {
  t::Body b = block();
  const std::size_t m = ring.size();
  if (m == 0) return b;
  const t::FaceId face = t::make_handle<t::FaceTag>(0);
  const t::LoopId l = t::at(b, face).first_loop;
  const t::MevResult br = *t::mev(b, l, t::at(b, l).first, ring[0]);
  std::vector<t::CoedgeId> d(m);
  t::CoedgeId prev = br.c1;
  for (std::size_t k = 1; k < m; ++k) {
    prev = t::mev(b, l, prev, ring[k])->c1;
    d[k] = prev;
  }
  const t::MefResult cap = *t::mef(b, l, br.c1, prev);
  d[0] = cap.n2;
  (void)t::kemr(b, br.c2);
  std::vector<t::CoedgeId> w(m);
  for (std::size_t k = 0; k < m; ++k) w[k] = t::mev(b, cap.loop, d[k], ring[k] + depth)->c1;
  t::CoedgeId a = w[0];
  for (std::size_t k = 0; k < m; ++k) a = t::mef(b, cap.loop, a, w[(k + 1) % m])->n1;
  return b;
}

// Everything the contract says about one recess of m points made on face 0 of `b` (counts relative to
// `before`).
bool check_recess(const t::Body& before, const t::Body& b, const ops::RecessTopology& r, const std::vector<Point3>& ring,
                  Vec3 depth) {
  const std::size_t m = ring.size();
  bool ok = valid(b);
  ok = ok && r.top.size() == m && r.bottom.size() == m && r.top_edges.size() == m && r.bottom_edges.size() == m &&
       r.verticals.size() == m && r.walls.size() == m;
  if (!ok) return false;
  ok = ok && live_count(b.vertices) == live_count(before.vertices) + 2 * m;
  ok = ok && live_count(b.edges) == live_count(before.edges) + 3 * m;
  ok = ok && b.edges.size() == before.edges.size() + 3 * m + 1;  // the dead bridge
  ok = ok && live_count(b.faces) == live_count(before.faces) + m + 1;
  ok = ok && live_count(b.loops) == live_count(before.loops) + m + 2;
  // Vertices: Q_k = ring[k], H_k = ring[k] + depth; the indices follow creation order.
  const std::uint32_t v0 = static_cast<std::uint32_t>(before.vertices.size());
  for (std::size_t k = 0; k < m; ++k) {
    ok = ok && r.top[k].index == v0 + k && r.bottom[k].index == v0 + m + k;
    ok = ok && same_point(t::at(b, r.top[k]).point, ring[k]) && same_point(t::at(b, r.bottom[k]).point, ring[k] + depth);
  }
  if (!ok) return false;
  auto Q = [&](std::size_t k) { return r.top[k % m].index; };
  auto H = [&](std::size_t k) { return r.bottom[k % m].index; };
  // Edges.
  for (std::size_t k = 0; k < m; ++k) {
    const t::Edge& te = t::at(b, r.top_edges[k]);
    if (k + 1 < m) ok = ok && te.v0.index == Q(k) && te.v1.index == Q(k + 1);
    else ok = ok && te.v0.index == Q(0) && te.v1.index == Q(m - 1);  // the cap's closing edge
    const t::Edge& be = t::at(b, r.bottom_edges[k]);
    ok = ok && be.v0.index == H(k) && be.v1.index == H(k + 1);
    const t::Edge& ve = t::at(b, r.verticals[k]);
    ok = ok && ve.v0.index == Q(k) && ve.v1.index == H(k);
    ok = ok && te.alive && be.alive && ve.alive;
  }
  // Rings.
  Ring top_ring = {Q(0)};
  for (std::size_t k = m - 1; k >= 1; --k) top_ring.push_back(Q(k));
  ok = ok && ring_of(b, r.top_loop) == top_ring;
  Ring floor_ring = {H(m - 1)};
  for (std::size_t k = 0; k + 1 < m; ++k) floor_ring.push_back(H(k));
  const std::vector<t::LoopId> fl = loops_of(b, r.floor);
  ok = ok && fl.size() == 1u && ring_of(b, fl[0]) == floor_ring;
  for (std::size_t k = 0; k < m; ++k) {
    const std::vector<t::LoopId> wl = loops_of(b, r.walls[k]);
    ok = ok && wl.size() == 1u && ring_of(b, wl[0]) == Ring{H(k + 1), H(k), Q(k), Q(k + 1)};
  }
  // All new faces live, in face 0's shell; the floor is none of the walls.
  const t::ShellId sh = t::at(b, t::make_handle<t::FaceTag>(0)).shell;
  ok = ok && t::at(b, r.floor).alive && t::at(b, r.floor).shell == sh;
  for (std::size_t k = 0; k < m; ++k)
    ok = ok && t::at(b, r.walls[k]).alive && t::at(b, r.walls[k]).shell == sh && r.walls[k] != r.floor;
  // The new hole loop belongs to face 0.
  ok = ok && t::at(b, r.top_loop).face.index == 0u;
  return ok;
}

}  // namespace

CAD_TEST(exact_sequence) {
  for (const std::vector<Point3>& ring : {kSlot, std::vector<Point3>{Point3{10.0, 10.0, 20.0}}}) {
    t::Body b = block();
    const std::optional<ops::RecessTopology> r = ops::add_recess_topology(b, t::make_handle<t::FaceTag>(0), ring, kDown);
    CAD_REQUIRE(r.has_value());
    CAD_CHECK(dump(b) == dump(by_hand(ring, kDown)));
  }
  // Handles of the slot: the walls are the faces the second mef loop made, the floor is the cap.
  t::Body b = block();
  const t::Body before = b;
  const ops::RecessTopology r = *ops::add_recess_topology(b, t::make_handle<t::FaceTag>(0), kSlot, kDown);
  const std::uint32_t f0 = static_cast<std::uint32_t>(before.faces.size());
  CAD_CHECK(r.floor.index == f0);
  for (std::uint32_t k = 0; k < 8; ++k) CAD_CHECK(r.walls[k].index == f0 + 1 + k);
  CAD_CHECK(r.top_loop.index == static_cast<std::uint32_t>(before.loops.size()) + 1u);
  // A hole: the cap becomes the wall, the face of the last mef the floor.
  t::Body h = block();
  const ops::RecessTopology rh = *ops::add_recess_topology(h, t::make_handle<t::FaceTag>(0), {Point3{10.0, 10.0, 20.0}}, kDown);
  CAD_CHECK(rh.walls[0].index == f0 && rh.floor.index == f0 + 1);
}

CAD_TEST(rings) {
  const std::vector<std::vector<Point3>> rings = {
      {Point3{50.0, 30.0, 20.0}},
      {Point3{40.0, 30.0, 20.0}, Point3{60.0, 30.0, 20.0}},
      {Point3{40.0, 20.0, 20.0}, Point3{60.0, 20.0, 20.0}, Point3{50.0, 40.0, 20.0}},
      {Point3{40.0, 20.0, 20.0}, Point3{60.0, 20.0, 20.0}, Point3{60.0, 40.0, 20.0}, Point3{40.0, 40.0, 20.0}},
      kSlot,
  };
  for (const std::vector<Point3>& ring : rings) {
    t::Body b = block();
    const t::Body before = b;
    const std::optional<ops::RecessTopology> r = ops::add_recess_topology(b, t::make_handle<t::FaceTag>(0), ring, kDown);
    CAD_REQUIRE(r.has_value());
    CAD_CHECK(check_recess(before, b, *r, ring, kDown));
    // Face 0 lists its outer loop first, then the new hole loop.
    const std::vector<t::LoopId> fl = loops_of(b, t::make_handle<t::FaceTag>(0));
    CAD_CHECK(fl.size() == 2u && fl[0] == t::at(before, t::make_handle<t::FaceTag>(0)).first_loop && fl[1] == r->top_loop);
  }
  // Another depth and face: the bottom (face 1), recessed upwards.
  t::Body b = block();
  const t::Body before = b;
  const std::vector<Point3> ring = {Point3{20.0, 20.0, 0.0}, Point3{20.0, 40.0, 0.0}, Point3{40.0, 40.0, 0.0}};
  const std::optional<ops::RecessTopology> r = ops::add_recess_topology(b, t::make_handle<t::FaceTag>(1), ring, Vec3{0.0, 0.0, 5.0});
  CAD_REQUIRE(r.has_value());
  CAD_CHECK(valid(b) && t::at(b, r->top_loop).face.index == 1u);
  CAD_CHECK(same_point(t::at(b, r->bottom[2]).point, Point3{40.0, 40.0, 5.0}));
  CAD_CHECK(live_count(b.faces) == live_count(before.faces) + 4u);
}

CAD_TEST(two_recesses) {
  t::Body b = block();
  const t::FaceId top = t::make_handle<t::FaceTag>(0);
  const t::LoopId outer = t::at(b, top).first_loop;
  const t::VertexId anchor1 = t::end(b, t::at(b, outer).first);
  const std::size_t e1 = b.edges.size();
  const ops::RecessTopology s = *ops::add_recess_topology(b, top, kSlot, kDown);
  // The bridge (the first edge appended) ran from anchor1; kemr moved `first` on by one coedge.
  const t::Edge bridge1 = b.edges[e1];
  CAD_CHECK(!bridge1.alive && bridge1.v0 == anchor1 && bridge1.v1 == s.top[0]);
  const t::VertexId anchor2 = t::end(b, t::at(b, outer).first);
  CAD_CHECK(anchor2 != anchor1);
  const t::Body mid = b;
  const ops::RecessTopology h = *ops::add_recess_topology(b, top, {Point3{10.0, 10.0, 20.0}}, Vec3{0.0, 0.0, -10.0});
  CAD_CHECK(check_recess(mid, b, h, {Point3{10.0, 10.0, 20.0}}, Vec3{0.0, 0.0, -10.0}));
  const t::Edge bridge2 = b.edges[mid.edges.size()];
  CAD_CHECK(!bridge2.alive && bridge2.v0 == anchor2 && bridge2.v1 == h.top[0]);
  // Loop order: outer, the newest hole, the older one.
  const std::vector<t::LoopId> fl = loops_of(b, top);
  CAD_CHECK(fl.size() == 3u && fl[0] == outer && fl[1] == h.top_loop && fl[2] == s.top_loop);
  // The slot's rings are untouched by the hole.
  CAD_CHECK(ring_of(b, s.top_loop) == ring_of(mid, s.top_loop));
}

CAD_TEST(failures_change_nothing) {
  t::Body b = block();
  const std::string d0 = dump(b);
  // No points.
  CAD_CHECK(!ops::add_recess_topology(b, t::make_handle<t::FaceTag>(0), {}, kDown).has_value());
  CAD_CHECK(dump(b) == d0);
  // Face out of range, invalid handle.
  CAD_CHECK(!ops::add_recess_topology(b, t::make_handle<t::FaceTag>(6), kSlot, kDown).has_value());
  CAD_CHECK(!ops::add_recess_topology(b, t::FaceId{}, kSlot, kDown).has_value());
  CAD_CHECK(dump(b) == d0);
  // Dead face.
  t::Body dead = block();
  dead.faces[2].alive = false;
  const std::string dd = dump(dead);
  CAD_CHECK(!ops::add_recess_topology(dead, t::make_handle<t::FaceTag>(2), kSlot, kDown).has_value());
  CAD_CHECK(dump(dead) == dd);
  // A face whose first loop is invalid, dead, or has no coedge.
  for (int c = 0; c < 3; ++c) {
    t::Body x = block();
    const t::LoopId l = x.faces[0].first_loop;
    if (c == 0) x.faces[0].first_loop = t::LoopId{};
    if (c == 1) x.loops[l.index].alive = false;
    if (c == 2) x.loops[l.index].first = t::CoedgeId{};
    const std::string dx = dump(x);
    CAD_CHECK(!ops::add_recess_topology(x, t::make_handle<t::FaceTag>(0), kSlot, kDown).has_value());
    CAD_CHECK(dump(x) == dx);
  }
}
