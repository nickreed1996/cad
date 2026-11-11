// euler_kev_test.cpp — acceptance tests for T-079: the inverse Euler operator kev in
// cad/topo/euler_inverse.hpp (kill a spur edge and its free vertex; the inverse of mev).
//
// - mev then kev, from an isolated-vertex loop and after every coedge of a cube: every record that
//   existed before mev is exactly as it was, and mev's records are dead with their fields kept;
// - a chain of spurs taken down from the tip; the middle of a chain is not a spur, its first edge is
//   a spur at the far end;
// - the loop's `first` on the killed coedges moves to the coedge after the spur;
// - the tip found through the partner (an edge whose stored coedge runs back to the kept end), and a
//   ring of two whose stored coedge runs the other way (the first rule decides which end dies);
// - a long random build of spurs in a cube face, taken down in random order: valid after every step;
// - a failed precondition returns nullopt and leaves the body exactly as it was.
#include "cad/topo/euler_inverse.hpp"
#include "cad/topo/euler.hpp"
#include "cad/topo/validate.hpp"
#include "cad_test.hpp"
#include "polyhedron_fixture.hpp"

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <random>
#include <string>
#include <vector>

namespace t = cad::topo;
using cad::math::Point3;
using Ring = std::vector<std::uint32_t>;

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
// V - E + 2F - L over the live entities (one shell here).
long euler(const t::Body& b) {
  long v = 0, e = 0, f = 0, l = 0;
  for (const auto& x : b.vertices) v += x.alive ? 1 : 0;
  for (const auto& x : b.edges) e += x.alive ? 1 : 0;
  for (const auto& x : b.faces) f += x.alive ? 1 : 0;
  for (const auto& x : b.loops) l += x.alive ? 1 : 0;
  return v - e + 2 * f - l;
}

// The body expected after records were appended to `before` (giving `after`) and then undone: the
// records `before` had, exactly as they were; the appended ones as in `after`, but dead.
template <class T>
void restore(std::vector<T>& w, const std::vector<T>& before) {
  for (std::size_t i = 0; i < w.size(); ++i) {
    if (i < before.size())
      w[i] = before[i];
    else
      w[i].alive = false;
  }
}
t::Body undone(const t::Body& before, const t::Body& after) {
  t::Body w = after;
  restore(w.lumps, before.lumps);
  restore(w.shells, before.shells);
  restore(w.faces, before.faces);
  restore(w.loops, before.loops);
  restore(w.coedges, before.coedges);
  restore(w.edges, before.edges);
  restore(w.vertices, before.vertices);
  return w;
}

// True if every record `before` had is in b exactly as it was and every record appended since is
// dead (the dead ones' other fields are not compared: kills in another order than the appends leave
// their links as they were at the moment each died).
template <class T>
std::vector<T> head(const std::vector<T>& v, std::size_t n) {
  return std::vector<T>(v.begin(), v.begin() + static_cast<std::ptrdiff_t>(n));
}
template <class T>
bool tail_dead(const std::vector<T>& v, std::size_t n) {
  for (std::size_t i = n; i < v.size(); ++i)
    if (v[i].alive) return false;
  return true;
}
bool back_to(const t::Body& b, const t::Body& before) {
  t::Body h = b;
  h.lumps = head(b.lumps, before.lumps.size());
  h.shells = head(b.shells, before.shells.size());
  h.faces = head(b.faces, before.faces.size());
  h.loops = head(b.loops, before.loops.size());
  h.coedges = head(b.coedges, before.coedges.size());
  h.edges = head(b.edges, before.edges.size());
  h.vertices = head(b.vertices, before.vertices.size());
  return dump(h) == dump(before) && tail_dead(b.lumps, before.lumps.size()) &&
         tail_dead(b.shells, before.shells.size()) && tail_dead(b.faces, before.faces.size()) &&
         tail_dead(b.loops, before.loops.size()) && tail_dead(b.coedges, before.coedges.size()) &&
         tail_dead(b.edges, before.edges.size()) && tail_dead(b.vertices, before.vertices.size());
}

bool is_spur(const t::Body& b, t::EdgeId e) {
  const t::CoedgeId c = t::at(b, e).coedge, p = t::at(b, c).partner;
  return t::at(b, c).next == p || t::at(b, p).next == c;
}

// Turns edge e around by hand: swaps v0 and v1, flips both coedges' `reversed`, and stores the other
// coedge. The body stays valid; only which coedge is "c" for kev changes.
void flip(t::Body& b, t::EdgeId e) {
  t::Edge& ed = t::at(b, e);
  const t::VertexId v = ed.v0;
  ed.v0 = ed.v1;
  ed.v1 = v;
  const t::CoedgeId c = ed.coedge, p = t::at(b, c).partner;
  t::at(b, c).reversed = !t::at(b, c).reversed;
  t::at(b, p).reversed = !t::at(b, p).reversed;
  ed.coedge = p;
}

}  // namespace

CAD_TEST(isolated_vertex_round_trip) {
  t::Body b;
  b.tol = kTol;
  const t::MvfsResult m = t::mvfs(b, Point3{0, 0, 0});
  const t::Body b0 = b;
  const t::MevResult r = *t::mev(b, m.loop, t::CoedgeId{}, Point3{1, 0, 0});
  const t::Body b1 = b;
  const std::optional<t::KevResult> k = t::kev(b, r.edge);
  CAD_REQUIRE(k.has_value());
  CAD_CHECK(k->vertex == r.vertex);
  CAD_CHECK(k->kept == m.vertex);
  CAD_CHECK(k->loop == m.loop);
  CAD_CHECK(dump(b) == dump(undone(b0, b1)));
  CAD_CHECK(!t::at(b, m.loop).first.valid());
  CAD_CHECK(t::at(b, m.loop).vertex == m.vertex);
  CAD_CHECK(valid(b));
}

CAD_TEST(cube_round_trip) {
  // A spur after each of the cube's 24 coedges, then kev: the cube exactly as it was.
  const t::Body cube = topo_test::cube(kTol);
  for (std::uint32_t i = 0; i < cube.coedges.size(); ++i) {
    t::Body b = cube;
    const t::CoedgeId after{i};
    const t::LoopId l = t::at(b, after).loop;
    const t::VertexId from = t::end(b, after);
    const t::MevResult r = *t::mev(b, l, after, Point3{0.5, 0.5, 0.5});
    const t::Body b1 = b;
    const std::optional<t::KevResult> k = t::kev(b, r.edge);
    CAD_REQUIRE(k.has_value());
    CAD_CHECK(k->vertex == r.vertex);
    CAD_CHECK(k->kept == from);
    CAD_CHECK(k->loop == l);
    CAD_CHECK(dump(b) == dump(undone(cube, b1)));
    CAD_CHECK(valid(b));
    CAD_CHECK(euler(b) == 2);
  }
}

CAD_TEST(spur_chain) {
  // mvfs v0; spurs a v0-v1, s v1-v2, c v2-v3 (each from the previous tip). Ring: a1 s1 c1 c2 s2 a2.
  // Both ends of the path are free: a is a spur at v0 (a2.next == a1) and c at v3.
  t::Body b;
  b.tol = kTol;
  const t::MvfsResult m = t::mvfs(b, Point3{0, 0, 0});
  const t::Body b0 = b;
  const t::MevResult a = *t::mev(b, m.loop, t::CoedgeId{}, Point3{1, 0, 0});
  const t::MevResult s = *t::mev(b, m.loop, a.c1, Point3{2, 0, 0});
  const t::MevResult c = *t::mev(b, m.loop, s.c1, Point3{3, 0, 0});
  const t::Body b1 = b;
  CAD_REQUIRE(valid(b));
  // The middle edge is not a spur: nullopt, nothing changed.
  CAD_CHECK(!t::kev(b, s.edge).has_value());
  CAD_CHECK(dump(b) == dump(b1));
  {
    // a from its far end: a1.next = s1 is not a2, a2.next = a1: the tip is end(a2) = v0, which dies;
    // the loop's first (a1) moves to nx = a1.next = s1.
    t::Body x = b;
    const std::optional<t::KevResult> k = t::kev(x, a.edge);
    CAD_REQUIRE(k.has_value());
    CAD_CHECK(k->vertex == m.vertex && k->kept == a.vertex);
    CAD_CHECK(!t::at(x, m.vertex).alive && t::at(x, a.vertex).alive);
    CAD_CHECK(t::at(x, m.loop).first == s.c1);
    CAD_CHECK((ring(x, m.loop) == Ring{s.c1.index, c.c1.index, c.c2.index, s.c2.index}));
    CAD_CHECK(valid(x) && euler(x) == 2);
  }
  // From the tip down.
  const std::optional<t::KevResult> k3 = t::kev(b, c.edge);
  CAD_REQUIRE(k3.has_value());
  CAD_CHECK(k3->vertex == c.vertex && k3->kept == s.vertex);
  CAD_CHECK((ring(b, m.loop) == Ring{a.c1.index, s.c1.index, s.c2.index, a.c2.index}));
  CAD_CHECK(valid(b) && euler(b) == 2);
  const std::optional<t::KevResult> k2 = t::kev(b, s.edge);
  CAD_REQUIRE(k2.has_value());
  CAD_CHECK(k2->vertex == s.vertex && k2->kept == a.vertex);
  CAD_CHECK((ring(b, m.loop) == Ring{a.c1.index, a.c2.index}));
  CAD_CHECK(valid(b) && euler(b) == 2);
  const std::optional<t::KevResult> k1 = t::kev(b, a.edge);
  CAD_REQUIRE(k1.has_value());
  CAD_CHECK(k1->vertex == a.vertex && k1->kept == m.vertex);
  CAD_CHECK(back_to(b, b0));
  CAD_CHECK(valid(b) && euler(b) == 2);
}

CAD_TEST(first_moves) {
  // The loop's first on either killed coedge moves to nx, the coedge that followed the spur.
  for (int which = 0; which < 2; ++which) {
    t::Body b = topo_test::cube(kTol);
    const t::CoedgeId after{5};
    const t::LoopId l = t::at(b, after).loop;
    const t::CoedgeId nx = t::at(b, after).next;
    const t::Body b0 = b;
    const t::MevResult r = *t::mev(b, l, after, Point3{0.5, 0.5, 0.5});
    t::at(b, l).first = which == 0 ? r.c1 : r.c2;
    CAD_REQUIRE(valid(b));
    const t::Body b1 = b;
    CAD_REQUIRE(t::kev(b, r.edge).has_value());
    t::Body w = undone(b0, b1);
    w.loops[l.index].first = nx;
    CAD_CHECK(dump(b) == dump(w));
    CAD_CHECK(valid(b));
  }
}

CAD_TEST(tip_through_partner) {
  // mvfs v0; spur e1 v0-v1 (c1 out, c2 back); spur e2 from v0 after c2: d1 out to v2, d2 back.
  // Ring c1 c2 d1 d2. Flip e2: its stored coedge is now d2, forward from v2 to v0, and d1 is
  // reversed. d2.next = c1 is not d1, but d1.next = d2: the tip is end(d1) = v2, found by the second
  // rule.
  t::Body b;
  b.tol = kTol;
  const t::MvfsResult m = t::mvfs(b, Point3{0, 0, 0});
  const t::MevResult e1 = *t::mev(b, m.loop, t::CoedgeId{}, Point3{1, 0, 0});
  const t::MevResult e2 = *t::mev(b, m.loop, e1.c2, Point3{0, 1, 0});
  flip(b, e2.edge);
  CAD_REQUIRE(valid(b));
  CAD_REQUIRE(t::at(b, e2.edge).coedge == e2.c2);
  t::Body w = b;
  w.coedges[e1.c2.index].next = e1.c1;
  w.coedges[e1.c1.index].prev = e1.c2;
  w.edges[e2.edge.index].alive = false;
  w.coedges[e2.c1.index].alive = false;
  w.coedges[e2.c2.index].alive = false;
  w.vertices[e2.vertex.index].alive = false;
  const std::optional<t::KevResult> k = t::kev(b, e2.edge);
  CAD_REQUIRE(k.has_value());
  CAD_CHECK(k->vertex == e2.vertex);
  CAD_CHECK(k->kept == m.vertex);
  CAD_CHECK(k->loop == m.loop);
  CAD_CHECK(dump(b) == dump(w));
  CAD_CHECK(valid(b));
  // The same with the first spur flipped instead, and kev on it: c = c2 (forward now, v1 -> v0),
  // c2.next = d1 is not c1, c1.next = c2: the tip is end(c1) = v1.
  t::Body b2;
  b2.tol = kTol;
  const t::MvfsResult m2 = t::mvfs(b2, Point3{0, 0, 0});
  const t::MevResult f1 = *t::mev(b2, m2.loop, t::CoedgeId{}, Point3{1, 0, 0});
  const t::MevResult f2 = *t::mev(b2, m2.loop, f1.c2, Point3{0, 1, 0});
  flip(b2, f1.edge);
  CAD_REQUIRE(valid(b2));
  t::at(b2, m2.loop).first = f1.c2;
  const std::optional<t::KevResult> k2 = t::kev(b2, f1.edge);
  CAD_REQUIRE(k2.has_value());
  CAD_CHECK(k2->vertex == f1.vertex && k2->kept == m2.vertex);
  CAD_CHECK((ring(b2, m2.loop) == Ring{f2.c1.index, f2.c2.index}));
  CAD_CHECK(valid(b2));
}

CAD_TEST(ring_of_two_first_rule_wins) {
  // A lone edge v0-v1 turned around: c = c2 now runs v1 -> v0 and c2.next == c1, so the first rule
  // holds and the tip is end(c2) = v0, the mvfs vertex; the loop keeps v1.
  t::Body b;
  b.tol = kTol;
  const t::MvfsResult m = t::mvfs(b, Point3{0, 0, 0});
  const t::MevResult r = *t::mev(b, m.loop, t::CoedgeId{}, Point3{1, 0, 0});
  flip(b, r.edge);
  CAD_REQUIRE(valid(b));
  t::Body w = b;
  w.loops[m.loop.index].first = t::CoedgeId{};
  w.loops[m.loop.index].vertex = r.vertex;
  w.edges[r.edge.index].alive = false;
  w.coedges[r.c1.index].alive = false;
  w.coedges[r.c2.index].alive = false;
  w.vertices[m.vertex.index].alive = false;
  const std::optional<t::KevResult> k = t::kev(b, r.edge);
  CAD_REQUIRE(k.has_value());
  CAD_CHECK(k->vertex == m.vertex);
  CAD_CHECK(k->kept == r.vertex);
  CAD_CHECK(dump(b) == dump(w));
  CAD_CHECK(valid(b));
}

CAD_TEST(random_build_and_teardown) {
  std::mt19937 g(7901);
  for (int trial = 0; trial < 20; ++trial) {
    const t::Body cube = topo_test::cube(kTol);
    t::Body b = cube;
    const t::LoopId l = t::at(b, t::FaceId{static_cast<std::uint32_t>(trial % 6)}).first_loop;
    std::vector<t::EdgeId> spurs;
    for (int step = 0; step < 30; ++step) {
      std::vector<t::CoedgeId> in;
      for (std::uint32_t i = 0; i < b.coedges.size(); ++i)
        if (b.coedges[i].alive && b.coedges[i].loop == l) in.push_back(t::CoedgeId{i});
      const t::CoedgeId after = in[g() % in.size()];
      const t::MevResult r = *t::mev(b, l, after, Point3{0.5, 0.5, static_cast<double>(step)});
      spurs.push_back(r.edge);
    }
    CAD_REQUIRE(valid(b));
    // Kill a random spur among the live ones until none is left (30 kills; bounded so that a kev that
    // leaves its edge alive fails instead of looping); edges that are not spurs yet fail.
    for (int round = 0; round < 60; ++round) {
      std::vector<t::EdgeId> live, ready;
      for (const t::EdgeId e : spurs)
        if (t::at(b, e).alive) {
          live.push_back(e);
          if (is_spur(b, e)) ready.push_back(e);
        }
      if (live.empty()) break;
      CAD_REQUIRE(!ready.empty());
      for (const t::EdgeId e : live)
        if (!is_spur(b, e)) {
          const std::string before = dump(b);
          CAD_CHECK(!t::kev(b, e).has_value());
          CAD_CHECK(dump(b) == before);
          break;
        }
      const t::EdgeId e = ready[g() % ready.size()];
      const std::optional<t::KevResult> k = t::kev(b, e);
      CAD_REQUIRE(k.has_value());
      CAD_CHECK(!t::at(b, k->vertex).alive && t::at(b, k->kept).alive);
      CAD_CHECK(k->loop == l);
      CAD_CHECK(valid(b));
      CAD_CHECK(euler(b) == 2);
    }
    CAD_CHECK(back_to(b, cube));
  }
}

CAD_TEST(failures_change_nothing) {
  t::Body b = topo_test::cube(kTol);
  const std::string d = dump(b);
  CAD_CHECK(!t::kev(b, t::EdgeId{}).has_value());
  CAD_CHECK(!t::kev(b, t::EdgeId{12}).has_value());
  CAD_CHECK(!t::kev(b, t::EdgeId{999}).has_value());
  for (std::uint32_t i = 0; i < 12; ++i) CAD_CHECK(!t::kev(b, t::EdgeId{i}).has_value());  // no spurs
  CAD_CHECK(dump(b) == d);
  // A dead spur: killed once, it cannot be killed again.
  const t::MevResult r = *t::mev(b, t::at(b, t::CoedgeId{3}).loop, t::CoedgeId{3}, Point3{0.5, 0.5, 0.5});
  CAD_REQUIRE(t::kev(b, r.edge).has_value());
  const std::string d2 = dump(b);
  CAD_CHECK(!t::kev(b, r.edge).has_value());
  CAD_CHECK(dump(b) == d2);
}
