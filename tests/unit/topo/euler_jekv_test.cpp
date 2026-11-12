// euler_jekv_test.cpp — acceptance tests for T-085: the inverse Euler operator jekv in
// cad/topo/euler_inverse.hpp (join edge kill onto the end of edge keep and kill the vertex between
// them; the inverse of semv).
//
// - semv then jekv on each of the cube's 12 edges, on a spur (both orientations) and on a closed
//   edge: every record that existed before semv is exactly as it was, and semv's records are dead
//   (with their fields kept, except on the spur, where the two new coedges are neighbours);
// - joining a closed edge's two halves the other way round (at the old vertex);
// - an edge split twice, joined back in both orders (dead edges at V are not counted);
// - a random build of semv splits taken down in reverse and in random order;
// - a loop whose `first` names a killed coedge moves on to that coedge's successor;
// - a failed precondition returns nullopt and leaves the body exactly as it was: out of range, dead
//   (also where every other precondition holds), keep == kill (a closed edge), keep's end not kill's
//   start (also at a vertex with two ends), a cube corner (three edges), and a vertex with three
//   edge ends from two edges (a closed edge and a spur).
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
std::vector<std::uint32_t> ring_of(const t::Body& b, t::LoopId l) {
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

// Turns edge e around by hand: swaps v0 and v1, flips both coedges' `reversed`, and stores the other
// coedge. The body stays valid; only the edge's direction and stored coedge change.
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

// semv at the point a fraction f of the way from e's v0 to its v1.
t::SemvResult split(t::Body& b, t::EdgeId e, double f) {
  const Point3 a = t::at(b, t::at(b, e).v0).point, z = t::at(b, t::at(b, e).v1).point;
  return *t::semv(b, e, a + (z - a) * f);
}

// An isolated vertex at the origin with a closed edge on it (mef on the isolated-vertex loop).
struct Closed {
  t::Body b;
  t::MvfsResult m;
  t::MefResult r;
};
Closed closed_edge() {
  Closed c;
  c.b.tol = kTol;
  c.m = t::mvfs(c.b, Point3{0, 0, 0});
  c.r = *t::mef(c.b, c.m.loop, t::CoedgeId{}, t::CoedgeId{});
  return c;
}

}  // namespace

CAD_TEST(cube_round_trip) {
  const t::Body cube = topo_test::cube(kTol);
  for (std::uint32_t i = 0; i < 12; ++i) {
    t::Body b = cube;
    const t::SemvResult r = split(b, t::EdgeId{i}, 0.5);
    const t::Body b1 = b;
    const std::optional<t::JekvResult> j = t::jekv(b, t::EdgeId{i}, r.edge);
    CAD_REQUIRE(j.has_value());
    CAD_CHECK(j->vertex == r.vertex && j->edge == r.edge);
    CAD_CHECK(dump(b) == dump(undone(cube, b1)));
    CAD_CHECK(valid(b) && euler(b) == 2);
  }
}

CAD_TEST(spur_round_trip) {
  // semv on a spur puts both new coedges in one gap of one ring; jekv unlinks them one after the
  // other. Both directions of the spur.
  for (const bool turned : {false, true}) {
    t::Body b = topo_test::cube(kTol);
    const t::MevResult s = *t::mev(b, t::at(b, t::CoedgeId{3}).loop, t::CoedgeId{3}, Point3{0.5, 0.5, 0.5});
    if (turned) flip(b, s.edge);
    CAD_REQUIRE(valid(b));
    const t::Body b0 = b;
    const t::SemvResult r = split(b, s.edge, 0.25);
    CAD_REQUIRE(t::jekv(b, s.edge, r.edge).has_value());
    // The records before semv exactly as they were; semv's dead (unlinking the first new coedge
    // rewrote a link of the second, its neighbour, before it died, so their fields are not compared).
    CAD_CHECK(back_to(b, b0));
    CAD_CHECK(valid(b));
  }
}

CAD_TEST(closed_edge) {
  // semv on a closed edge at v: e runs v -> V, the new edge V -> v; rings of two coedges.
  Closed c = closed_edge();
  const t::Body b0 = c.b;
  const t::SemvResult r = split(c.b, c.r.edge, 0.0);
  const t::Body b1 = c.b;
  CAD_REQUIRE(t::jekv(c.b, c.r.edge, r.edge).has_value());
  CAD_CHECK(dump(c.b) == dump(undone(b0, b1)));
  CAD_CHECK(valid(c.b) && euler(c.b) == 2);
  // The other way round: the new edge ends at v where e starts, and v has only those two ends; the
  // new edge is kept, closed at V, and v dies.
  Closed d = closed_edge();
  const t::VertexId v = t::at(d.b, d.r.edge).v0;
  const t::SemvResult r2 = split(d.b, d.r.edge, 0.0);
  const std::optional<t::JekvResult> j = t::jekv(d.b, r2.edge, d.r.edge);
  CAD_REQUIRE(j.has_value());
  CAD_CHECK(j->vertex == v && j->edge == d.r.edge);
  CAD_CHECK(t::at(d.b, r2.edge).v0 == r2.vertex && t::at(d.b, r2.edge).v1 == r2.vertex);
  CAD_CHECK(!t::at(d.b, v).alive && !t::at(d.b, d.r.edge).alive);
  CAD_CHECK(ring_of(d.b, d.m.loop).size() == 1 && ring_of(d.b, d.r.loop).size() == 1);
  CAD_CHECK(valid(d.b) && euler(d.b) == 2);
}

CAD_TEST(split_twice) {
  const t::Body cube = topo_test::cube(kTol);
  t::Body b = cube;
  const t::EdgeId e{4};
  const t::SemvResult r1 = split(b, e, 2.0 / 3.0);  // e: v0 -> V1, E2: V1 -> v1
  const t::Body b1 = b;
  const t::SemvResult r2 = split(b, e, 0.5);        // e: v0 -> V2, E3: V2 -> V1
  const t::Body b2 = b;
  // In reverse: (e, E3) at V2, then (e, E2) at V1, where dead E3 still ends.
  CAD_REQUIRE(t::jekv(b, e, r2.edge).has_value());
  CAD_CHECK(dump(b) == dump(undone(b1, b2)));
  const std::optional<t::JekvResult> j = t::jekv(b, e, r1.edge);
  CAD_REQUIRE(j.has_value());
  CAD_CHECK(j->vertex == r1.vertex);
  CAD_CHECK(back_to(b, cube));
  CAD_CHECK(valid(b));
  // The other order: (E3, E2) at V1, then (e, E3) at V2.
  b = b2;
  CAD_REQUIRE(t::jekv(b, r2.edge, r1.edge).has_value());
  CAD_CHECK(valid(b) && euler(b) == 2);
  CAD_CHECK(t::at(b, r2.edge).v1 == t::at(cube, e).v1);
  CAD_REQUIRE(t::jekv(b, e, r2.edge).has_value());
  CAD_CHECK(back_to(b, cube));
  CAD_CHECK(valid(b));
}

CAD_TEST(random_split_and_join) {
  std::mt19937 g(8501);
  for (int trial = 0; trial < 20; ++trial) {
    const t::Body cube = topo_test::cube(kTol);
    t::Body b = cube;
    std::vector<t::EdgeId> kept;
    std::vector<t::SemvResult> made;
    for (int step = 0; step < 30; ++step) {
      std::vector<t::EdgeId> live;
      for (std::uint32_t i = 0; i < b.edges.size(); ++i)
        if (b.edges[i].alive) live.push_back(t::EdgeId{i});
      const t::EdgeId e = live[g() % live.size()];
      kept.push_back(e);
      made.push_back(split(b, e, 0.5));
    }
    CAD_REQUIRE(valid(b));
    const t::Body b1 = b;
    // In reverse: each jekv undoes its semv.
    for (std::size_t k = made.size(); k-- > 0;) {
      CAD_REQUIRE(t::jekv(b, kept[k], made[k].edge).has_value());
      CAD_CHECK(valid(b) && euler(b) == 2);
    }
    CAD_CHECK(back_to(b, cube));
    // In random order: at every made vertex one live edge ends and one starts.
    b = b1;
    for (;;) {
      std::vector<t::VertexId> alive;
      for (const t::SemvResult& r : made)
        if (t::at(b, r.vertex).alive) alive.push_back(r.vertex);
      if (alive.empty()) break;
      const t::VertexId v = alive[g() % alive.size()];
      t::EdgeId in{}, out{};
      for (std::uint32_t i = 0; i < b.edges.size(); ++i) {
        if (!b.edges[i].alive) continue;
        if (b.edges[i].v1 == v) in = t::EdgeId{i};
        if (b.edges[i].v0 == v) out = t::EdgeId{i};
      }
      CAD_REQUIRE(in.valid() && out.valid());
      const std::optional<t::JekvResult> j = t::jekv(b, in, out);
      CAD_REQUIRE(j.has_value());
      CAD_CHECK(j->vertex == v && j->edge == out);
      CAD_CHECK(valid(b) && euler(b) == 2);
    }
    CAD_CHECK(back_to(b, cube));
  }
}

CAD_TEST(first_moves_on) {
  // A caller pointed a loop's `first` at a coedge jekv kills: it moves to that coedge's successor.
  for (const int which : {1, 2}) {
    t::Body b = topo_test::cube(kTol);
    const t::SemvResult r = split(b, t::EdgeId{7}, 0.5);
    const t::CoedgeId y = which == 1 ? r.n1 : r.n2;
    const t::LoopId l = t::at(b, y).loop;
    t::at(b, l).first = y;
    CAD_REQUIRE(valid(b));
    const t::CoedgeId succ = t::at(b, y).next;
    CAD_REQUIRE(t::jekv(b, t::EdgeId{7}, r.edge).has_value());
    CAD_CHECK(t::at(b, l).first == succ);
    CAD_CHECK(valid(b));
  }
}

CAD_TEST(failures_change_nothing) {
  t::Body b = topo_test::cube(kTol);
  const std::string d = dump(b);
  CAD_CHECK(!t::jekv(b, t::EdgeId{}, t::EdgeId{0}).has_value());
  CAD_CHECK(!t::jekv(b, t::EdgeId{0}, t::EdgeId{}).has_value());
  CAD_CHECK(!t::jekv(b, t::EdgeId{12}, t::EdgeId{0}).has_value());
  CAD_CHECK(!t::jekv(b, t::EdgeId{0}, t::EdgeId{12}).has_value());
  // Every pair of cube edges: every vertex has three edges, so none can be joined.
  for (std::uint32_t i = 0; i < 12; ++i)
    for (std::uint32_t k = 0; k < 12; ++k) CAD_CHECK(!t::jekv(b, t::EdgeId{i}, t::EdgeId{k}).has_value());
  CAD_CHECK(dump(b) == d);
  // Dead edges, after a join.
  const t::SemvResult r = split(b, t::EdgeId{2}, 0.5);
  CAD_REQUIRE(t::jekv(b, t::EdgeId{2}, r.edge).has_value());
  const std::string d2 = dump(b);
  CAD_CHECK(!t::jekv(b, t::EdgeId{2}, r.edge).has_value());
  CAD_CHECK(!t::jekv(b, r.edge, t::EdgeId{2}).has_value());
  CAD_CHECK(dump(b) == d2);
  // A dead keep or kill where everything else holds. Split edge 4 twice and join (4, E3): dead E3
  // ends at V1, where only edge 4 and E2 end now; (E3, E2) must fail.
  t::Body k = topo_test::cube(kTol);
  const t::SemvResult k1 = split(k, t::EdgeId{4}, 2.0 / 3.0);
  const t::SemvResult k2 = split(k, t::EdgeId{4}, 0.5);
  CAD_REQUIRE(t::jekv(k, t::EdgeId{4}, k2.edge).has_value());
  CAD_REQUIRE(t::at(k, k2.edge).v1 == k1.vertex && t::at(k, t::EdgeId{4}).v1 == k1.vertex);
  const std::string d5 = dump(k);
  CAD_CHECK(!t::jekv(k, k2.edge, k1.edge).has_value());
  CAD_CHECK(dump(k) == d5);
  // A spur grown from the split vertex V and killed again (kev) starts at V, where only edge 9 and
  // the new edge end: (9, dead spur) must fail.
  t::Body q = topo_test::cube(kTol);
  const t::SemvResult qs = split(q, t::EdgeId{9}, 0.5);
  const t::CoedgeId into_v = t::at(q, qs.n1).prev;  // n1 starts at V, so the coedge before it ends there
  const t::MevResult spur = *t::mev(q, t::at(q, qs.n1).loop, into_v, Point3{0.5, 0.5, 0.5});
  CAD_REQUIRE(t::at(q, spur.edge).v0 == qs.vertex);
  CAD_REQUIRE(t::kev(q, spur.edge).has_value());
  CAD_REQUIRE(valid(q));
  const std::string d6 = dump(q);
  CAD_CHECK(!t::jekv(q, t::EdgeId{9}, spur.edge).has_value());
  CAD_CHECK(dump(q) == d6);
  // keep ends at a vertex with two ends (edge 9's V), but kill starts elsewhere.
  for (std::uint32_t i = 0; i < 12; ++i)
    if (i != 9) CAD_CHECK(!t::jekv(q, t::EdgeId{9}, t::EdgeId{i}).has_value());
  CAD_CHECK(dump(q) == d6);
  // keep == kill: a closed edge meets itself end to start at a vertex with just its two ends.
  Closed c = closed_edge();
  const std::string d3 = dump(c.b);
  CAD_CHECK(!t::jekv(c.b, c.r.edge, c.r.edge).has_value());
  CAD_CHECK(dump(c.b) == d3);
  // Two edges, three ends at v: the closed edge (two) and a spur starting there (one).
  Closed s = closed_edge();
  const t::VertexId v = t::at(s.b, s.r.edge).v0;
  const t::MevResult sp = *t::mev(s.b, s.m.loop, s.r.n1, Point3{1, 0, 0});
  CAD_REQUIRE(t::at(s.b, sp.edge).v0 == v);
  CAD_REQUIRE(valid(s.b));
  const std::string d4 = dump(s.b);
  CAD_CHECK(!t::jekv(s.b, s.r.edge, sp.edge).has_value());
  CAD_CHECK(dump(s.b) == d4);
}
