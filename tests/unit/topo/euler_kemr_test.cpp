// euler_kemr_test.cpp — acceptance tests for T-069: the Euler operator kemr in cad/topo/euler.hpp.
//
// - the worked example of docs/algorithms/brep-validity-and-euler.md (a cylinder without seams):
//   every field of every record after kemr, against a copy edited by hand;
// - a spur killed from its outward coedge (the old loop keeps nothing and holds the tip vertex) and
//   from its returning coedge (the new loop holds the tip vertex), with the loop's `first` on the
//   killed coedge;
// - a loop of just one edge's two coedges: both loops become isolated-vertex loops;
// - a bridge to an inner triangle: both parts several coedges long, every coedge of the moved part
//   relabelled, the new loop right after the old one in the face's list;
// - a long random build of mev, mef, semv and kemr steps: valid after every step, V - E + 2F - L = 2;
// - a failed precondition returns nullopt and leaves the body exactly as it was.
// Arrays are shrunk to fit before kemr where noted, so the loop append reallocates and a reference
// held across it is caught by the address sanitizer.
#include "cad/topo/euler.hpp"
#include "cad/topo/validate.hpp"
#include "cad_test.hpp"
#include "polyhedron_fixture.hpp"

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <optional>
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
long euler(const t::Body& b) {
  long v = 0, e = 0, f = 0, l = 0;
  for (const auto& x : b.vertices) v += x.alive ? 1 : 0;
  for (const auto& x : b.edges) e += x.alive ? 1 : 0;
  for (const auto& x : b.faces) f += x.alive ? 1 : 0;
  for (const auto& x : b.loops) l += x.alive ? 1 : 0;
  return v - e + 2 * f - l;
}

void shrink(t::Body& b) {
  b.vertices.shrink_to_fit();
  b.edges.shrink_to_fit();
  b.coedges.shrink_to_fit();
  b.loops.shrink_to_fit();
  b.faces.shrink_to_fit();
  b.shells.shrink_to_fit();
  b.lumps.shrink_to_fit();
}

// The loops of a face in list order.
Ring loops_of(const t::Body& b, t::FaceId f) {
  Ring r;
  for (t::LoopId l = t::at(b, f).first_loop; l.valid() && r.size() < 1000; l = t::at(b, l).next) r.push_back(l.index);
  return r;
}

// The live coedges whose `loop` field is l, in index order.
Ring members(const t::Body& b, t::LoopId l) {
  Ring r;
  for (std::uint32_t i = 0; i < b.coedges.size(); ++i)
    if (b.coedges[i].alive && b.coedges[i].loop == l) r.push_back(i);
  return r;
}

}  // namespace

CAD_TEST(cylinder_worked_example) {
  // mvfs (vertex 0, loop 0) -> mef(L0) closed edge 0 at v0: c0 in loop 0, c1 in loop 1 (face 1)
  // -> mev(L0, c0) spur edge 1 to v1: c2 out, c3 back; ring of L0: c0, c2, c3
  // -> mef(L0, c2, c2) closed edge 2 at v1: c4 in loop 0, c5 in loop 2 (face 2); ring c0, c2, c4, c3
  // -> kemr(c2): edge 1, c2, c3 dead; loop 0 keeps c4, new loop 3 (face 0, after loop 0) takes c0.
  t::Body b;
  b.tol = kTol;
  const t::MvfsResult m = t::mvfs(b, Point3{0, 0, 0});
  const t::MefResult f1 = *t::mef(b, m.loop, t::CoedgeId{}, t::CoedgeId{});
  const t::MevResult s = *t::mev(b, m.loop, f1.n1, Point3{0, 0, 1});
  const t::MefResult f3 = *t::mef(b, m.loop, s.c1, s.c1);
  CAD_REQUIRE(f1.n1.index == 0 && s.c1.index == 2 && s.c2.index == 3 && f3.n1.index == 4);
  CAD_REQUIRE((ring(b, m.loop) == Ring{4, 3, 0, 2}));
  CAD_REQUIRE(valid(b));
  t::Body w = b;  // the expected result, edited by hand
  w.edges[1].alive = false;
  w.coedges[2].alive = false;
  w.coedges[3].alive = false;
  w.loops[0].first = t::CoedgeId{4};
  w.loops[0].next = t::LoopId{3};
  w.coedges[4].next = t::CoedgeId{4};
  w.coedges[4].prev = t::CoedgeId{4};
  w.coedges[0].next = t::CoedgeId{0};
  w.coedges[0].prev = t::CoedgeId{0};
  w.coedges[0].loop = t::LoopId{3};
  w.loops.push_back(t::Loop{t::FaceId{0}, t::CoedgeId{0}, t::VertexId{}, t::LoopId{}, true});
  shrink(b);
  const std::optional<t::KemrResult> r = t::kemr(b, s.c1);
  CAD_REQUIRE(r.has_value());
  CAD_CHECK(r->loop.index == 3);
  CAD_CHECK(dump(b) == dump(w));
  CAD_CHECK(valid(b));
  CAD_CHECK(euler(b) == 2);
  CAD_CHECK((loops_of(b, m.face) == Ring{0, 3}));
}

CAD_TEST(spur_from_its_outward_coedge) {
  // Tetrahedron face 0 is loop 0, ring c0 (0->2), c1 (2->1), c2 (1->0). mev(L0, c0) adds vertex 4
  // and spur edge 6: c12 out (2->4), c13 back. Ring c0, c12, c13, c1, c2. kemr(c12): the part
  // c12.next .. c13.prev is empty, so loop 0 holds vertex 4 (end of c12); the new loop 4 takes
  // c13.next .. c12.prev = c1, c2, c0.
  t::Body b = topo_test::tetrahedron(kTol);
  b.tol = kTol;
  const t::MevResult s = *t::mev(b, t::LoopId{0}, t::CoedgeId{0}, Point3{0.2, 0.2, 0});
  CAD_REQUIRE(s.c1.index == 12 && s.c2.index == 13 && s.vertex.index == 4);
  t::at(b, t::LoopId{0}).first = s.c1;  // first on the killed coedge
  CAD_REQUIRE(valid(b));
  t::Body w = b;
  w.edges[6].alive = false;
  w.coedges[12].alive = false;
  w.coedges[13].alive = false;
  w.loops[0].first = t::CoedgeId{};
  w.loops[0].vertex = t::VertexId{4};
  w.loops[0].next = t::LoopId{4};
  w.coedges[0].next = t::CoedgeId{1};
  w.coedges[1].prev = t::CoedgeId{0};
  for (std::uint32_t i : {0u, 1u, 2u}) w.coedges[i].loop = t::LoopId{4};
  w.loops.push_back(t::Loop{t::FaceId{0}, t::CoedgeId{1}, t::VertexId{}, t::LoopId{}, true});
  shrink(b);
  const std::optional<t::KemrResult> r = t::kemr(b, s.c1);
  CAD_REQUIRE(r.has_value());
  CAD_CHECK(r->loop.index == 4);
  CAD_CHECK(dump(b) == dump(w));
  CAD_CHECK(valid(b));
  CAD_CHECK(euler(b) == 2);
}

CAD_TEST(spur_from_its_returning_coedge) {
  // As above, but kemr(c13) with loop 0's first on c13: loop 0 keeps c13.next .. c12.prev = c1, c2,
  // c0 (first c1); the part c12.next .. c13.prev is empty, so the new loop 4 holds vertex 4 (end of
  // c12, the partner).
  t::Body b = topo_test::tetrahedron(kTol);
  b.tol = kTol;
  const t::MevResult s = *t::mev(b, t::LoopId{0}, t::CoedgeId{0}, Point3{0.2, 0.2, 0});
  t::at(b, t::LoopId{0}).first = s.c2;
  CAD_REQUIRE(valid(b));
  t::Body w = b;
  w.edges[6].alive = false;
  w.coedges[12].alive = false;
  w.coedges[13].alive = false;
  w.loops[0].first = t::CoedgeId{1};
  w.loops[0].next = t::LoopId{4};
  w.coedges[0].next = t::CoedgeId{1};
  w.coedges[1].prev = t::CoedgeId{0};
  w.loops.push_back(t::Loop{t::FaceId{0}, t::CoedgeId{}, t::VertexId{4}, t::LoopId{}, true});
  shrink(b);
  const std::optional<t::KemrResult> r = t::kemr(b, s.c2);
  CAD_REQUIRE(r.has_value());
  CAD_CHECK(r->loop.index == 4);
  CAD_CHECK(dump(b) == dump(w));
  CAD_CHECK(valid(b));
  CAD_CHECK(euler(b) == 2);
}

CAD_TEST(loop_of_one_edge) {
  // mvfs, mev from the isolated vertex: ring c0 (0->1), c1 (1->0). kemr(c0): both parts empty; loop 0
  // holds vertex 1 (end of c0), the new loop 1 vertex 0 (end of c1). kemr(c1) on a fresh copy swaps
  // them.
  for (int k = 0; k < 2; ++k) {
    t::Body b;
    b.tol = kTol;
    const t::MvfsResult m = t::mvfs(b, Point3{0, 0, 0});
    const t::MevResult s = *t::mev(b, m.loop, t::CoedgeId{}, Point3{1, 0, 0});
    const std::optional<t::KemrResult> r = t::kemr(b, k == 0 ? s.c1 : s.c2);
    CAD_REQUIRE(r.has_value());
    CAD_CHECK(r->loop.index == 1);
    const t::Loop& l0 = t::at(b, m.loop);
    const t::Loop& l1 = t::at(b, r->loop);
    CAD_CHECK(!l0.first.valid() && !l1.first.valid());
    CAD_CHECK(l0.vertex.index == (k == 0 ? 1u : 0u) && l1.vertex.index == (k == 0 ? 0u : 1u));
    CAD_CHECK(l0.next == r->loop && !l1.next.valid() && l1.face == m.face && l1.alive);
    CAD_CHECK(!t::at(b, s.edge).alive && !t::at(b, s.c1).alive && !t::at(b, s.c2).alive);
    CAD_CHECK(valid(b));
    CAD_CHECK(euler(b) == 2);
  }
}

CAD_TEST(bridge_to_inner_triangle) {
  // Cube face 0 is loop 0, four coedges. From the end of its first coedge a: a bridge c (out to w0)
  // and p (back), a path w0 -> w1 -> w2, and mef(L0, c, s2) closing w0 -> w2, which splits off the
  // triangle as a new face. Loop 0's ring is then a, c, n1, (w2 -> w1), (w1 -> w0), p, and the other
  // three square coedges. kemr(c): loop 0 keeps n1 .. (w1 -> w0), a hole around the triangle; the
  // new loop takes p.next .. a, the square. Then a second face loop list check: the new loop lies
  // between loop 0 and the loop that followed it.
  t::Body b = topo_test::cube(kTol);
  b.tol = kTol;
  const t::LoopId l0{0};
  const t::CoedgeId a = t::at(b, l0).first;
  const t::MevResult br = *t::mev(b, l0, a, Point3{0.3, 0.3, 0});
  const t::MevResult s1 = *t::mev(b, l0, br.c1, Point3{0.6, 0.3, 0});
  const t::MevResult s2 = *t::mev(b, l0, s1.c1, Point3{0.3, 0.6, 0});
  const t::MefResult tri = *t::mef(b, l0, br.c1, s2.c1);
  CAD_REQUIRE(valid(b));
  const Ring before = ring(b, l0);
  CAD_REQUIRE(before.size() == 9);
  // The two parts, read off the ring as it is now.
  Ring part_a, part_b;
  {
    std::size_t ic = 0, ip = 0;
    for (std::size_t i = 0; i < before.size(); ++i) {
      if (before[i] == br.c1.index) ic = i;
      if (before[i] == br.c2.index) ip = i;
    }
    for (std::size_t i = (ic + 1) % 9; i != ip; i = (i + 1) % 9) part_a.push_back(before[i]);
    for (std::size_t i = (ip + 1) % 9; i != ic; i = (i + 1) % 9) part_b.push_back(before[i]);
  }
  CAD_REQUIRE((part_a == Ring{tri.n1.index, s2.c2.index, s1.c2.index}));
  CAD_REQUIRE(part_b.size() == 4 && part_b.back() == a.index);
  const std::size_t nloops = b.loops.size(), nedges = b.edges.size(), ncoedges = b.coedges.size();
  shrink(b);
  const std::optional<t::KemrResult> r = t::kemr(b, br.c1);
  CAD_REQUIRE(r.has_value());
  CAD_CHECK(r->loop.index == nloops);
  CAD_CHECK(b.loops.size() == nloops + 1 && b.edges.size() == nedges && b.coedges.size() == ncoedges);
  CAD_CHECK(ring(b, l0) == part_a);
  CAD_CHECK(ring(b, r->loop) == part_b);
  Ring sorted_b = part_b, sorted_a = part_a;
  std::sort(sorted_b.begin(), sorted_b.end());
  std::sort(sorted_a.begin(), sorted_a.end());
  CAD_CHECK(members(b, r->loop) == sorted_b);
  CAD_CHECK(members(b, l0) == sorted_a);
  CAD_CHECK(!t::at(b, br.edge).alive && !t::at(b, br.c1).alive && !t::at(b, br.c2).alive);
  CAD_CHECK(!t::at(b, l0).vertex.valid() && !t::at(b, r->loop).vertex.valid());
  CAD_CHECK((loops_of(b, t::FaceId{0}) == Ring{0, r->loop.index}));
  CAD_CHECK(valid(b));
  CAD_CHECK(euler(b) == 2);
  // A spur from the hole loop, killed from its returning coedge: its isolated-vertex loop goes
  // between loop 0 and the square loop.
  const t::MevResult sp = *t::mev(b, l0, tri.n1, Point3{0.4, 0.4, 0});
  const std::optional<t::KemrResult> r2 = t::kemr(b, sp.c2);
  CAD_REQUIRE(r2.has_value());
  CAD_CHECK((loops_of(b, t::FaceId{0}) == Ring{0, r2->loop.index, r->loop.index}));
  CAD_CHECK(t::at(b, r2->loop).vertex == sp.vertex && !t::at(b, r2->loop).first.valid());
  // Loop 0 now starts at the spur's c2.next, the coedge after tri.n1: the same three, rotated.
  CAD_CHECK((ring(b, l0) == Ring{s2.c2.index, s1.c2.index, tri.n1.index}));
  CAD_CHECK(valid(b));
  CAD_CHECK(euler(b) == 2);
}

CAD_TEST(long_build_stays_valid) {
  // 400 steps of mev, mef, semv and kemr on loops, coedges and edges chosen by a fixed rule: valid
  // after every step, counts by the table, V - E + 2F - L = 2.
  t::Body b;
  b.tol = kTol;
  t::mvfs(b, Point3{0, 0, 0});
  int bad = 0;
  int kemrs = 0;
  std::uint64_t s = 69;
  auto next = [&s](std::size_t n) {
    s = s * 6364136223846793005ULL + 1442695040888963407ULL;
    return static_cast<std::uint32_t>((s >> 33) % n);
  };
  for (int k = 0; k < 400; ++k) {
    const std::size_t e0 = b.edges.size(), l0 = b.loops.size(), c0 = b.coedges.size(), v0 = b.vertices.size(),
                      f0 = b.faces.size();
    const std::uint32_t op = next(4);
    const t::LoopId l{next(b.loops.size())};
    const Ring rg = ring(b, l);
    if (op == 3) {
      // kemr on a coedge of l whose partner is in l too, if there is one.
      Ring same;
      for (std::uint32_t c : rg)
        if (t::at(b, t::at(b, t::CoedgeId{c}).partner).loop == l) same.push_back(c);
      if (!same.empty()) {
        ++kemrs;
        const t::CoedgeId c{same[next(same.size())]};
        const t::EdgeId e = t::at(b, c).edge;
        const std::optional<t::KemrResult> r = t::kemr(b, c);
        bad += r.has_value() && b.loops.size() == l0 + 1 && b.edges.size() == e0 && b.coedges.size() == c0 &&
                       b.vertices.size() == v0 && b.faces.size() == f0 && !t::at(b, e).alive &&
                       !t::at(b, c).alive
                   ? 0
                   : 1;
      }
    } else if (op == 2 && !b.edges.empty()) {
      const t::EdgeId e{next(b.edges.size())};
      const bool ok = t::semv(b, e, Point3{static_cast<double>(k), 0.0, 0.0}).has_value();
      bad += ok == t::at(b, e).alive ? 0 : 1;
    } else {
      const t::CoedgeId a = rg.empty() ? t::CoedgeId{} : t::CoedgeId{rg[next(rg.size())]};
      if (op == 0 || rg.empty()) {
        const t::CoedgeId z = rg.empty() ? t::CoedgeId{} : t::CoedgeId{rg[next(rg.size())]};
        bad += t::mef(b, l, a, z).has_value() ? 0 : 1;
      } else {
        bad += t::mev(b, l, a, Point3{static_cast<double>(k), 1.0, 0.0}).has_value() ? 0 : 1;
      }
    }
    bad += t::check_topology(b).empty() ? 0 : 1;
    bad += euler(b) == 2 ? 0 : 1;
  }
  CAD_CHECK(bad == 0);
  CAD_CHECK(kemrs > 25);
  for (std::uint32_t i = 0; i < b.coedges.size(); ++i)
    if (b.coedges[i].alive) CAD_CHECK(t::at(b, t::at(b, t::CoedgeId{i}).next).prev.index == i);
}

CAD_TEST(preconditions) {
  t::Body base = topo_test::tetrahedron(kTol);
  base.tol = kTol;
  const t::MevResult s = *t::mev(base, t::LoopId{0}, t::CoedgeId{0}, Point3{0.2, 0.2, 0});
  const std::string before = dump(base);
  auto fails = [](t::Body b, t::CoedgeId c) {
    const std::string d0 = dump(b);
    const bool none = !t::kemr(b, c).has_value();
    return none && dump(b) == d0;
  };
  CAD_CHECK(fails(base, t::CoedgeId{1000}));  // out of range
  CAD_CHECK(fails(base, t::CoedgeId{14}));    // one past the end
  CAD_CHECK(fails(base, t::CoedgeId{}));      // invalid
  CAD_CHECK(fails(base, t::CoedgeId{0}));     // partner in another face's loop
  CAD_CHECK(fails(base, t::CoedgeId{5}));
  {
    t::Body b = base;
    t::at(b, s.c1).alive = false;  // dead
    CAD_CHECK(fails(b, s.c1));
  }
  CAD_CHECK(dump(base) == before);
  t::Body ok = base;
  CAD_CHECK(t::kemr(ok, s.c1).has_value());
  CAD_CHECK(valid(ok));
}
