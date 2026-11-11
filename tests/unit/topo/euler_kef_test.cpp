// euler_kef_test.cpp — acceptance tests for T-082: the inverse Euler operator kef in
// cad/topo/euler_inverse.hpp (kill an edge between two faces and the face of its partner coedge,
// merging the two loops; the inverse of mef).
//
// - mef then kef, from an isolated-vertex loop and for every (a, z) pair of every cube face: every
//   record that existed before mef is exactly as it was, except the old loop's `first`, which names
//   the coedge after the killed one; mef's records are dead with their fields kept;
// - kef on each of the cube's 12 edges: a valid body with 5 faces, the right face killed, the merged
//   ring, the killed face out of the shell's face list (also when it was the list's head);
// - the case where only c's ring is c alone (the kept loop takes the partner's ring);
// - a random build of mef splits taken down in reverse (the original records back, up to `first`)
//   and in random order (valid after every step);
// - a failed precondition returns nullopt and leaves the body exactly as it was.
#include "cad/topo/euler_inverse.hpp"
#include "cad/topo/euler.hpp"
#include "cad/topo/validate.hpp"
#include "cad_test.hpp"
#include "polyhedron_fixture.hpp"

#include <algorithm>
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

// Turns edge e around by hand: swaps v0 and v1, flips both coedges' `reversed`, and stores the other
// coedge. The body stays valid; only which coedge is "c" for kef changes.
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

// The live faces of a shell's face list, in list order (at most 1000).
Ring face_list(const t::Body& b, t::ShellId s) {
  Ring r;
  for (t::FaceId f = t::at(b, s).first_face; f.valid() && r.size() < 1000; f = t::at(b, f).next) r.push_back(f.index);
  return r;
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

// back_to, except that each original loop's `first` may name any live coedge of that loop's ring in
// b (mef moves it to its new coedge; kef moves it on to that coedge's successor, not back).
bool back_to_but_first(const t::Body& b, const t::Body& before) {
  t::Body x = b;
  for (std::uint32_t i = 0; i < before.loops.size(); ++i) {
    const t::CoedgeId f = b.loops[i].first;
    if (f.valid() && f.index < b.coedges.size() && b.coedges[f.index].alive && b.coedges[f.index].loop == t::LoopId{i})
      x.loops[i].first = before.loops[i].first;
  }
  return back_to(x, before);
}

}  // namespace

CAD_TEST(isolated_vertex_round_trip) {
  t::Body b;
  b.tol = kTol;
  const t::MvfsResult m = t::mvfs(b, Point3{0, 0, 0});
  const t::Body b0 = b;
  const t::MefResult r = *t::mef(b, m.loop, t::CoedgeId{}, t::CoedgeId{});
  const t::Body b1 = b;
  const std::optional<t::KefResult> k = t::kef(b, r.edge);
  CAD_REQUIRE(k.has_value());
  CAD_CHECK(k->face == r.face && k->kept == m.face);
  CAD_CHECK(k->loop == r.loop && k->kept_loop == m.loop);
  CAD_CHECK(dump(b) == dump(undone(b0, b1)));
  CAD_CHECK(valid(b));
}

CAD_TEST(cube_round_trip) {
  const t::Body cube = topo_test::cube(kTol);
  int n = 0;
  for (std::uint32_t fi = 0; fi < 6; ++fi) {
    const t::LoopId l = t::at(cube, t::FaceId{fi}).first_loop;
    const Ring rg = ring(cube, l);
    for (const std::uint32_t ai : rg)
      for (const std::uint32_t zi : rg) {
        t::Body b = cube;
        const t::CoedgeId a{ai}, z{zi};
        const t::CoedgeId an = t::at(b, a).next, zn = t::at(b, z).next;
        const t::MefResult r = *t::mef(b, l, a, z);
        const t::Body b1 = b;
        const std::optional<t::KefResult> k = t::kef(b, r.edge);
        CAD_REQUIRE(k.has_value());
        CAD_CHECK(k->face == r.face && k->kept == t::FaceId{fi});
        CAD_CHECK(k->loop == r.loop && k->kept_loop == l);
        t::Body w = undone(cube, b1);
        w.loops[l.index].first = a == z ? an : zn;  // c's successor
        CAD_CHECK(dump(b) == dump(w));
        CAD_CHECK(valid(b) && euler(b) == 2);
        ++n;
      }
  }
  CAD_CHECK(n == 96);
}

CAD_TEST(merge_cube_faces) {
  const t::Body cube = topo_test::cube(kTol);
  for (std::uint32_t ei = 0; ei < 12; ++ei) {
    t::Body b = cube;
    const t::EdgeId e{ei};
    const t::CoedgeId c = t::at(b, e).coedge, p = t::at(b, c).partner;
    const t::LoopId lc = t::at(b, c).loop, lp = t::at(b, p).loop;
    const t::FaceId fc = t::at(b, lc).face, fp = t::at(b, lp).face;
    const Ring rc = ring(b, lc), rp = ring(b, lp);
    const std::optional<t::KefResult> k = t::kef(b, e);
    CAD_REQUIRE(k.has_value());
    CAD_CHECK(k->face == fp && k->kept == fc && k->loop == lp && k->kept_loop == lc);
    CAD_CHECK(valid(b) && euler(b) == 2);
    CAD_CHECK(!t::at(b, fp).alive && !t::at(b, lp).alive && !t::at(b, e).alive);
    CAD_CHECK(!t::at(b, c).alive && !t::at(b, p).alive);
    // The merged ring: c's ring without c, and p's ring without p (now in lc), spliced where c was:
    // c's predecessor is followed by p's successor, and p's predecessor by c's successor.
    const Ring got = ring(b, lc);
    CAD_CHECK(t::at(b, t::at(cube, c).prev).next == t::at(cube, p).next);
    CAD_CHECK(t::at(b, t::at(cube, p).prev).next == t::at(cube, c).next);
    CAD_CHECK(got.size() == 6);
    for (const std::uint32_t x : rp)
      if (x != p.index) CAD_CHECK(std::find(got.begin(), got.end(), x) != got.end() && b.coedges[x].loop == lc);
    for (const std::uint32_t x : rc)
      if (x != c.index) CAD_CHECK(std::find(got.begin(), got.end(), x) != got.end());
    // The shell's face list lost fp and kept the order of the rest.
    Ring fl;
    for (std::uint32_t f = 0; f < 6; ++f)
      if (f != fp.index) fl.push_back(f);
    CAD_CHECK(face_list(b, t::at(b, fc).shell) == fl);
  }
}

CAD_TEST(killed_face_heads_the_list) {
  // Turned around, edge 0's stored coedge is in a side face and its partner in face 0, the head of
  // the shell's face list: face 0 dies and the list starts at its old next.
  t::Body b = topo_test::cube(kTol);
  const t::ShellId s = t::at(b, t::FaceId{0}).shell;
  CAD_REQUIRE(t::at(b, s).first_face == t::FaceId{0});
  flip(b, t::EdgeId{0});
  CAD_REQUIRE(valid(b));
  const std::optional<t::KefResult> k = t::kef(b, t::EdgeId{0});
  CAD_REQUIRE(k.has_value());
  CAD_CHECK(k->face == t::FaceId{0});
  CAD_CHECK(t::at(b, s).first_face == t::FaceId{1});
  CAD_CHECK((face_list(b, s) == Ring{1, 2, 3, 4, 5}));
  CAD_CHECK(valid(b) && euler(b) == 2);
}

CAD_TEST(alone_cases) {
  // mvfs v0; spur v0-v1 (c1 out, c2 back); mef(c1, c1) closes an edge at v1: n1 in the old loop
  // (ring c1 n1 c2), n2 alone in a new face.
  t::Body b;
  b.tol = kTol;
  const t::MvfsResult m = t::mvfs(b, Point3{0, 0, 0});
  const t::MevResult s = *t::mev(b, m.loop, t::CoedgeId{}, Point3{1, 0, 0});
  const t::Body b0 = b;
  const t::MefResult r = *t::mef(b, m.loop, s.c1, s.c1);
  CAD_REQUIRE((ring(b, m.loop) == Ring{r.n1.index, s.c2.index, s.c1.index}));
  CAD_REQUIRE(valid(b));
  const t::Body b1 = b;
  {
    // p (n2) alone: n1 leaves the old ring, first moves to n1's successor.
    t::Body x = b;
    const std::optional<t::KefResult> k = t::kef(x, r.edge);
    CAD_REQUIRE(k.has_value());
    t::Body w = undone(b0, b1);
    w.loops[m.loop.index].first = s.c2;
    CAD_CHECK(dump(x) == dump(w));
    CAD_CHECK(valid(x));
  }
  {
    // Turned around: c = n2 is alone, p = n1 is in the old face, which dies (it heads the face
    // list). The new loop takes c1 and c2 and starts at n1's successor c2.
    t::Body x = b;
    flip(x, r.edge);
    CAD_REQUIRE(valid(x));
    const std::optional<t::KefResult> k = t::kef(x, r.edge);
    CAD_REQUIRE(k.has_value());
    CAD_CHECK(k->face == m.face && k->kept == r.face && k->loop == m.loop && k->kept_loop == r.loop);
    CAD_CHECK((ring(x, r.loop) == Ring{s.c2.index, s.c1.index}));
    CAD_CHECK(x.coedges[s.c1.index].loop == r.loop && x.coedges[s.c2.index].loop == r.loop);
    CAD_CHECK(t::at(x, t::at(x, r.face).shell).first_face == r.face);
    CAD_CHECK(!t::at(x, m.face).alive && !t::at(x, m.loop).alive);
    CAD_CHECK(valid(x));
  }
}

CAD_TEST(random_split_and_merge) {
  std::mt19937 g(8201);
  for (int trial = 0; trial < 20; ++trial) {
    const t::Body cube = topo_test::cube(kTol);
    t::Body b = cube;
    std::vector<t::EdgeId> made;
    for (int step = 0; step < 25; ++step) {
      std::vector<t::LoopId> loops;
      for (std::uint32_t i = 0; i < b.loops.size(); ++i)
        if (b.loops[i].alive && b.loops[i].first.valid()) loops.push_back(t::LoopId{i});
      const t::LoopId l = loops[g() % loops.size()];
      const Ring rg = ring(b, l);
      const t::CoedgeId a{rg[g() % rg.size()]}, z{rg[g() % rg.size()]};
      made.push_back(t::mef(b, l, a, z)->edge);
    }
    CAD_REQUIRE(valid(b));
    const t::Body b1 = b;
    // In reverse: each kef undoes its mef.
    for (std::size_t k = made.size(); k-- > 0;) {
      CAD_REQUIRE(t::kef(b, made[k]).has_value());
      CAD_CHECK(valid(b) && euler(b) == 2);
    }
    CAD_CHECK(back_to_but_first(b, cube));
    // In random order: a kef either succeeds (valid after) or fails because both sides of the edge
    // are now one face, leaving the body unchanged.
    b = b1;
    for (int attempt = 0; attempt < 200; ++attempt) {
      std::vector<t::EdgeId> live;
      for (const t::EdgeId e : made)
        if (t::at(b, e).alive) live.push_back(e);
      if (live.empty()) break;
      const t::EdgeId e = live[g() % live.size()];
      const t::CoedgeId c = t::at(b, e).coedge, p = t::at(b, c).partner;
      const bool same_face = t::at(b, t::at(b, c).loop).face == t::at(b, t::at(b, p).loop).face;
      const std::string before = dump(b);
      const std::optional<t::KefResult> k = t::kef(b, e);
      CAD_CHECK(k.has_value() == !same_face);
      if (k) {
        CAD_CHECK(valid(b) && euler(b) == 2);
      } else {
        CAD_CHECK(dump(b) == before);
      }
    }
  }
}

CAD_TEST(failures_change_nothing) {
  t::Body b = topo_test::cube(kTol);
  const std::string d = dump(b);
  CAD_CHECK(!t::kef(b, t::EdgeId{}).has_value());
  CAD_CHECK(!t::kef(b, t::EdgeId{12}).has_value());
  CAD_CHECK(dump(b) == d);
  // A spur: both coedges in one face.
  const t::MevResult s = *t::mev(b, t::at(b, t::CoedgeId{3}).loop, t::CoedgeId{3}, Point3{0.5, 0.5, 0.5});
  const std::string d2 = dump(b);
  CAD_CHECK(!t::kef(b, s.edge).has_value());
  CAD_CHECK(dump(b) == d2);
  // A dead edge.
  t::Body c = topo_test::cube(kTol);
  CAD_REQUIRE(t::kef(c, t::EdgeId{5}).has_value());
  const std::string d3 = dump(c);
  CAD_CHECK(!t::kef(c, t::EdgeId{5}).has_value());
  CAD_CHECK(dump(c) == d3);
  // The face that would die has two loops: kfmrh gives face 0 a second loop; edge 0, turned around,
  // has its partner coedge in face 0.
  t::Body h = topo_test::cube(kTol);
  CAD_REQUIRE(t::kfmrh(h, t::FaceId{0}, t::FaceId{1}).has_value());
  flip(h, t::EdgeId{0});
  CAD_REQUIRE(valid(h));
  const std::string d4 = dump(h);
  CAD_CHECK(!t::kef(h, t::EdgeId{0}).has_value());
  CAD_CHECK(dump(h) == d4);
  // The same edge not turned: the face that dies is a side face with one loop; face 0 keeps both
  // its loops and gains the side face's ring. kfmrh made the shell genus 1, so V - E + 2F - L = 0
  // before and after.
  t::Body h2 = topo_test::cube(kTol);
  CAD_REQUIRE(t::kfmrh(h2, t::FaceId{0}, t::FaceId{1}).has_value());
  CAD_REQUIRE(euler(h2) == 0);
  CAD_REQUIRE(t::kef(h2, t::EdgeId{0}).has_value());
  CAD_CHECK(valid(h2));
  CAD_CHECK(euler(h2) == 0);
}
