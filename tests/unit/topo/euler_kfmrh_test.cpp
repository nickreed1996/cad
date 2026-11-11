// euler_kfmrh_test.cpp — acceptance tests for T-070: the Euler operator kfmrh in cad/topo/euler.hpp.
//
// - two faces sharing one closed edge: every field after kfmrh, against a copy edited by hand, with
//   the killed face last and first in its shell's face list;
// - three faces: the killed face in the middle of the list, the moved loop appended at the end of
//   the kept face's loops;
// - a cube with a square through hole (inner square, kemr, a prism swept down, kfmrh): valid, the
//   genus 1 value V - E + 2F - L = 0, the shell's face list without the killed face;
// - a long random build of mev, mef, semv, kemr and kfmrh steps: valid after every step and
//   V - E + 2F - L = 2 - 2G, G the number of kfmrh steps;
// - a failed precondition returns nullopt and leaves the body exactly as it was.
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

// The loops of a face in list order.
Ring loops_of(const t::Body& b, t::FaceId f) {
  Ring r;
  for (t::LoopId l = t::at(b, f).first_loop; l.valid() && r.size() < 1000; l = t::at(b, l).next) r.push_back(l.index);
  return r;
}

// The faces of a shell in list order.
Ring faces_of(const t::Body& b, t::ShellId s) {
  Ring r;
  for (t::FaceId f = t::at(b, s).first_face; f.valid() && r.size() < 1000; f = t::at(b, f).next) r.push_back(f.index);
  return r;
}

}  // namespace

CAD_TEST(two_faces_kill_last) {
  // mvfs, mef(L0): closed edge 0 at vertex 0; face 0 has loop 0 (c0), face 1 has loop 1 (c1); the
  // shell lists face 0 then face 1. kfmrh(F0, F1): face 1 dead, loop 1 moves to the end of face 0.
  t::Body b;
  b.tol = kTol;
  const t::MvfsResult m = t::mvfs(b, Point3{0, 0, 0});
  const t::MefResult f = *t::mef(b, m.loop, t::CoedgeId{}, t::CoedgeId{});
  CAD_REQUIRE((faces_of(b, m.shell) == Ring{0, 1}));
  t::Body w = b;
  w.faces[1].alive = false;
  w.faces[0].next = t::FaceId{};
  w.loops[1].face = t::FaceId{0};
  w.loops[0].next = t::LoopId{1};
  const std::optional<t::KfmrhResult> r = t::kfmrh(b, m.face, f.face);
  CAD_REQUIRE(r.has_value());
  CAD_CHECK(r->loop == f.loop);
  CAD_CHECK(dump(b) == dump(w));
  CAD_CHECK(valid(b));
  CAD_CHECK(euler(b) == 0);
}

CAD_TEST(two_faces_kill_first) {
  // As above, kfmrh(F1, F0): face 0 is the shell's first face, so the shell now starts at face 1;
  // face 0 keeps its `next` and `first_loop` (dead records are not cleared).
  t::Body b;
  b.tol = kTol;
  const t::MvfsResult m = t::mvfs(b, Point3{0, 0, 0});
  const t::MefResult f = *t::mef(b, m.loop, t::CoedgeId{}, t::CoedgeId{});
  t::Body w = b;
  w.faces[0].alive = false;
  w.shells[0].first_face = t::FaceId{1};
  w.loops[0].face = t::FaceId{1};
  w.loops[1].next = t::LoopId{0};
  const std::optional<t::KfmrhResult> r = t::kfmrh(b, f.face, m.face);
  CAD_REQUIRE(r.has_value());
  CAD_CHECK(r->loop == m.loop);
  CAD_CHECK(dump(b) == dump(w));
  CAD_CHECK((faces_of(b, m.shell) == Ring{1}));
  CAD_CHECK(valid(b));
  CAD_CHECK(euler(b) == 0);
}

CAD_TEST(three_faces_kill_middle_then_last) {
  // mvfs, mef(L0), mef(L1, c1, c1): faces 0, 1, 2 in the shell's list, one loop each. kfmrh(F0, F1)
  // kills the middle face: face 0's next becomes face 2, and face 0's loops are 0, 1. kfmrh(F0, F2)
  // then appends loop 2 at the end: 0, 1, 2. One face with three loops: V - E + 2F - L = -2.
  t::Body b;
  b.tol = kTol;
  const t::MvfsResult m = t::mvfs(b, Point3{0, 0, 0});
  const t::MefResult f1 = *t::mef(b, m.loop, t::CoedgeId{}, t::CoedgeId{});
  const t::MefResult f2 = *t::mef(b, f1.loop, f1.n2, f1.n2);
  CAD_REQUIRE((faces_of(b, m.shell) == Ring{0, 1, 2}));
  CAD_REQUIRE(valid(b));
  const std::optional<t::KfmrhResult> r1 = t::kfmrh(b, m.face, f1.face);
  CAD_REQUIRE(r1.has_value());
  CAD_CHECK(r1->loop == f1.loop);
  CAD_CHECK((faces_of(b, m.shell) == Ring{0, 2}));
  CAD_CHECK((loops_of(b, m.face) == Ring{0, 1}));
  CAD_CHECK(!t::at(b, f1.face).alive && t::at(b, f1.face).next == f2.face);
  CAD_CHECK(valid(b));
  CAD_CHECK(euler(b) == 0);
  const std::optional<t::KfmrhResult> r2 = t::kfmrh(b, m.face, f2.face);
  CAD_REQUIRE(r2.has_value());
  CAD_CHECK(r2->loop == f2.loop);
  CAD_CHECK((faces_of(b, m.shell) == Ring{0}));
  CAD_CHECK((loops_of(b, m.face) == Ring{0, 1, 2}));
  CAD_CHECK(t::at(b, f2.loop).face == m.face && t::at(b, f1.loop).face == m.face);
  CAD_CHECK(valid(b));
  CAD_CHECK(euler(b) == -2);
}

CAD_TEST(cube_with_square_through_hole) {
  // Cube face 1 is the top (z = 1), face 0 the bottom (z = 0). In the top: a bridge from the end of
  // its first coedge to w0, a path w0 -> w1 -> w2 -> w3, mef closing w0 -> w3 (the inner square
  // becomes a new face T), kemr of the bridge (the top gets a hole loop). Then T is swept down: a spur
  // from the end of each of T's four coedges to z = 0, and four mef steps joining the spur tips, each
  // splitting off a side wall; T is left as the prism's bottom square, one loop of four coedges.
  // kfmrh(bottom, T) makes T's loop a hole of the bottom face: genus 1.
  t::Body b = topo_test::cube(kTol);
  b.tol = kTol;
  const t::FaceId top{1}, bottom{0};
  const t::LoopId lt = t::at(b, top).first_loop;
  const t::CoedgeId a = t::at(b, lt).first;
  const t::MevResult br = *t::mev(b, lt, a, Point3{0.3, 0.3, 1});
  const t::MevResult s1 = *t::mev(b, lt, br.c1, Point3{0.7, 0.3, 1});
  const t::MevResult s2 = *t::mev(b, lt, s1.c1, Point3{0.7, 0.7, 1});
  const t::MevResult s3 = *t::mev(b, lt, s2.c1, Point3{0.3, 0.7, 1});
  const t::MefResult sq = *t::mef(b, lt, br.c1, s3.c1);
  CAD_REQUIRE(valid(b));
  CAD_REQUIRE(t::kemr(b, br.c1).has_value());
  CAD_REQUIRE(valid(b));
  const t::FaceId tf = sq.face;
  const t::LoopId tl = sq.loop;
  CAD_REQUIRE(ring(b, tl).size() == 4);
  // A spur down from the end of each coedge of T's ring.
  const Ring tr = ring(b, tl);
  std::vector<t::CoedgeId> down;
  for (std::uint32_t c : tr) {
    const Point3 p = t::at(b, t::end(b, t::CoedgeId{c})).point;
    down.push_back(t::mev(b, tl, t::CoedgeId{c}, Point3{p.x, p.y, 0})->c1);
  }
  CAD_REQUIRE(valid(b));
  // Join the tips: mef(tl, x, down[k]) with x the coedge ending at the previous tip; the part split
  // off is a side wall, T keeps the bottom.
  t::CoedgeId x = down[0];
  for (std::size_t k = 1; k <= 4; ++k) {
    const t::MefResult w = *t::mef(b, tl, x, down[k % 4]);
    CAD_REQUIRE(valid(b));
    x = w.n1;
  }
  CAD_REQUIRE(ring(b, tl).size() == 4);
  CAD_REQUIRE(t::at(b, tf).first_loop == tl && !t::at(b, tl).next.valid());
  CAD_REQUIRE(euler(b) == 2);
  const std::size_t nf = b.faces.size(), nl = b.loops.size(), ne = b.edges.size(), nc = b.coedges.size(),
                    nv = b.vertices.size();
  Ring live_faces;
  for (std::uint32_t i = 0; i < nf; ++i)
    if (b.faces[i].alive && i != tf.index) live_faces.push_back(i);
  const Ring bottom_loops = loops_of(b, bottom);
  const std::optional<t::KfmrhResult> r = t::kfmrh(b, bottom, tf);
  CAD_REQUIRE(r.has_value());
  CAD_CHECK(r->loop == tl);
  CAD_CHECK(b.faces.size() == nf && b.loops.size() == nl && b.edges.size() == ne && b.coedges.size() == nc &&
            b.vertices.size() == nv);
  CAD_CHECK(!t::at(b, tf).alive && t::at(b, tl).alive && t::at(b, tl).face == bottom);
  Ring expected_loops = bottom_loops;
  expected_loops.push_back(tl.index);
  CAD_CHECK(loops_of(b, bottom) == expected_loops);
  Ring listed = faces_of(b, t::at(b, bottom).shell);
  std::sort(listed.begin(), listed.end());
  CAD_CHECK(listed == live_faces);
  CAD_CHECK(ring(b, tl).size() == 4);
  CAD_CHECK(valid(b));
  CAD_CHECK(euler(b) == 0);
}

CAD_TEST(long_build_stays_valid) {
  // 400 steps of mev, mef, semv, kemr and kfmrh chosen by a fixed rule: valid after every step and
  // V - E + 2F - L = 2 - 2G, G the number of kfmrh steps so far.
  t::Body b;
  b.tol = kTol;
  t::mvfs(b, Point3{0, 0, 0});
  int bad = 0;
  int kfmrhs = 0;
  std::uint64_t s = 70;
  auto next = [&s](std::size_t n) {
    s = s * 6364136223846793005ULL + 1442695040888963407ULL;
    return static_cast<std::uint32_t>((s >> 33) % n);
  };
  for (int k = 0; k < 400; ++k) {
    const std::uint32_t op = next(5);
    const t::LoopId l{next(b.loops.size())};
    if (op == 4) {
      const t::FaceId keep{next(b.faces.size())}, kill{next(b.faces.size())};
      const std::size_t nf = b.faces.size(), nl = b.loops.size();
      const bool expect = t::at(b, keep).alive && t::at(b, kill).alive && keep != kill &&
                          t::at(b, t::at(b, kill).first_loop).next.valid() == false;
      const std::optional<t::KfmrhResult> r = t::kfmrh(b, keep, kill);
      bad += r.has_value() == expect ? 0 : 1;
      if (r) {
        ++kfmrhs;
        bad += b.faces.size() == nf && b.loops.size() == nl && !t::at(b, kill).alive ? 0 : 1;
      }
    } else if (!t::at(b, l).alive) {
      // None of these operators kills a loop, so every loop stays live.
      ++bad;
    } else {
      const Ring rg = ring(b, l);
      if (op == 3) {
        Ring same;
        for (std::uint32_t c : rg)
          if (t::at(b, t::at(b, t::CoedgeId{c}).partner).loop == l) same.push_back(c);
        if (!same.empty()) bad += t::kemr(b, t::CoedgeId{same[next(same.size())]}).has_value() ? 0 : 1;
      } else if (op == 2 && !b.edges.empty()) {
        const t::EdgeId e{next(b.edges.size())};
        bad += t::semv(b, e, Point3{static_cast<double>(k), 0.0, 0.0}).has_value() == t::at(b, e).alive ? 0 : 1;
      } else {
        const t::CoedgeId a = rg.empty() ? t::CoedgeId{} : t::CoedgeId{rg[next(rg.size())]};
        if (op == 0 || rg.empty()) {
          const t::CoedgeId z = rg.empty() ? t::CoedgeId{} : t::CoedgeId{rg[next(rg.size())]};
          bad += t::mef(b, l, a, z).has_value() ? 0 : 1;
        } else {
          bad += t::mev(b, l, a, Point3{static_cast<double>(k), 1.0, 0.0}).has_value() ? 0 : 1;
        }
      }
    }
    bad += t::check_topology(b).empty() ? 0 : 1;
    bad += euler(b) == 2 - 2 * kfmrhs ? 0 : 1;
  }
  CAD_CHECK(bad == 0);
  CAD_CHECK(kfmrhs > 15);
}

CAD_TEST(preconditions) {
  // Base: faces 0, 1, 2 in one shell (as in three_faces_kill_middle_then_last), face 3 with loop 3 in a
  // second shell from a second mvfs, and face 1 given a second loop by kemr after a mev spur.
  t::Body base;
  base.tol = kTol;
  const t::MvfsResult m = t::mvfs(base, Point3{0, 0, 0});
  const t::MefResult f1 = *t::mef(base, m.loop, t::CoedgeId{}, t::CoedgeId{});
  const t::MefResult f2 = *t::mef(base, f1.loop, f1.n2, f1.n2);
  const t::MvfsResult m2 = t::mvfs(base, Point3{5, 0, 0});
  const t::MevResult sp = *t::mev(base, f1.loop, f1.n2, Point3{0, 1, 0});
  CAD_REQUIRE(t::kemr(base, sp.c1).has_value());  // face 1 now has two loops
  CAD_REQUIRE(valid(base));
  const std::string before = dump(base);
  auto fails = [](t::Body b, t::FaceId keep, t::FaceId kill) {
    const std::string d0 = dump(b);
    const bool none = !t::kfmrh(b, keep, kill).has_value();
    return none && dump(b) == d0;
  };
  CAD_CHECK(fails(base, t::FaceId{1000}, f2.face));  // keep out of range
  CAD_CHECK(fails(base, t::FaceId{4}, f2.face));     // keep one past the end
  CAD_CHECK(fails(base, t::FaceId{}, f2.face));      // keep invalid
  CAD_CHECK(fails(base, m.face, t::FaceId{1000}));   // kill out of range
  CAD_CHECK(fails(base, m.face, t::FaceId{4}));
  CAD_CHECK(fails(base, m.face, t::FaceId{}));
  CAD_CHECK(fails(base, f2.face, f2.face));          // the same face
  CAD_CHECK(fails(base, m.face, m2.face));           // another shell
  CAD_CHECK(fails(base, m2.face, m.face));
  CAD_CHECK(fails(base, m.face, f1.face));           // kill has two loops
  {
    t::Body b = base;
    t::at(b, f2.face).alive = false;                 // kill dead
    CAD_CHECK(fails(b, m.face, f2.face));
    t::Body c = base;
    t::at(c, m.face).alive = false;                  // keep dead
    CAD_CHECK(fails(c, m.face, f2.face));
    t::Body d = base;
    t::at(d, f2.face).first_loop = t::LoopId{};      // kill has no loops
    CAD_CHECK(fails(d, m.face, f2.face));
  }
  CAD_CHECK(dump(base) == before);
  t::Body ok = base;
  CAD_CHECK(t::kfmrh(ok, f1.face, f2.face).has_value());  // keep may have several loops
  CAD_CHECK(valid(ok));
}
