// euler_mef_test.cpp — acceptance tests for T-065: the Euler operator mef in cad/topo/euler.hpp.
//
// - from an isolated-vertex loop: every field of the result (two loops of one closed edge), the new
//   face copying the old face's surface and sense, the face list;
// - a triangle (mvfs, mev, mev, mef) and a tetrahedron (one more mev, two more mef): handles, ring
//   order of every loop, loop fields, the face list order, check_topology after every step;
// - a == z (a closed edge; the new loop is n2 alone), a.next == z and z.next == a (a two-coedge loop);
// - a long random build of mev and mef steps: valid after every step, counts by the table,
//   V - E + 2F - L = 2, every face listed once by the shell;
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


// The faces of a shell, in list order (at most 1000).
std::vector<std::uint32_t> faces(const t::Body& b, t::ShellId s) {
  std::vector<std::uint32_t> r;
  for (t::FaceId f = t::at(b, s).first_face; f.valid() && r.size() < 1000; f = t::at(b, f).next) r.push_back(f.index);
  return r;
}

// Every live face listed exactly once by its shell's list, and every face's loops naming that face
// (T6 in short, for this file's one-shell bodies).
bool listed_once(const t::Body& b) {
  std::vector<int> n(b.faces.size(), 0);
  for (const std::uint32_t f : faces(b, t::ShellId{0})) ++n[f];
  bool ok = true;
  for (std::size_t i = 0; i < b.faces.size(); ++i) {
    ok = ok && n[i] == (b.faces[i].alive ? 1 : 0);
    int loops = 0;
    for (t::LoopId l = b.faces[i].first_loop; l.valid() && loops < 1000; l = t::at(b, l).next, ++loops)
      ok = ok && t::at(b, l).face.index == i;
    ok = ok && loops == 1;
  }
  if (!ok) std::printf("  face list or loop owners wrong\n");
  return ok;
}

// A path 0 - 1 - 2 (one loop, one face): mvfs at 0, mev to 1 (c0 0->1, c1 1->0), mev to 2 after c0 (c2 1->2,
// c3 2->1); ring c0, c2, c3, c1.
t::Body path3() {
  t::Body b;
  b.tol = kTol;
  const t::MvfsResult m = t::mvfs(b, Point3{0, 0, 0});
  const t::MevResult a = *t::mev(b, m.loop, t::CoedgeId{}, Point3{1, 0, 0});
  t::mev(b, m.loop, a.c1, Point3{0, 1, 0});
  return b;
}

}  // namespace

CAD_TEST(from_isolated_vertex) {
  t::Body b;
  b.tol = kTol;
  const t::MvfsResult m = t::mvfs(b, Point3{1, 2, 3});
  t::at(b, m.face).surface = t::SurfaceRef{t::SurfaceKind::plane, 3};
  t::at(b, m.face).reversed = true;
  const std::optional<t::MefResult> r = t::mef(b, m.loop, t::CoedgeId{}, t::CoedgeId{});
  CAD_CHECK(r.has_value());
  if (!r) return;
  CAD_CHECK(r->edge.index == 0 && r->n1.index == 0 && r->n2.index == 1 && r->face.index == 1 && r->loop.index == 1);
  t::Body w;  // expected, built by hand
  w.tol = kTol;
  w.first_lump = t::LumpId{0};
  w.lumps.push_back(t::Lump{t::ShellId{0}, t::LumpId{}, true});
  w.shells.push_back(t::Shell{t::LumpId{0}, t::FaceId{0}, t::ShellId{}, true});
  w.faces.push_back(t::Face{t::SurfaceRef{t::SurfaceKind::plane, 3}, true, t::ShellId{0}, t::LoopId{0}, t::FaceId{1}, true});
  w.faces.push_back(t::Face{t::SurfaceRef{t::SurfaceKind::plane, 3}, true, t::ShellId{0}, t::LoopId{1}, t::FaceId{}, true});
  w.loops.push_back(t::Loop{t::FaceId{0}, t::CoedgeId{0}, t::VertexId{}, t::LoopId{}, true});
  w.loops.push_back(t::Loop{t::FaceId{1}, t::CoedgeId{1}, t::VertexId{}, t::LoopId{}, true});
  w.coedges.push_back(t::Coedge{t::EdgeId{0}, t::LoopId{0}, t::CoedgeId{0}, t::CoedgeId{0}, t::CoedgeId{1}, false, true});
  w.coedges.push_back(t::Coedge{t::EdgeId{0}, t::LoopId{1}, t::CoedgeId{1}, t::CoedgeId{1}, t::CoedgeId{0}, true, true});
  w.edges.push_back(t::Edge{t::CurveRef{}, 0.0, 0.0, t::VertexId{0}, t::VertexId{0}, t::CoedgeId{0}, kTol, true});
  w.vertices.push_back(t::Vertex{Point3{1, 2, 3}, kTol, true});
  CAD_CHECK(dump(b) == dump(w));
  CAD_CHECK(valid(b));
  CAD_CHECK(euler(b) == 2);
}

CAD_TEST(triangle_and_tetrahedron) {
  t::Body b = path3();
  const t::LoopId l0{0};
  CAD_CHECK(valid(b));
  // Edge 2 -> 0 after c2 (ends at 2) to c1 (ends at 0).
  const std::optional<t::MefResult> r = t::mef(b, l0, t::CoedgeId{2}, t::CoedgeId{1});
  CAD_CHECK(r.has_value());
  if (!r) return;
  CAD_CHECK(r->edge.index == 2 && r->n1.index == 4 && r->n2.index == 5 && r->face.index == 1 && r->loop.index == 1);
  CAD_CHECK(t::at(b, r->edge).v0.index == 2 && t::at(b, r->edge).v1.index == 0 && t::at(b, r->edge).coedge.index == 4);
  CAD_CHECK(t::at(b, r->edge).curve.kind == t::CurveKind::none && t::at(b, r->edge).curve.index == t::kInvalidIndex);
  CAD_CHECK_EXACT(t::at(b, r->edge).tol, kTol);
  CAD_CHECK((ring(b, l0) == Ring{4, 0, 2}));
  CAD_CHECK((ring(b, r->loop) == Ring{5, 3, 1}));
  CAD_CHECK(t::at(b, t::CoedgeId{3}).loop == r->loop && t::at(b, t::CoedgeId{1}).loop == r->loop);
  CAD_CHECK(t::at(b, t::CoedgeId{0}).loop == l0 && t::at(b, t::CoedgeId{2}).loop == l0);
  CAD_CHECK(t::at(b, r->n1).partner == r->n2 && t::at(b, r->n2).partner == r->n1);
  CAD_CHECK(!t::at(b, r->n1).reversed && t::at(b, r->n2).reversed);
  CAD_CHECK(t::at(b, r->loop).face == r->face && !t::at(b, r->loop).vertex.valid() && !t::at(b, r->loop).next.valid());
  CAD_CHECK((faces(b, t::ShellId{0}) == Ring{0, 1}));
  CAD_CHECK(valid(b) && listed_once(b));
  CAD_CHECK(euler(b) == 2);

  // A fourth vertex: spur 0 -> 3 after c4 (ends at 0). Loop 0: c4, c6, c7, c0, c2.
  const std::optional<t::MevResult> s = t::mev(b, l0, t::CoedgeId{4}, Point3{0, 0, 1});
  CAD_CHECK(s.has_value());
  CAD_CHECK((ring(b, l0) == Ring{4, 6, 7, 0, 2}));
  // Edge 3 -> 1: after c6 (ends at 3) to c0 (ends at 1). Old loop: c8, c2, c4, c6; new: c7, c0, c9.
  const std::optional<t::MefResult> u = t::mef(b, l0, t::CoedgeId{6}, t::CoedgeId{0});
  CAD_CHECK(u.has_value());
  if (!u) return;
  CAD_CHECK(u->edge.index == 4 && u->n1.index == 8 && u->n2.index == 9 && u->face.index == 2 && u->loop.index == 2);
  CAD_CHECK((ring(b, l0) == Ring{8, 2, 4, 6}));
  CAD_CHECK((ring(b, u->loop) == Ring{9, 7, 0}));
  CAD_CHECK((faces(b, t::ShellId{0}) == Ring{0, 2, 1}));
  CAD_CHECK(valid(b) && listed_once(b));
  // Edge 2 -> 3: after c2 (ends at 2) to c6 (ends at 3). Old loop: c10, c8, c2; new: c11, c4, c6.
  const std::optional<t::MefResult> x = t::mef(b, l0, t::CoedgeId{2}, t::CoedgeId{6});
  CAD_CHECK(x.has_value());
  if (!x) return;
  CAD_CHECK((ring(b, l0) == Ring{10, 8, 2}));
  CAD_CHECK((ring(b, x->loop) == Ring{11, 4, 6}));
  CAD_CHECK((faces(b, t::ShellId{0}) == Ring{0, 3, 2, 1}));
  CAD_CHECK(b.vertices.size() == 4 && b.edges.size() == 6 && b.faces.size() == 4 && b.loops.size() == 4);
  CAD_CHECK(valid(b) && listed_once(b));
  CAD_CHECK(euler(b) == 2);
  for (std::uint32_t i = 0; i < 12; ++i) CAD_CHECK(t::at(b, t::at(b, t::CoedgeId{i}).next).prev.index == i);
}

CAD_TEST(same_coedge_twice) {
  {
    // On the triangle's loop c4, c0, c2: a == z == c2 gives a closed edge at vertex 2; the old loop
    // gets c2, n1, c4, ... and the new loop is n2 alone.
    t::Body b = path3();
    t::mef(b, t::LoopId{0}, t::CoedgeId{2}, t::CoedgeId{1});
    const std::optional<t::MefResult> r = t::mef(b, t::LoopId{0}, t::CoedgeId{2}, t::CoedgeId{2});
    CAD_CHECK(r.has_value());
    if (!r) return;
    CAD_CHECK(r->n1.index == 6 && r->n2.index == 7);
    CAD_CHECK(t::at(b, r->edge).v0.index == 2 && t::at(b, r->edge).v1.index == 2);
    CAD_CHECK((ring(b, t::LoopId{0}) == Ring{6, 4, 0, 2}));
    CAD_CHECK((ring(b, r->loop) == Ring{7}));
    CAD_CHECK(t::at(b, r->n2).next == r->n2 && t::at(b, r->n2).prev == r->n2);
    CAD_CHECK(t::at(b, t::CoedgeId{4}).prev == r->n1 && t::at(b, t::CoedgeId{2}).next == r->n1);
    CAD_CHECK(valid(b) && listed_once(b));
    CAD_CHECK(euler(b) == 2);
  }
  {
    // A ring of one coedge (from an isolated vertex), then a == z == that coedge.
    t::Body b;
    b.tol = kTol;
    const t::MvfsResult m = t::mvfs(b, Point3{0, 0, 0});
    const t::MefResult r0 = *t::mef(b, m.loop, t::CoedgeId{}, t::CoedgeId{});
    const std::optional<t::MefResult> r = t::mef(b, m.loop, r0.n1, r0.n1);
    CAD_CHECK(r.has_value());
    if (!r) return;
    CAD_CHECK((ring(b, m.loop) == Ring{2, 0}));
    CAD_CHECK((ring(b, r->loop) == Ring{3}));
    CAD_CHECK((faces(b, t::ShellId{0}) == Ring{0, 2, 1}));
    CAD_CHECK(valid(b) && listed_once(b));
    CAD_CHECK(euler(b) == 2);
  }
}

CAD_TEST(neighbouring_coedges) {
  {
    // a.next == z: on loop c4, c0, c2, mef(c0, c2) runs 1 -> 2 beside c2. Old loop n1, c4, c0; the new
    // loop is the two-coedge ring c2, n2.
    t::Body b = path3();
    t::mef(b, t::LoopId{0}, t::CoedgeId{2}, t::CoedgeId{1});
    const std::optional<t::MefResult> r = t::mef(b, t::LoopId{0}, t::CoedgeId{0}, t::CoedgeId{2});
    CAD_CHECK(r.has_value());
    if (!r) return;
    CAD_CHECK((ring(b, t::LoopId{0}) == Ring{6, 4, 0}));
    CAD_CHECK((ring(b, r->loop) == Ring{7, 2}));
    CAD_CHECK(t::at(b, t::CoedgeId{2}).loop == r->loop);
    CAD_CHECK(valid(b) && listed_once(b));
  }
  {
    // z.next == a: mef(c2, c0) runs 2 -> 1. Old loop n1, c2; new loop n2, c4, c0.
    t::Body b = path3();
    t::mef(b, t::LoopId{0}, t::CoedgeId{2}, t::CoedgeId{1});
    const std::optional<t::MefResult> r = t::mef(b, t::LoopId{0}, t::CoedgeId{2}, t::CoedgeId{0});
    CAD_CHECK(r.has_value());
    if (!r) return;
    CAD_CHECK((ring(b, t::LoopId{0}) == Ring{6, 2}));
    CAD_CHECK((ring(b, r->loop) == Ring{7, 4, 0}));
    CAD_CHECK(t::at(b, t::CoedgeId{4}).loop == r->loop && t::at(b, t::CoedgeId{0}).loop == r->loop);
    CAD_CHECK(valid(b) && listed_once(b));
  }
}

CAD_TEST(long_build_stays_valid) {
  // 300 steps, each a mev or a mef on a loop and coedges chosen by a fixed rule: valid after every
  // step, counts by the table, V - E + 2F - L = 2, every face listed once.
  t::Body b;
  b.tol = kTol;
  t::mvfs(b, Point3{0, 0, 0});
  int bad = 0;
  int mefs = 0;
  std::uint64_t s = 65;
  auto next = [&s](std::size_t n) {
    s = s * 6364136223846793005ULL + 1442695040888963407ULL;
    return static_cast<std::uint32_t>((s >> 33) % n);
  };
  for (int k = 0; k < 300; ++k) {
    const t::LoopId l{next(b.loops.size())};
    const Ring rg = ring(b, l);
    const std::size_t v0 = b.vertices.size(), e0 = b.edges.size(), f0 = b.faces.size(), l0 = b.loops.size();
    const t::CoedgeId a = rg.empty() ? t::CoedgeId{} : t::CoedgeId{rg[next(rg.size())]};
    if (next(3) == 0 || rg.empty()) {
      const t::CoedgeId z = rg.empty() ? t::CoedgeId{} : t::CoedgeId{rg[next(rg.size())]};
      const bool ok = t::mef(b, l, a, z).has_value();
      ++mefs;
      bad += ok && b.vertices.size() == v0 && b.edges.size() == e0 + 1 && b.faces.size() == f0 + 1 && b.loops.size() == l0 + 1 ? 0 : 1;
    } else {
      const bool ok = t::mev(b, l, a, Point3{static_cast<double>(k), 0.0, 0.0}).has_value();
      bad += ok && b.vertices.size() == v0 + 1 && b.edges.size() == e0 + 1 && b.faces.size() == f0 ? 0 : 1;
    }
    bad += t::check_topology(b).empty() ? 0 : 1;
    bad += euler(b) == 2 ? 0 : 1;
    bad += listed_once(b) ? 0 : 1;
  }
  CAD_CHECK(bad == 0);
  CAD_CHECK(mefs > 60);
  // Every coedge is in exactly one ring, the one of the loop it names.
  std::vector<int> seen(b.coedges.size(), 0);
  for (std::uint32_t i = 0; i < b.loops.size(); ++i)
    for (const std::uint32_t c : ring(b, t::LoopId{i})) {
      ++seen[c];
      bad += b.coedges[c].loop.index == i ? 0 : 1;
    }
  for (const int n : seen) bad += n == 1 ? 0 : 1;
  CAD_CHECK(bad == 0);
}

CAD_TEST(preconditions) {
  t::Body base = path3();                                            // loop 0: c0, c2, c3, c1
  const t::MvfsResult m1 = t::mvfs(base, Point3{5, 0, 0});           // loop 1: isolated vertex 3
  const std::string before = dump(base);
  auto fails = [](t::Body b, t::LoopId l, t::CoedgeId a, t::CoedgeId z) {
    const std::string d0 = dump(b);
    const bool none = !t::mef(b, l, a, z).has_value();
    return none && dump(b) == d0;
  };
  const t::CoedgeId c0{0}, c2{2}, none{};
  CAD_CHECK(fails(base, t::LoopId{1000}, c0, c2));                   // loop out of range
  CAD_CHECK(fails(base, t::LoopId{}, none, none));                   // loop invalid
  {
    t::Body b = base;
    t::at(b, t::LoopId{0}).alive = false;                            // dead loop
    CAD_CHECK(fails(b, t::LoopId{0}, c0, c2));
  }
  {
    t::Body b = base;
    t::at(b, m1.loop).face = t::FaceId{1000};                        // loop's face out of range
    CAD_CHECK(fails(b, m1.loop, none, none));
  }
  CAD_CHECK(fails(base, t::LoopId{0}, none, none));                  // both invalid, not isolated
  {
    t::Body b = base;
    t::at(b, t::LoopId{0}).vertex = t::VertexId{0};                  // first set and a good vertex too:
    CAD_CHECK(fails(b, t::LoopId{0}, none, none));                   // still not an isolated-vertex loop
  }
  {
    t::Body b = base;
    t::at(b, m1.loop).vertex = t::VertexId{1000};                    // isolated, vertex out of range
    CAD_CHECK(fails(b, m1.loop, none, none));
  }
  CAD_CHECK(fails(base, t::LoopId{0}, c0, none));                    // exactly one valid
  CAD_CHECK(fails(base, t::LoopId{0}, none, c2));
  CAD_CHECK(fails(base, m1.loop, none, c2));
  {
    t::Body b = base;
    t::at(b, c0).loop = m1.loop;                                     // a coedge naming an isolated loop
    CAD_CHECK(fails(b, m1.loop, c0, c0));
  }
  CAD_CHECK(fails(base, t::LoopId{0}, t::CoedgeId{1000}, c2));       // a out of range
  CAD_CHECK(fails(base, t::LoopId{0}, c0, t::CoedgeId{1000}));       // z out of range
  {
    t::Body b = base;
    t::at(b, c0).alive = false;                                      // a dead
    CAD_CHECK(fails(b, t::LoopId{0}, c0, c2));
  }
  {
    t::Body b = base;
    t::at(b, c2).alive = false;                                      // z dead
    CAD_CHECK(fails(b, t::LoopId{0}, c0, c2));
  }
  {
    t::Body b = base;
    const t::MefResult r = *t::mef(b, t::LoopId{0}, c2, t::CoedgeId{1});  // c1, c3 now in loop 2
    CAD_CHECK(fails(b, t::LoopId{0}, t::CoedgeId{3}, c2));           // a in another loop
    CAD_CHECK(fails(b, t::LoopId{0}, c0, t::CoedgeId{1}));           // z in another loop
    CAD_CHECK(fails(b, r.loop, c0, t::CoedgeId{1}));
  }
  CAD_CHECK(dump(base) == before);
  // And calls that should succeed do.
  t::Body ok = base;
  CAD_CHECK(t::mef(ok, m1.loop, none, none).has_value());
  CAD_CHECK(t::mef(ok, t::LoopId{0}, c0, c2).has_value());
  CAD_CHECK(valid(ok));
}
