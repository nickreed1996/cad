// euler_semv_test.cpp — acceptance tests for T-067: the Euler operator semv in cad/topo/euler.hpp.
//
// - a spur (mvfs, mev) split: every field of the result, the new coedges after the forward use and
//   before the reversed one, in one loop;
// - a closed edge (mvfs, mef) split: the two uses in two loops of one coedge each;
// - a tetrahedron edge split, with e.coedge the forward use and then the reversed one: e keeps its
//   curve and parameter range, the new edge has none, ring order in both faces;
// - a long random build of mev, mef and semv steps: valid after every step, counts by the table,
//   V - E + 2F - L = 2;
// - a failed precondition returns nullopt and leaves the body exactly as it was.
#include "cad/topo/euler.hpp"
#include "cad/topo/validate.hpp"
#include "cad_test.hpp"
#include "polyhedron_fixture.hpp"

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

}  // namespace

CAD_TEST(split_spur) {
  t::Body b;
  b.tol = kTol;
  const t::MvfsResult m = t::mvfs(b, Point3{0, 0, 0});
  const t::MevResult s = *t::mev(b, m.loop, t::CoedgeId{}, Point3{2, 0, 0});  // c0 0->1, c1 1->0
  const std::optional<t::SemvResult> r = t::semv(b, s.edge, Point3{1, 0.5, 0});
  CAD_CHECK(r.has_value());
  if (!r) return;
  CAD_CHECK(r->vertex.index == 2 && r->edge.index == 1 && r->n1.index == 2 && r->n2.index == 3);
  t::Body w;  // expected, built by hand: ring c0 (0->2), c2 (2->1), c3 (1->2), c1 (2->0)
  w.tol = kTol;
  w.first_lump = t::LumpId{0};
  w.lumps.push_back(t::Lump{t::ShellId{0}, t::LumpId{}, true});
  w.shells.push_back(t::Shell{t::LumpId{0}, t::FaceId{0}, t::ShellId{}, true});
  w.faces.push_back(t::Face{t::SurfaceRef{}, false, t::ShellId{0}, t::LoopId{0}, t::FaceId{}, true});
  w.loops.push_back(t::Loop{t::FaceId{0}, t::CoedgeId{0}, t::VertexId{}, t::LoopId{}, true});
  w.vertices.push_back(t::Vertex{Point3{0, 0, 0}, kTol, true});
  w.vertices.push_back(t::Vertex{Point3{2, 0, 0}, kTol, true});
  w.vertices.push_back(t::Vertex{Point3{1, 0.5, 0}, kTol, true});
  w.edges.push_back(t::Edge{t::CurveRef{}, 0.0, 0.0, t::VertexId{0}, t::VertexId{2}, t::CoedgeId{0}, kTol, true});
  w.edges.push_back(t::Edge{t::CurveRef{}, 0.0, 0.0, t::VertexId{2}, t::VertexId{1}, t::CoedgeId{2}, kTol, true});
  w.coedges.push_back(t::Coedge{t::EdgeId{0}, t::LoopId{0}, t::CoedgeId{2}, t::CoedgeId{1}, t::CoedgeId{1}, false, true});
  w.coedges.push_back(t::Coedge{t::EdgeId{0}, t::LoopId{0}, t::CoedgeId{0}, t::CoedgeId{3}, t::CoedgeId{0}, true, true});
  w.coedges.push_back(t::Coedge{t::EdgeId{1}, t::LoopId{0}, t::CoedgeId{3}, t::CoedgeId{0}, t::CoedgeId{3}, false, true});
  w.coedges.push_back(t::Coedge{t::EdgeId{1}, t::LoopId{0}, t::CoedgeId{1}, t::CoedgeId{2}, t::CoedgeId{2}, true, true});
  CAD_CHECK(dump(b) == dump(w));
  CAD_CHECK(valid(b));
  CAD_CHECK(euler(b) == 2);
}

CAD_TEST(split_closed_edge) {
  // mef from an isolated vertex: closed edge 0 at vertex 0, c0 alone in loop 0, c1 alone in loop 1.
  t::Body b;
  b.tol = kTol;
  const t::MvfsResult m = t::mvfs(b, Point3{0, 0, 0});
  const t::MefResult f = *t::mef(b, m.loop, t::CoedgeId{}, t::CoedgeId{});
  const std::optional<t::SemvResult> r = t::semv(b, f.edge, Point3{1, 0, 0});
  CAD_CHECK(r.has_value());
  if (!r) return;
  CAD_CHECK((ring(b, m.loop) == Ring{0, 2}));
  CAD_CHECK((ring(b, f.loop) == Ring{1, 3}));
  CAD_CHECK(t::at(b, t::CoedgeId{1}).prev.index == 3 && t::at(b, t::CoedgeId{3}).next.index == 1);
  CAD_CHECK(t::at(b, f.edge).v0.index == 0 && t::at(b, f.edge).v1.index == 1);
  CAD_CHECK(t::at(b, r->edge).v0.index == 1 && t::at(b, r->edge).v1.index == 0);
  CAD_CHECK(t::at(b, r->n1).loop == m.loop && t::at(b, r->n2).loop == f.loop);
  CAD_CHECK(!t::at(b, r->n1).reversed && t::at(b, r->n2).reversed);
  CAD_CHECK(valid(b));
  CAD_CHECK(euler(b) == 2);
}

CAD_TEST(split_tetrahedron_edge) {
  // Tetrahedron edge 0 runs 0 -> 2: its forward use is coedge 0 (face 0: 0 -> 2 -> 1), its reversed
  // use is in face 2 (0 -> 3 -> 2), running 2 -> 0.
  for (int rev = 0; rev < 2; ++rev) {
    t::Body b = topo_test::tetrahedron(kTol);
    b.tol = kTol;
    const t::CoedgeId fwd{0};
    const t::CoedgeId back = t::at(b, fwd).partner;
    if (rev == 1) t::at(b, t::EdgeId{0}).coedge = back;  // e.coedge the reversed use: n1 goes before it
    const t::Edge before = t::at(b, t::EdgeId{0});
    const t::LoopId lf = t::at(b, fwd).loop, lb = t::at(b, back).loop;
    const Ring rf = ring(b, lf);
    const std::optional<t::SemvResult> r = t::semv(b, t::EdgeId{0}, Point3{0, 0.5, 0});
    CAD_CHECK(r.has_value());
    if (!r) return;
    CAD_CHECK(r->vertex.index == 4 && r->edge.index == 6 && r->n1.index == 12 && r->n2.index == 13);
    const t::CoedgeId nf = rev == 0 ? r->n1 : r->n2;  // the new edge's forward use
    const t::CoedgeId nb = rev == 0 ? r->n2 : r->n1;
    CAD_CHECK(t::at(b, nf).loop == lf && !t::at(b, nf).reversed);
    CAD_CHECK(t::at(b, nb).loop == lb && t::at(b, nb).reversed);
    CAD_CHECK(t::at(b, r->edge).coedge == r->n1);
    // Forward face: ..., c0, nf, (old c0.next), ...; reversed face: ..., (old back.prev), nb, back, ...
    CAD_CHECK(t::at(b, fwd).next == nf && t::at(b, nf).next.index == rf[1]);
    CAD_CHECK(t::at(b, back).prev == nb);
    CAD_CHECK(ring(b, lf).size() == 4 && ring(b, lb).size() == 4);
    // e keeps its curve and parameters; the new edge has none.
    const t::Edge& e = t::at(b, t::EdgeId{0});
    CAD_CHECK(e.curve.kind == before.curve.kind && e.curve.index == before.curve.index);
    CAD_CHECK_EXACT(e.t0, before.t0);
    CAD_CHECK_EXACT(e.t1, before.t1);
    CAD_CHECK(e.v0 == before.v0 && e.v1 == r->vertex && e.coedge == before.coedge);
    const t::Edge& e2 = t::at(b, r->edge);
    CAD_CHECK(e2.curve.kind == t::CurveKind::none && e2.curve.index == t::kInvalidIndex);
    CAD_CHECK(e2.v0 == r->vertex && e2.v1 == before.v1);
    CAD_CHECK_EXACT(e2.tol, kTol);
    CAD_CHECK_EXACT(t::at(b, r->vertex).point.y, 0.5);
    CAD_CHECK(valid(b));
    CAD_CHECK(euler(b) == 2);
  }
}

CAD_TEST(long_build_stays_valid) {
  // 300 steps of mev, mef and semv on loops, coedges and edges chosen by a fixed rule: valid after
  // every step, counts by the table, V - E + 2F - L = 2.
  t::Body b;
  b.tol = kTol;
  t::mvfs(b, Point3{0, 0, 0});
  int bad = 0;
  int semvs = 0;
  std::uint64_t s = 67;
  auto next = [&s](std::size_t n) {
    s = s * 6364136223846793005ULL + 1442695040888963407ULL;
    return static_cast<std::uint32_t>((s >> 33) % n);
  };
  for (int k = 0; k < 300; ++k) {
    const std::size_t v0 = b.vertices.size(), e0 = b.edges.size(), f0 = b.faces.size(), l0 = b.loops.size(),
                      c0 = b.coedges.size();
    const std::uint32_t op = next(3);
    if (op == 2 && !b.edges.empty()) {
      ++semvs;
      const bool ok = t::semv(b, t::EdgeId{next(b.edges.size())}, Point3{static_cast<double>(k), 0.0, 0.0}).has_value();
      bad += ok && b.vertices.size() == v0 + 1 && b.edges.size() == e0 + 1 && b.coedges.size() == c0 + 2 &&
                     b.faces.size() == f0 && b.loops.size() == l0
                 ? 0
                 : 1;
    } else {
      const t::LoopId l{next(b.loops.size())};
      const Ring rg = ring(b, l);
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
  CAD_CHECK(semvs > 60);
  for (std::uint32_t i = 0; i < b.coedges.size(); ++i) CAD_CHECK(t::at(b, t::at(b, t::CoedgeId{i}).next).prev.index == i);
}

CAD_TEST(preconditions) {
  t::Body base;
  base.tol = kTol;
  const t::MvfsResult m = t::mvfs(base, Point3{0, 0, 0});
  const t::MevResult s = *t::mev(base, m.loop, t::CoedgeId{}, Point3{1, 0, 0});
  const std::string before = dump(base);
  auto fails = [](t::Body b, t::EdgeId e) {
    const std::string d0 = dump(b);
    const bool none = !t::semv(b, e, Point3{9, 9, 9}).has_value();
    return none && dump(b) == d0;
  };
  CAD_CHECK(fails(base, t::EdgeId{1000}));  // out of range
  CAD_CHECK(fails(base, t::EdgeId{1}));     // one past the end
  CAD_CHECK(fails(base, t::EdgeId{}));      // invalid
  {
    t::Body b = base;
    t::at(b, s.edge).alive = false;         // dead
    CAD_CHECK(fails(b, s.edge));
  }
  CAD_CHECK(dump(base) == before);
  t::Body ok = base;
  CAD_CHECK(t::semv(ok, s.edge, Point3{0.5, 0, 0}).has_value());
  CAD_CHECK(valid(ok));
}
