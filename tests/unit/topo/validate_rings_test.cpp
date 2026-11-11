// validate_rings_test.cpp — acceptance tests for T-060: checks T2 (ring) and T3 (chain) in
// cad/topo/validate.hpp.
//
// - valid bodies (tetrahedron, cube, empty, a body whose one loop holds every coedge, two one-coedge
//   loops on a closed edge, an isolated-vertex loop) give no defects;
// - planted defects give exactly the expected list, in order (check, then kind, then index);
// - check_topology runs T2 and T3 only when T1 found nothing; check_rings and check_chains append.
//
// Tetrahedron coedges (fixture, faces {0,2,1}, {0,1,3}, {0,3,2}, {1,2,3}): loop 0 = coedges 0 (0->2),
// 1 (2->1), 2 (1->0); loop 1 = 3 (0->1), 4 (1->3), 5 (3->0); loop 2 = 6 (0->3), 7 (3->2), 8 (2->0);
// loop 3 = 9 (1->2), 10 (2->3), 11 (3->1). Edge 5 runs 3->2 (coedge 7 forward, 10 reversed).
// Cube loop 0 (face {0,3,2,1}) = coedges 0 (0->3), 1 (3->2), 2 (2->1), 3 (1->0).
#include "cad/topo/validate.hpp"
#include "cad_test.hpp"
#include "polyhedron_fixture.hpp"

#include <cstdint>
#include <cstdio>
#include <string>
#include <tuple>
#include <vector>

namespace t = cad::topo;
using t::Defect;
using t::DefectCode;
using t::EntityKind;
using Want = std::vector<std::tuple<DefectCode, EntityKind, std::uint32_t>>;

namespace {

const double kTol = 1e-9;
constexpr DefectCode H = DefectCode::handle;
constexpr DefectCode R = DefectCode::ring;
constexpr DefectCode C = DefectCode::chain;
constexpr EntityKind CO = EntityKind::coedge;
constexpr EntityKind LO = EntityKind::loop;

std::string show(const std::vector<Defect>& d) {
  std::string s;
  for (const Defect& x : d)
    s += "(" + std::to_string(static_cast<int>(x.code)) + "," + std::to_string(static_cast<int>(x.kind)) + "," +
         std::to_string(x.index) + ")";
  return s;
}

bool same(const std::vector<Defect>& d, const Want& want) {
  bool ok = d.size() == want.size();
  for (std::size_t i = 0; ok && i < d.size(); ++i)
    ok = d[i].code == std::get<0>(want[i]) && d[i].kind == std::get<1>(want[i]) && d[i].index == std::get<2>(want[i]);
  if (!ok) std::printf("  got %s\n", show(d).c_str());
  return ok;
}

// T1, then (if T1 found nothing) T2 and T3 only: some bodies here (one_ring, whose coedges are their
// own partners) are valid up to T3 but not for the later checks that check_topology also runs.
std::vector<Defect> t1_to_t3(const t::Body& b) {
  std::vector<Defect> out;
  t::check_handles(b, out);
  if (out.empty()) {
    t::check_rings(b, out);
    t::check_chains(b, out);
  }
  return out;
}

bool only(const t::Body& b, const Want& want) { return same(t1_to_t3(b), want); }

t::Coedge& co(t::Body& b, std::uint32_t i) { return t::at(b, t::CoedgeId{i}); }

// One lump, shell and face; one loop whose ring is all n coedges; coedge k on edge k from vertex k to
// vertex k + 1 (mod n), forward. Partners point at the coedge itself: T1 only asks for a good handle
// (T4, later, will object). No geometry.
t::Body one_ring(std::uint32_t n) {
  t::Body b;
  const t::LumpId lu = t::add(b, t::Lump{t::ShellId{0}, t::LumpId{}, true});
  b.first_lump = lu;
  t::add(b, t::Shell{lu, t::FaceId{0}, t::ShellId{}, true});
  t::add(b, t::Face{t::SurfaceRef{}, false, t::ShellId{0}, t::LoopId{0}, t::FaceId{}, true});
  t::add(b, t::Loop{t::FaceId{0}, t::CoedgeId{0}, t::VertexId{}, t::LoopId{}, true});
  for (std::uint32_t k = 0; k < n; ++k) {
    t::add(b, t::Vertex{{static_cast<double>(k), 0.0, 0.0}, kTol, true});
    t::add(b, t::Edge{t::CurveRef{}, 0.0, 1.0, t::VertexId{k}, t::VertexId{(k + 1) % n}, t::CoedgeId{k}, kTol, true});
    t::add(b, t::Coedge{t::EdgeId{k}, t::LoopId{0}, t::CoedgeId{(k + 1) % n}, t::CoedgeId{(k + n - 1) % n},
                        t::CoedgeId{k}, false, true});
  }
  return b;
}

// Two faces, each with one loop of one coedge, on one closed edge at one vertex (v0 == v1): the shape
// of a cylinder's end cap against its side, without the rest.
t::Body closed_edge_pair() {
  t::Body b;
  const t::LumpId lu = t::add(b, t::Lump{t::ShellId{0}, t::LumpId{}, true});
  b.first_lump = lu;
  t::add(b, t::Shell{lu, t::FaceId{0}, t::ShellId{}, true});
  t::add(b, t::Face{t::SurfaceRef{}, false, t::ShellId{0}, t::LoopId{0}, t::FaceId{1}, true});
  t::add(b, t::Face{t::SurfaceRef{}, false, t::ShellId{0}, t::LoopId{1}, t::FaceId{}, true});
  t::add(b, t::Loop{t::FaceId{0}, t::CoedgeId{0}, t::VertexId{}, t::LoopId{}, true});
  t::add(b, t::Loop{t::FaceId{1}, t::CoedgeId{1}, t::VertexId{}, t::LoopId{}, true});
  t::add(b, t::Vertex{{1.0, 0.0, 0.0}, kTol, true});
  t::add(b, t::Edge{t::CurveRef{}, 0.0, 6.0, t::VertexId{0}, t::VertexId{0}, t::CoedgeId{0}, kTol, true});
  t::add(b, t::Coedge{t::EdgeId{0}, t::LoopId{0}, t::CoedgeId{0}, t::CoedgeId{0}, t::CoedgeId{1}, false, true});
  t::add(b, t::Coedge{t::EdgeId{0}, t::LoopId{1}, t::CoedgeId{1}, t::CoedgeId{1}, t::CoedgeId{0}, true, true});
  return b;
}

}  // namespace

CAD_TEST(valid_bodies) {
  CAD_CHECK(only(topo_test::tetrahedron(kTol), {}));
  CAD_CHECK(only(topo_test::cube(kTol), {}));
  CAD_CHECK(only(t::Body{}, {}));
  // Every coedge in one ring: the walk takes exactly N steps and must still close.
  CAD_CHECK(only(one_ring(3), {}));
  CAD_CHECK(only(one_ring(1), {}));
  CAD_CHECK(only(closed_edge_pair(), {}));
  // An isolated-vertex loop that no coedge claims.
  t::Body b = topo_test::tetrahedron(kTol);
  t::add(b, t::Loop{t::FaceId{0}, t::CoedgeId{}, t::VertexId{0}, t::LoopId{}, true});
  CAD_CHECK(only(b, {}));
}

CAD_TEST(next_skips_a_coedge) {
  // 0.next = 2 (skipping 1): 2.prev is 1, not 0; 1's prev (0) no longer points at it; the ring of
  // loop 0 closes after 2 steps, not 3; and 0 now ends at vertex 2 while 2 starts at vertex 1.
  t::Body b = topo_test::tetrahedron(kTol);
  co(b, 0).next = t::CoedgeId{2};
  CAD_CHECK(only(b, {{R, CO, 0}, {R, CO, 1}, {R, LO, 0}, {C, CO, 0}}));
  // check_topology runs T3 even though T2 found defects (partners and edges are untouched, so no
  // later check adds anything).
  CAD_CHECK(same(t::check_topology(b), {{R, CO, 0}, {R, CO, 1}, {R, LO, 0}, {C, CO, 0}}));
}

CAD_TEST(next_into_another_loop) {
  // 1.next = 4 (in loop 1): 1 fails next.prev and next.loop, 2 fails prev.next; loop 0's walk never
  // comes back to 0 (it circles loop 1) and stops at N. Vertex 1 joins 1 to 4, so no chain defect.
  t::Body b = topo_test::tetrahedron(kTol);
  co(b, 1).next = t::CoedgeId{4};
  CAD_CHECK(only(b, {{R, CO, 1}, {R, CO, 2}, {R, LO, 0}}));
}

CAD_TEST(coedge_in_wrong_loop) {
  // Coedge 7 says loop 1 but sits in loop 2's ring: 6 and 7 fail next.loop; loop 1 counts 4 coedges
  // but its ring has 3; loop 2's walk meets a coedge of another loop.
  t::Body b = topo_test::tetrahedron(kTol);
  co(b, 7).loop = t::LoopId{1};
  CAD_CHECK(only(b, {{R, CO, 6}, {R, CO, 7}, {R, LO, 1}, {R, LO, 2}}));
}

CAD_TEST(ring_does_not_return_to_first) {
  // 2.next = 1: the walk from 0 goes 0, 1, 2, 1, 2, ... and stops at N.
  t::Body b = topo_test::tetrahedron(kTol);
  co(b, 2).next = t::CoedgeId{1};
  CAD_CHECK(only(b, {{R, CO, 0}, {R, CO, 2}, {R, LO, 0}, {C, CO, 2}}));
}

CAD_TEST(whole_body_ring_does_not_close) {
  // One loop owns all 3 coedges and 2.next = 1: the walk 0, 1, 2 stops at N = 3 with every visited
  // coedge in the loop and 3 steps = the loop's count, so only the "back at first" test catches it.
  t::Body b = one_ring(3);
  co(b, 2).next = t::CoedgeId{1};
  CAD_CHECK(only(b, {{R, CO, 0}, {R, CO, 2}, {R, LO, 0}, {C, CO, 2}}));
}

CAD_TEST(first_in_another_ring) {
  // loop 0's first is coedge 3 (loop 1's ring). Every coedge is locally fine and the walk closes in
  // 3 steps, which equals loop 0's count, but the coedges it visits belong to loop 1.
  t::Body b = topo_test::tetrahedron(kTol);
  t::at(b, t::LoopId{0}).first = t::CoedgeId{3};
  CAD_CHECK(only(b, {{R, LO, 0}}));
}

CAD_TEST(ring_split_in_two) {
  // Cube loop 0 cut into two rings (0, 1) and (2, 3) with consistent next/prev: each coedge is
  // locally fine, but the walk from 0 closes after 2 of 4; the cuts leave gaps after 1 and 3.
  t::Body b = topo_test::cube(kTol);
  co(b, 1).next = t::CoedgeId{0};
  co(b, 0).prev = t::CoedgeId{1};
  co(b, 3).next = t::CoedgeId{2};
  co(b, 2).prev = t::CoedgeId{3};
  CAD_CHECK(only(b, {{R, LO, 0}, {C, CO, 1}, {C, CO, 3}}));
}

CAD_TEST(ring_reordered) {
  // Cube loop 0 relinked 0 -> 2 -> 1 -> 3 -> 0 with consistent prev: a closed ring of all four, so
  // T2 passes, but consecutive coedges no longer share vertices.
  t::Body b = topo_test::cube(kTol);
  co(b, 0).next = t::CoedgeId{2};
  co(b, 2).prev = t::CoedgeId{0};
  co(b, 2).next = t::CoedgeId{1};
  co(b, 1).prev = t::CoedgeId{2};
  co(b, 1).next = t::CoedgeId{3};
  co(b, 3).prev = t::CoedgeId{1};
  CAD_CHECK(only(b, {{C, CO, 0}, {C, CO, 1}, {C, CO, 2}}));
}

CAD_TEST(isolated_vertex_loop_claimed) {
  // A new isolated-vertex loop 4; coedge 11 (loop 3's ring) is told it belongs to loop 4. 10 and 11
  // fail next.loop; loop 3's ring meets a coedge of another loop and counts 2 of 3; loop 4 has no
  // ring but one coedge claims it.
  t::Body b = topo_test::tetrahedron(kTol);
  const t::LoopId l4 = t::add(b, t::Loop{t::FaceId{3}, t::CoedgeId{}, t::VertexId{1}, t::LoopId{}, true});
  co(b, 11).loop = l4;
  CAD_CHECK(only(b, {{R, CO, 10}, {R, CO, 11}, {R, LO, 3}, {R, LO, 4}}));
}

CAD_TEST(chain_breaks) {
  {
    // Coedge 0 flipped: it now runs 2 -> 0, so it no longer meets 1 (starts at 2) or follows 2
    // (ends at 0).
    t::Body b = topo_test::tetrahedron(kTol);
    co(b, 0).reversed = true;
    CAD_CHECK(only(b, {{C, CO, 0}, {C, CO, 2}}));
  }
  {
    // Edge 5 (3 -> 2) now ends at vertex 0: coedge 7 (forward) ends at 0 but 8 starts at 2; coedge 10
    // (reversed) starts at 0 but 9 ends at 2.
    t::Body b = topo_test::tetrahedron(kTol);
    t::at(b, t::EdgeId{5}).v1 = t::VertexId{0};
    CAD_CHECK(only(b, {{C, CO, 7}, {C, CO, 9}}));
  }
  {
    // A closed-edge coedge whose edge stops being closed.
    t::Body b = closed_edge_pair();
    t::add(b, t::Vertex{{2.0, 0.0, 0.0}, kTol, true});
    t::at(b, t::EdgeId{0}).v1 = t::VertexId{1};
    CAD_CHECK(only(b, {{C, CO, 0}, {C, CO, 1}}));
  }
}

CAD_TEST(dead_entities_skipped) {
  // A dead coedge claiming loop 0, with links into loop 0's ring: not checked, not counted.
  t::Body b = topo_test::tetrahedron(kTol);
  t::add(b, t::Coedge{t::EdgeId{0}, t::LoopId{0}, t::CoedgeId{1}, t::CoedgeId{2}, t::CoedgeId{0}, true, false});
  CAD_CHECK(only(b, {}));
  // A dead loop with a broken ring: not checked.
  t::Body c = topo_test::tetrahedron(kTol);
  t::add(c, t::Loop{t::FaceId{0}, t::CoedgeId{0}, t::VertexId{}, t::LoopId{}, false});
  CAD_CHECK(only(c, {}));
}

CAD_TEST(runs_only_after_t1) {
  // A handle defect hides the ring and chain defects that are also present.
  t::Body b = topo_test::tetrahedron(kTol);
  co(b, 0).next = t::CoedgeId{1000};
  co(b, 5).reversed = true;
  CAD_CHECK(same(t::check_topology(b), {{H, CO, 0}}));
}

CAD_TEST(appends) {
  t::Body b = topo_test::tetrahedron(kTol);
  co(b, 0).next = t::CoedgeId{2};
  std::vector<Defect> out{Defect{DefectCode::euler, EntityKind::body, 7}};
  t::check_rings(b, out);
  CAD_CHECK(same(out, {{DefectCode::euler, EntityKind::body, 7}, {R, CO, 0}, {R, CO, 1}, {R, LO, 0}}));
  t::check_chains(b, out);
  CAD_CHECK(same(out, {{DefectCode::euler, EntityKind::body, 7}, {R, CO, 0}, {R, CO, 1}, {R, LO, 0}, {C, CO, 0}}));
}
