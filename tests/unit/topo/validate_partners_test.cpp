// validate_partners_test.cpp — acceptance tests for T-061: checks T4 (partner) and T5 (manifold) in
// cad/topo/validate.hpp, and check_topology running T1 to T5 in order.
//
// - valid bodies (tetrahedron, cube, empty, two one-coedge loops on a closed edge) give no defects;
// - planted defects give exactly the expected list, in order (check, then kind, then index);
// - dead coedges are not counted as uses; dead edges are not checked;
// - check_partners and check_manifold append.
//
// Tetrahedron (fixture, faces {0,2,1}, {0,1,3}, {0,3,2}, {1,2,3}): the coedges of each edge are
// e0: 0 (fwd), 8; e1: 1, 9; e2: 2, 3; e3: 4, 11; e4: 5, 6; e5: 7, 10. Loop 2 runs 6, 7, 8.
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
constexpr DefectCode C = DefectCode::chain;
constexpr DefectCode P = DefectCode::partner;
constexpr DefectCode M = DefectCode::manifold;
constexpr EntityKind ED = EntityKind::edge;
constexpr EntityKind CO = EntityKind::coedge;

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

// check_topology's defects from T5 and before: the later checks also object to many of the
// broken bodies here (a correct cascade), and their own tests pin that.
bool only(const t::Body& b, const Want& want) {
  std::vector<Defect> d;
  for (const Defect& x : t::check_topology(b))
    if (static_cast<int>(x.code) <= static_cast<int>(DefectCode::manifold)) d.push_back(x);
  return same(d, want);
}

t::Coedge& co(t::Body& b, std::uint32_t i) { return t::at(b, t::CoedgeId{i}); }

// Two faces, each with one loop of one coedge, on one closed edge at one vertex: valid for T1 to T5.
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
  CAD_CHECK(only(closed_edge_pair(), {}));
}

CAD_TEST(partner_is_self) {
  // 0.partner = 0: 0 is its own partner, and 8's partner (0) no longer points back.
  t::Body b = topo_test::tetrahedron(kTol);
  co(b, 0).partner = t::CoedgeId{0};
  CAD_CHECK(only(b, {{P, CO, 0}, {P, CO, 8}}));
}

CAD_TEST(partners_on_different_edges) {
  // 0 and 9 made partners: they are mutual but on edges 0 and 1; 8 and 1 still name them as
  // partners, which do not point back.
  t::Body b = topo_test::tetrahedron(kTol);
  co(b, 0).partner = t::CoedgeId{9};
  co(b, 9).partner = t::CoedgeId{0};
  CAD_CHECK(only(b, {{P, CO, 0}, {P, CO, 1}, {P, CO, 8}, {P, CO, 9}}));
}

CAD_TEST(partners_same_direction) {
  // 8 flipped to run the same way as 0. T3 sees the gaps around 8 (after 7, and after 8 itself)
  // first; T4 then reports both partners.
  t::Body b = topo_test::tetrahedron(kTol);
  co(b, 8).reversed = false;
  CAD_CHECK(only(b, {{C, CO, 7}, {C, CO, 8}, {P, CO, 0}, {P, CO, 8}}));
}

CAD_TEST(edge_coedge_of_another_edge) {
  // Edge 0's coedge is 1, a use of edge 1.
  t::Body b = topo_test::tetrahedron(kTol);
  t::at(b, t::EdgeId{0}).coedge = t::CoedgeId{1};
  CAD_CHECK(only(b, {{P, ED, 0}}));
  // Edges come before coedges within T4.
  co(b, 0).partner = t::CoedgeId{0};
  CAD_CHECK(only(b, {{P, ED, 0}, {P, CO, 0}, {P, CO, 8}}));
}

CAD_TEST(edge_used_three_times) {
  // A third face whose one loop is a third coedge on the closed edge, partnered with coedge 0
  // (which still partners 1): 2's partner does not point back, and the edge has three uses.
  t::Body b = closed_edge_pair();
  const t::FaceId f2 = t::add(b, t::Face{t::SurfaceRef{}, false, t::ShellId{0}, t::LoopId{2}, t::FaceId{}, true});
  t::at(b, t::FaceId{1}).next = f2;
  t::add(b, t::Loop{f2, t::CoedgeId{2}, t::VertexId{}, t::LoopId{}, true});
  t::add(b, t::Coedge{t::EdgeId{0}, t::LoopId{2}, t::CoedgeId{2}, t::CoedgeId{2}, t::CoedgeId{0}, true, true});
  CAD_CHECK(only(b, {{P, CO, 2}, {M, ED, 0}}));
}

CAD_TEST(edges_used_once) {
  // Coedge 1 moved onto a second closed edge at the same vertex: each edge now has one use, and the
  // partners 0 and 1 lie on different edges.
  t::Body b = closed_edge_pair();
  const t::EdgeId e1 =
      t::add(b, t::Edge{t::CurveRef{}, 0.0, 6.0, t::VertexId{0}, t::VertexId{0}, t::CoedgeId{1}, kTol, true});
  co(b, 1).edge = e1;
  CAD_CHECK(only(b, {{P, CO, 0}, {P, CO, 1}, {M, ED, 0}, {M, ED, 1}}));
}

CAD_TEST(dead_entities_skipped) {
  {
    // A dead third coedge on edge 0 is not a use, and is not checked.
    t::Body b = topo_test::tetrahedron(kTol);
    t::add(b, t::Coedge{t::EdgeId{0}, t::LoopId{0}, t::CoedgeId{1}, t::CoedgeId{2}, t::CoedgeId{5}, false, false});
    CAD_CHECK(only(b, {}));
  }
  {
    // A dead edge whose coedge belongs to another edge and which no live coedge uses: not checked.
    t::Body b = topo_test::tetrahedron(kTol);
    t::add(b, t::Edge{t::CurveRef{}, 0.0, 1.0, t::VertexId{0}, t::VertexId{1}, t::CoedgeId{4}, kTol, false});
    CAD_CHECK(only(b, {}));
  }
}

CAD_TEST(runs_only_after_t1) {
  t::Body b = topo_test::tetrahedron(kTol);
  co(b, 0).partner = t::CoedgeId{0};
  t::at(b, t::EdgeId{3}).v0 = t::VertexId{1000};
  CAD_CHECK(only(b, {{H, ED, 3}}));
}

CAD_TEST(appends) {
  t::Body b = topo_test::tetrahedron(kTol);
  co(b, 0).partner = t::CoedgeId{0};
  std::vector<Defect> out{Defect{DefectCode::euler, EntityKind::body, 7}};
  t::check_partners(b, out);
  CAD_CHECK(same(out, {{DefectCode::euler, EntityKind::body, 7}, {P, CO, 0}, {P, CO, 8}}));
  t::Body c = closed_edge_pair();
  co(c, 1).edge = t::add(c, t::Edge{t::CurveRef{}, 0.0, 6.0, t::VertexId{0}, t::VertexId{0}, t::CoedgeId{1}, kTol, true});
  t::check_manifold(c, out);
  CAD_CHECK(same(out, {{DefectCode::euler, EntityKind::body, 7}, {P, CO, 0}, {P, CO, 8}, {M, ED, 0}, {M, ED, 1}}));
}
