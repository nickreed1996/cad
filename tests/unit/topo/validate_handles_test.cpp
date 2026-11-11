// validate_handles_test.cpp — acceptance tests for T-056: Defect and check T1 (check_handles) in
// cad/topo/validate.hpp.
//
// - valid bodies (tetrahedron, cube, empty body) give no defects;
// - each required field, broken by pointing out of range, at a dead entity, or at nothing, gives one
//   handle defect on that entity; optional fields may be invalid but not out of range or dead;
// - loop: exactly one of first and vertex;
// - one defect per entity however many fields are bad; dead entities are skipped;
// - the order: kind (vertex, edge, coedge, loop, face, shell, lump, body), then index;
// - check_handles appends to what is already in the vector.
#include "cad/topo/validate.hpp"
#include "cad_test.hpp"
#include "polyhedron_fixture.hpp"

#include <cstdint>
#include <cstdio>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

namespace t = cad::topo;
using t::Defect;
using t::DefectCode;
using t::EntityKind;

static_assert(std::is_same_v<std::underlying_type_t<DefectCode>, std::uint8_t>);
static_assert(std::is_same_v<std::underlying_type_t<EntityKind>, std::uint8_t>);
static_assert(static_cast<int>(DefectCode::handle) == 0 && static_cast<int>(DefectCode::euler) == 7);
static_assert(static_cast<int>(EntityKind::vertex) == 0 && static_cast<int>(EntityKind::body) == 7);
static_assert(static_cast<int>(DefectCode::ring) == 1 && static_cast<int>(DefectCode::chain) == 2);
static_assert(static_cast<int>(DefectCode::partner) == 3 && static_cast<int>(DefectCode::manifold) == 4);
static_assert(static_cast<int>(DefectCode::owner) == 5 && static_cast<int>(DefectCode::connected) == 6);
static_assert(static_cast<int>(EntityKind::coedge) == 2 && static_cast<int>(EntityKind::lump) == 6);

namespace {

const double kTol = 1e-9;

std::string show(const std::vector<Defect>& d) {
  std::string s;
  for (const Defect& x : d)
    s += "(" + std::to_string(static_cast<int>(x.code)) + "," + std::to_string(static_cast<int>(x.kind)) + "," +
         std::to_string(x.index) + ")";
  return s;
}

// check_handles gives exactly the defects listed, as handle defects, in this order. (check_handles,
// not check_topology: some bodies here pass T1 but break later checks, which check_topology also runs
// since T-060.)
bool only(const t::Body& b, std::vector<std::pair<EntityKind, std::uint32_t>> want) {
  std::vector<Defect> d;
  t::check_handles(b, d);
  bool ok = d.size() == want.size();
  for (std::size_t i = 0; ok && i < d.size(); ++i)
    ok = d[i].code == DefectCode::handle && d[i].kind == want[i].first && d[i].index == want[i].second;
  if (!ok) std::printf("  got %s\n", show(d).c_str());
  return ok;
}

const t::VertexId kFarV{1000};
const t::CoedgeId kFarC{1000};

}  // namespace

CAD_TEST(defect_defaults) {
  const Defect d{};
  CAD_CHECK(d.code == DefectCode::handle && d.kind == EntityKind::body && d.index == 0u);
}

CAD_TEST(valid_bodies) {
  CAD_CHECK(t::check_topology(topo_test::tetrahedron(kTol)).empty());
  CAD_CHECK(t::check_topology(topo_test::cube(kTol)).empty());
  CAD_CHECK(t::check_topology(t::Body{}).empty());  // empty body: no lumps
}

CAD_TEST(edge_fields) {
  {
    t::Body b = topo_test::cube(kTol);
    t::at(b, t::EdgeId{3}).v0 = kFarV;  // out of range
    CAD_CHECK(only(b, {{EntityKind::edge, 3}}));
  }
  {
    t::Body b = topo_test::cube(kTol);
    t::at(b, t::EdgeId{5}).v1 = t::VertexId{};  // required, invalid
    CAD_CHECK(only(b, {{EntityKind::edge, 5}}));
  }
  {
    t::Body b = topo_test::cube(kTol);
    t::at(b, t::EdgeId{0}).coedge = t::CoedgeId{};
    CAD_CHECK(only(b, {{EntityKind::edge, 0}}));
  }
  {
    // A dead vertex is not a good target. The vertex itself is dead, so it is not checked.
    t::Body b = topo_test::tetrahedron(kTol);
    t::at(b, t::VertexId{2}).alive = false;
    // Edges are numbered by first use (fixture): face {0,2,1} makes 0 (0-2), 1 (2-1), 2 (1-0); face
    // {0,1,3} makes 3 (1-3), 4 (3-0); face {0,3,2} makes 5 (3-2). Vertex 2 is on edges 0, 1 and 5.
    CAD_CHECK(only(b, {{EntityKind::edge, 0}, {EntityKind::edge, 1}, {EntityKind::edge, 5}}));
  }
}

CAD_TEST(coedge_fields) {
  const char* names[5] = {"edge", "loop", "next", "prev", "partner"};
  for (int f = 0; f < 5; ++f) {
    for (int how = 0; how < 3; ++how) {  // 0 invalid, 1 out of range, 2 dead target
      t::Body b = topo_test::tetrahedron(kTol);
      t::Coedge& c = t::at(b, t::CoedgeId{4});
      const std::uint32_t far = 1000;
      std::vector<std::pair<EntityKind, std::uint32_t>> want{{EntityKind::coedge, 4}};
      if (how == 2) {
        // Point the field at an appended dead record of the right kind.
        if (f == 0) { t::Edge e{}; e.alive = false; c.edge = t::add(b, e); }
        if (f == 1) { t::Loop l{}; l.alive = false; t::at(b, t::CoedgeId{4}).loop = t::add(b, l); }
        if (f >= 2) {
          t::Coedge d{}; d.alive = false;
          const t::CoedgeId h = t::add(b, d);
          t::Coedge& c2 = t::at(b, t::CoedgeId{4});
          (f == 2 ? c2.next : f == 3 ? c2.prev : c2.partner) = h;
        }
      } else {
        const std::uint32_t v = how == 0 ? t::kInvalidIndex : far;
        if (f == 0) c.edge = t::EdgeId{v};
        if (f == 1) c.loop = t::LoopId{v};
        if (f == 2) c.next = t::CoedgeId{v};
        if (f == 3) c.prev = t::CoedgeId{v};
        if (f == 4) c.partner = t::CoedgeId{v};
      }
      const bool ok = only(b, want);
      if (!ok) std::printf("  field %s, case %d\n", names[f], how);
      CAD_CHECK(ok);
    }
  }
}

CAD_TEST(loop_fields) {
  {
    t::Body b = topo_test::cube(kTol);
    t::at(b, t::LoopId{2}).face = t::FaceId{};
    CAD_CHECK(only(b, {{EntityKind::loop, 2}}));
  }
  {
    // Both first and vertex valid (and good): a defect.
    t::Body b = topo_test::cube(kTol);
    t::at(b, t::LoopId{1}).vertex = t::VertexId{0};
    CAD_CHECK(only(b, {{EntityKind::loop, 1}}));
  }
  {
    // Neither valid: a defect.
    t::Body b = topo_test::cube(kTol);
    t::at(b, t::LoopId{3}).first = t::CoedgeId{};
    CAD_CHECK(only(b, {{EntityKind::loop, 3}}));
  }
  {
    // An isolated-vertex loop (first invalid, vertex good) is fine for T1; a bad vertex is not.
    t::Body b = topo_test::cube(kTol);
    t::at(b, t::LoopId{3}).first = t::CoedgeId{};
    t::at(b, t::LoopId{3}).vertex = t::VertexId{6};
    CAD_CHECK(only(b, {}));
    t::at(b, t::LoopId{3}).vertex = kFarV;
    CAD_CHECK(only(b, {{EntityKind::loop, 3}}));
  }
  {
    t::Body b = topo_test::cube(kTol);
    t::at(b, t::LoopId{0}).first = kFarC;
    CAD_CHECK(only(b, {{EntityKind::loop, 0}}));
  }
  {
    // next is optional: a good next is fine, out of range is not.
    t::Body b = topo_test::cube(kTol);
    t::at(b, t::LoopId{0}).next = t::LoopId{4};
    CAD_CHECK(only(b, {}));
    t::at(b, t::LoopId{0}).next = t::LoopId{6};
    CAD_CHECK(only(b, {{EntityKind::loop, 0}}));
  }
}

CAD_TEST(face_shell_lump_body_fields) {
  {
    t::Body b = topo_test::cube(kTol);
    t::at(b, t::FaceId{4}).shell = t::ShellId{};
    CAD_CHECK(only(b, {{EntityKind::face, 4}}));
  }
  {
    // first_loop is optional (a full sphere has no loops) but must not be out of range.
    t::Body b = topo_test::cube(kTol);
    t::at(b, t::FaceId{4}).first_loop = t::LoopId{};
    CAD_CHECK(only(b, {}));
    t::at(b, t::FaceId{4}).first_loop = t::LoopId{77};
    CAD_CHECK(only(b, {{EntityKind::face, 4}}));
  }
  {
    // next: the last face's invalid next is fine; pointing at a dead face is not.
    t::Body b = topo_test::cube(kTol);
    t::Face dead{};
    dead.alive = false;
    const t::FaceId d = t::add(b, dead);
    t::at(b, t::FaceId{5}).next = d;
    CAD_CHECK(only(b, {{EntityKind::face, 5}}));
  }
  {
    t::Body b = topo_test::cube(kTol);
    t::at(b, t::ShellId{0}).first_face = t::FaceId{};
    CAD_CHECK(only(b, {{EntityKind::shell, 0}}));
  }
  {
    t::Body b = topo_test::cube(kTol);
    t::at(b, t::ShellId{0}).lump = t::LumpId{9};
    CAD_CHECK(only(b, {{EntityKind::shell, 0}}));
  }
  {
    t::Body b = topo_test::cube(kTol);
    t::at(b, t::ShellId{0}).next = t::ShellId{9};
    CAD_CHECK(only(b, {{EntityKind::shell, 0}}));
  }
  {
    t::Body b = topo_test::cube(kTol);
    t::at(b, t::LumpId{0}).first_shell = t::ShellId{};
    CAD_CHECK(only(b, {{EntityKind::lump, 0}}));
  }
  {
    t::Body b = topo_test::cube(kTol);
    t::at(b, t::LumpId{0}).next = t::LumpId{1};
    CAD_CHECK(only(b, {{EntityKind::lump, 0}}));
  }
  {
    t::Body b = topo_test::cube(kTol);
    b.first_lump = t::LumpId{1};
    CAD_CHECK(only(b, {{EntityKind::body, 0}}));
  }
  {
    // A dead first lump.
    t::Body b = topo_test::cube(kTol);
    t::Lump dead{};
    dead.alive = false;
    b.first_lump = t::add(b, dead);
    CAD_CHECK(only(b, {{EntityKind::body, 0}}));
  }
}

CAD_TEST(once_per_entity_dead_skipped_order) {
  t::Body b = topo_test::cube(kTol);
  // Coedge 7: three bad fields, one defect.
  t::at(b, t::CoedgeId{7}).next = kFarC;
  t::at(b, t::CoedgeId{7}).prev = t::CoedgeId{};
  t::at(b, t::CoedgeId{7}).edge = t::EdgeId{500};
  // A dead coedge full of garbage is skipped.
  t::Coedge junk{t::EdgeId{900}, t::LoopId{900}, kFarC, kFarC, kFarC, false, false};
  t::add(b, junk);
  // Defects on several kinds, planted out of order.
  b.first_lump = t::LumpId{40};
  t::at(b, t::LumpId{0}).first_shell = t::ShellId{};
  t::at(b, t::FaceId{2}).shell = t::ShellId{3};
  t::at(b, t::EdgeId{11}).v0 = kFarV;
  t::at(b, t::EdgeId{2}).v1 = kFarV;
  t::at(b, t::LoopId{5}).face = t::FaceId{6};
  t::at(b, t::CoedgeId{1}).partner = kFarC;
  t::at(b, t::ShellId{0}).lump = t::LumpId{2};
  CAD_CHECK(only(b, {{EntityKind::edge, 2},
                     {EntityKind::edge, 11},
                     {EntityKind::coedge, 1},
                     {EntityKind::coedge, 7},
                     {EntityKind::loop, 5},
                     {EntityKind::face, 2},
                     {EntityKind::shell, 0},
                     {EntityKind::lump, 0},
                     {EntityKind::body, 0}}));
  // check_handles appends.
  std::vector<Defect> out{Defect{DefectCode::euler, EntityKind::shell, 42}};
  t::check_handles(b, out);
  CAD_CHECK(out.size() == 10u);
  CAD_CHECK(out[0].code == DefectCode::euler && out[0].index == 42u);
  CAD_CHECK(out[1].kind == EntityKind::edge && out[1].index == 2u);
  CAD_CHECK(out[9].kind == EntityKind::body);
}

CAD_TEST(dead_entities_everywhere_are_skipped) {
  // Kill a whole face of the cube with its loop and coedges; T1 skips them. The neighbours'
  // partners now point at dead coedges, so those neighbours are reported.
  t::Body b = topo_test::cube(kTol);
  t::at(b, t::FaceId{0}).alive = false;
  t::at(b, t::LoopId{0}).alive = false;
  for (std::uint32_t i = 0; i < 4; ++i) t::at(b, t::CoedgeId{i}).alive = false;
  // Face 0 is first in the shell's list, so the shell's first_face is dead too.
  std::vector<std::pair<EntityKind, std::uint32_t>> want;
  for (std::uint32_t i = 4; i < 24; ++i) {
    const t::CoedgeId p = t::at(b, t::CoedgeId{i}).partner;
    if (p.index < 4) want.push_back({EntityKind::coedge, i});
  }
  CAD_CHECK(want.size() == 4u);
  // Edges 0..3 were created by face 0's coedges, so their .coedge is dead.
  std::vector<std::pair<EntityKind, std::uint32_t>> all{{EntityKind::edge, 0}, {EntityKind::edge, 1},
                                                        {EntityKind::edge, 2}, {EntityKind::edge, 3}};
  for (const auto& w : want) all.push_back(w);
  all.push_back({EntityKind::shell, 0});
  CAD_CHECK(only(b, all));
}
