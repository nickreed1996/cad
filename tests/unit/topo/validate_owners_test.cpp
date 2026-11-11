// validate_owners_test.cpp — acceptance tests for T-063: check T6 (owner) in cad/topo/validate.hpp,
// and check_topology running it after T1 to T5.
//
// - valid bodies (tetrahedron, cube, empty, a one-face shell with no loops, two lumps, two shells in
//   one lump) give no defects;
// - an owner field that disagrees with its list; an entity in no list, in two lists, or twice in one
//   (a cycling list); each gives exactly the expected defects, in order (loops, faces, shells, lumps);
// - dead owners' lists are not walked and dead entities are not checked;
// - check_owners appends.
//
// Tetrahedron (fixture): one lump 0, one shell 0 listing faces 0 -> 1 -> 2 -> 3; face i has the one
// loop i.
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
constexpr DefectCode O = DefectCode::owner;
constexpr EntityKind LO = EntityKind::loop;
constexpr EntityKind FA = EntityKind::face;
constexpr EntityKind SH = EntityKind::shell;
constexpr EntityKind LU = EntityKind::lump;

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

// check_topology's defects from T6 and before: the later checks also object to many of the
// broken bodies here (a correct cascade), and their own tests pin that.
bool only(const t::Body& b, const Want& want) {
  std::vector<Defect> d;
  for (const Defect& x : t::check_topology(b))
    if (static_cast<int>(x.code) <= static_cast<int>(DefectCode::owner)) d.push_back(x);
  return same(d, want);
}

// One lump, one shell, one face with no loops (a full sphere's topology).
t::Body sphere_like() {
  t::Body b;
  b.first_lump = t::add(b, t::Lump{t::ShellId{0}, t::LumpId{}, true});
  t::add(b, t::Shell{t::LumpId{0}, t::FaceId{0}, t::ShellId{}, true});
  t::add(b, t::Face{t::SurfaceRef{}, false, t::ShellId{0}, t::LoopId{}, t::FaceId{}, true});
  return b;
}

// The tetrahedron with face 3 moved into a second shell of the same lump (a void, topologically):
// valid for T6 (T7, later, will object: partners cross shells).
t::Body two_shells() {
  t::Body b = topo_test::tetrahedron(kTol);
  const t::ShellId s1 = t::add(b, t::Shell{t::LumpId{0}, t::FaceId{3}, t::ShellId{}, true});
  t::at(b, t::ShellId{0}).next = s1;
  t::at(b, t::FaceId{2}).next = t::FaceId{};
  t::at(b, t::FaceId{3}).shell = s1;
  return b;
}

// Two sphere-like lumps: lump list 0 -> 1.
t::Body two_lumps() {
  t::Body b = sphere_like();
  const t::LumpId u1 = t::add(b, t::Lump{t::ShellId{1}, t::LumpId{}, true});
  t::add(b, t::Shell{u1, t::FaceId{1}, t::ShellId{}, true});
  t::add(b, t::Face{t::SurfaceRef{}, false, t::ShellId{1}, t::LoopId{}, t::FaceId{}, true});
  t::at(b, t::LumpId{0}).next = u1;
  return b;
}

}  // namespace

CAD_TEST(valid_bodies) {
  CAD_CHECK(only(topo_test::tetrahedron(kTol), {}));
  CAD_CHECK(only(topo_test::cube(kTol), {}));
  CAD_CHECK(only(t::Body{}, {}));
  CAD_CHECK(only(sphere_like(), {}));
  CAD_CHECK(only(two_lumps(), {}));
  std::vector<Defect> d;
  t::check_owners(two_shells(), d);
  CAD_CHECK(same(d, {}));
}

CAD_TEST(owner_field_disagrees) {
  {
    t::Body b = topo_test::tetrahedron(kTol);
    t::at(b, t::LoopId{2}).face = t::FaceId{1};  // listed by face 2
    std::vector<Defect> d;  // directly: T7 (later) also finds face 2 joined to nothing
    t::check_owners(b, d);
    CAD_CHECK(same(d, {{O, LO, 2}}));
  }
  {
    t::Body b = two_shells();
    t::at(b, t::FaceId{3}).shell = t::ShellId{0};  // listed by shell 1
    std::vector<Defect> d;
    t::check_owners(b, d);
    CAD_CHECK(same(d, {{O, FA, 3}}));
  }
  {
    t::Body b = two_lumps();
    t::at(b, t::ShellId{1}).lump = t::LumpId{0};  // listed by lump 1
    CAD_CHECK(only(b, {{O, SH, 1}}));
  }
}

CAD_TEST(not_listed) {
  {
    // Face 3 cut from the shell's list.
    t::Body b = topo_test::tetrahedron(kTol);
    t::at(b, t::FaceId{2}).next = t::FaceId{};
    CAD_CHECK(only(b, {{O, FA, 3}}));
  }
  {
    // Lump 1 cut from the body's list.
    t::Body b = two_lumps();
    t::at(b, t::LumpId{0}).next = t::LumpId{};
    CAD_CHECK(only(b, {{O, LU, 1}}));
  }
  {
    // Lump 1's shell list starts at shell 0, which lump 0 lists too: shell 0 is listed twice (once by
    // a lump that is not its owner) and shell 1 by nobody.
    t::Body b = two_lumps();
    t::at(b, t::LumpId{1}).first_shell = t::ShellId{0};
    CAD_CHECK(only(b, {{O, SH, 0}, {O, SH, 1}}));
  }
}

CAD_TEST(listed_twice) {
  {
    // Face 1's loop list starts at loop 0 (face 0's): loop 0 is listed twice and by a face that is
    // not its own; loop 1 is listed by nobody.
    t::Body b = topo_test::tetrahedron(kTol);
    t::at(b, t::FaceId{1}).first_loop = t::LoopId{0};
    CAD_CHECK(only(b, {{O, LO, 0}, {O, LO, 1}}));
  }
  {
    // A cycling face list 0, 1, 2, 3, 1, ...: the walk stops after 5 visits, by which face 1 has been
    // listed twice.
    t::Body b = topo_test::tetrahedron(kTol);
    t::at(b, t::FaceId{3}).next = t::FaceId{1};
    CAD_CHECK(only(b, {{O, FA, 1}}));
  }
  {
    // A face whose list holds its own loop twice: loop 3's next is loop 3.
    t::Body b = topo_test::tetrahedron(kTol);
    t::at(b, t::LoopId{3}).next = t::LoopId{3};
    CAD_CHECK(only(b, {{O, LO, 3}}));
  }
  {
    // The lump list cycles back to itself.
    t::Body b = two_lumps();
    t::at(b, t::LumpId{1}).next = t::LumpId{0};
    CAD_CHECK(only(b, {{O, LU, 0}}));
  }
}

CAD_TEST(cycle_through_every_entity) {
  // A list that cycles through every entity of its kind is caught only by the (size + 1)th visit.
  {
    // One face with two isolated-vertex loops, listed 0 -> 1 -> 0 -> ...
    t::Body b = sphere_like();
    const t::VertexId v = t::add(b, t::Vertex{{0.0, 0.0, 0.0}, kTol, true});
    t::add(b, t::Loop{t::FaceId{0}, t::CoedgeId{}, v, t::LoopId{1}, true});
    t::add(b, t::Loop{t::FaceId{0}, t::CoedgeId{}, v, t::LoopId{0}, true});
    t::at(b, t::FaceId{0}).first_loop = t::LoopId{0};
    CAD_CHECK(only(b, {{O, LO, 0}}));
  }
  {
    // One lump with two shells, listed 0 -> 1 -> 0 -> ...
    t::Body b = sphere_like();
    t::add(b, t::Shell{t::LumpId{0}, t::FaceId{1}, t::ShellId{0}, true});
    t::add(b, t::Face{t::SurfaceRef{}, false, t::ShellId{1}, t::LoopId{}, t::FaceId{}, true});
    t::at(b, t::ShellId{0}).next = t::ShellId{1};
    CAD_CHECK(only(b, {{O, SH, 0}}));
  }
}

CAD_TEST(order_by_kind) {
  // A loop, a face, a shell and a lump defect at once come out loops, faces, shells, lumps.
  t::Body b = two_lumps();
  t::at(b, t::LumpId{0}).next = t::LumpId{};          // lump 1 not listed
  t::at(b, t::ShellId{1}).lump = t::LumpId{0};        // shell 1 owner field wrong
  t::at(b, t::FaceId{1}).shell = t::ShellId{0};       // face 1 owner field wrong
  const t::LoopId l = t::add(b, t::Loop{t::FaceId{0}, t::CoedgeId{}, t::VertexId{}, t::LoopId{}, true});
  (void)l;  // a live loop that no face lists (T1 objects to it: neither first nor vertex)
  std::vector<Defect> d;
  t::check_owners(b, d);
  CAD_CHECK(same(d, {{O, LO, 0}, {O, FA, 1}, {O, SH, 1}, {O, LU, 1}}));
}

CAD_TEST(dead_entities) {
  {
    // A dead face whose list starts at loop 0: not walked, so loop 0 is still listed once.
    t::Body b = topo_test::tetrahedron(kTol);
    t::add(b, t::Face{t::SurfaceRef{}, false, t::ShellId{0}, t::LoopId{0}, t::FaceId{}, false});
    CAD_CHECK(only(b, {}));
  }
  {
    // A dead loop listed by nobody: not checked.
    t::Body b = topo_test::tetrahedron(kTol);
    t::add(b, t::Loop{t::FaceId{0}, t::CoedgeId{}, t::VertexId{}, t::LoopId{}, false});
    CAD_CHECK(only(b, {}));
  }
  {
    // A dead lump and a dead shell outside every list: not checked.
    t::Body b = sphere_like();
    t::add(b, t::Lump{t::ShellId{0}, t::LumpId{}, false});
    t::add(b, t::Shell{t::LumpId{0}, t::FaceId{0}, t::ShellId{}, false});
    CAD_CHECK(only(b, {}));
  }
}

CAD_TEST(runs_only_after_t1) {
  t::Body b = topo_test::tetrahedron(kTol);
  t::at(b, t::LoopId{2}).face = t::FaceId{1};
  t::at(b, t::FaceId{0}).shell = t::ShellId{1000};
  CAD_CHECK(only(b, {{H, FA, 0}}));
}

CAD_TEST(appends) {
  t::Body b = topo_test::tetrahedron(kTol);
  t::at(b, t::LoopId{2}).face = t::FaceId{1};
  std::vector<Defect> out{Defect{DefectCode::euler, EntityKind::body, 7}};
  t::check_owners(b, out);
  CAD_CHECK(same(out, {{DefectCode::euler, EntityKind::body, 7}, {O, LO, 2}}));
}
