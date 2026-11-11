// validate_connected_test.cpp — acceptance tests for T-066: check T7 (connected) in
// cad/topo/validate.hpp, and check_topology running it after T1 to T6.
//
// - valid bodies (tetrahedron, cube, empty, a one-face shell with no loops, two lumps, a shell of two
//   faces sharing one closed edge) give no defects;
// - partners across shells: each coedge whose partner's face is in another shell, ascending, then
//   any shell left in pieces;
// - a shell joined only through another shell is not connected (crossing partners join nothing);
// - a shell of two pieces with no shared edge, with and without loops;
// - a connected shell whose union-find tree is two links deep at the end;
// - dead coedges, faces and shells are not checked;
// - after T6: a wrong owner field can leave a face joined to nothing (both reported);
// - check_connected appends.
//
// Fixtures (polyhedron_fixture.hpp): one lump 0, one shell 0; face i has loop i, whose coedges are
// appended in ring order, so the cube's face i (4 sides) holds coedges 4i to 4i + 3. Cube faces:
// 0 bottom, 1 top, 2 to 5 the sides.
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
constexpr DefectCode K = DefectCode::connected;
constexpr EntityKind CO = EntityKind::coedge;
constexpr EntityKind SH = EntityKind::shell;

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

// check_topology's defects from T7 and before: the later checks also object to many of the
// broken bodies here (a correct cascade), and their own tests pin that.
bool only(const t::Body& b, const Want& want) {
  std::vector<Defect> d;
  for (const Defect& x : t::check_topology(b))
    if (static_cast<int>(x.code) <= static_cast<int>(DefectCode::connected)) d.push_back(x);
  return same(d, want);
}

std::vector<Defect> direct(const t::Body& b) {
  std::vector<Defect> d;
  t::check_connected(b, d);
  return d;
}

// The live coedges whose loop's face, or whose partner's loop's face, is in `faces`, ascending, as
// connected defects. (Stated from the fixture, not from the shells, so it does not repeat the check.)
Want coedges_touching(const t::Body& b, const std::vector<std::uint32_t>& faces) {
  Want w;
  auto in = [&faces](std::uint32_t f) {
    for (const std::uint32_t x : faces)
      if (x == f) return true;
    return false;
  };
  for (std::uint32_t i = 0; i < b.coedges.size(); ++i) {
    const t::Coedge& c = b.coedges[i];
    const bool mine = in(t::at(b, c.loop).face.index);
    const bool theirs = in(t::at(b, t::at(b, c.partner).loop).face.index);
    if (mine != theirs) w.emplace_back(K, CO, i);
  }
  return w;
}

// Append to the end of shell s's face list two faces sharing one closed edge at a new vertex (a
// sphere cut by its equator, topologically). Returns the first new face; the second is the next
// index. The two coedges are the next two coedge indices: the first in the first face.
t::FaceId add_equator(t::Body& b, t::ShellId s) {
  const t::FaceId f0{static_cast<std::uint32_t>(b.faces.size())};
  const t::FaceId f1{f0.index + 1};
  const t::LoopId l0{static_cast<std::uint32_t>(b.loops.size())};
  const t::LoopId l1{l0.index + 1};
  const t::CoedgeId c0{static_cast<std::uint32_t>(b.coedges.size())};
  const t::CoedgeId c1{c0.index + 1};
  const t::VertexId v = t::add(b, t::Vertex{{0.0, 0.0, 0.0}, kTol, true});
  const t::EdgeId e = t::add(b, t::Edge{t::CurveRef{}, 0.0, 0.0, v, v, c0, kTol, true});
  t::add(b, t::Coedge{e, l0, c0, c0, c1, false, true});
  t::add(b, t::Coedge{e, l1, c1, c1, c0, true, true});
  t::add(b, t::Loop{f0, c0, t::VertexId{}, t::LoopId{}, true});
  t::add(b, t::Loop{f1, c1, t::VertexId{}, t::LoopId{}, true});
  t::add(b, t::Face{t::SurfaceRef{}, false, s, l0, f1, true});
  t::add(b, t::Face{t::SurfaceRef{}, false, s, l1, t::FaceId{}, true});
  if (!t::at(b, s).first_face.valid()) {
    t::at(b, s).first_face = f0;
  } else {
    t::FaceId f = t::at(b, s).first_face;
    while (t::at(b, f).next.valid()) f = t::at(b, f).next;
    t::at(b, f).next = f0;
  }
  return f0;
}

// A new lump with one empty shell, at the end of the body's lump list. Returns the shell.
t::ShellId add_lump(t::Body& b) {
  const t::LumpId u{static_cast<std::uint32_t>(b.lumps.size())};
  const t::ShellId s = t::add(b, t::Shell{u, t::FaceId{}, t::ShellId{}, true});
  t::add(b, t::Lump{s, t::LumpId{}, true});
  if (!b.first_lump.valid()) {
    b.first_lump = u;
  } else {
    t::LumpId x = b.first_lump;
    while (t::at(b, x).next.valid()) x = t::at(b, x).next;
    t::at(b, x).next = u;
  }
  return s;
}

// A sphere cut into 5 faces by 4 closed edges (each at its own vertex), one coedge per loop:
// coedge i is the one coedge of loop i, in face kFace[i], with partner kPartner[i]. Along the sphere
// the faces run 0 - 3 - 4 - 1 - 2 (caps 0 and 2), so the shell is connected. The coedge order makes
// union-find (as T-066 states it) leave face 2 two links below its root at the end: a check that
// reads parent[i] instead of find(i) would split the shell.
t::Body banded() {
  static constexpr std::uint32_t kFace[8] = {0, 1, 1, 2, 3, 3, 4, 4};
  static constexpr std::uint32_t kPartner[8] = {4, 3, 6, 1, 0, 7, 2, 5};
  t::Body b;
  const t::ShellId s = add_lump(b);
  for (std::uint32_t f = 0; f < 5; ++f)
    t::add(b, t::Face{t::SurfaceRef{}, false, s, t::LoopId{}, f + 1 < 5 ? t::FaceId{f + 1} : t::FaceId{}, true});
  t::at(b, s).first_face = t::FaceId{0};
  std::vector<t::EdgeId> edge_of(8);
  for (std::uint32_t i = 0; i < 8; ++i) {
    if (kPartner[i] < i) continue;
    const t::VertexId v = t::add(b, t::Vertex{{0.0, 0.0, static_cast<double>(i)}, kTol, true});
    edge_of[i] = edge_of[kPartner[i]] = t::add(b, t::Edge{t::CurveRef{}, 0.0, 0.0, v, v, t::CoedgeId{i}, kTol, true});
  }
  for (std::uint32_t i = 0; i < 8; ++i) {
    t::add(b, t::Coedge{edge_of[i], t::LoopId{i}, t::CoedgeId{i}, t::CoedgeId{i}, t::CoedgeId{kPartner[i]}, kPartner[i] < i, true});
    t::add(b, t::Loop{t::FaceId{kFace[i]}, t::CoedgeId{i}, t::VertexId{}, t::LoopId{}, true});
    t::Face& f = t::at(b, t::FaceId{kFace[i]});
    if (!f.first_loop.valid()) {
      f.first_loop = t::LoopId{i};
    } else {
      t::at(b, t::LoopId{i - 1}).next = t::LoopId{i};  // the face's loops are consecutive here
    }
  }
  return b;
}

// One lump, one shell, one face with no loops (a full sphere's topology).
t::Body sphere_like() {
  t::Body b;
  b.first_lump = t::add(b, t::Lump{t::ShellId{0}, t::LumpId{}, true});
  t::add(b, t::Shell{t::LumpId{0}, t::FaceId{0}, t::ShellId{}, true});
  t::add(b, t::Face{t::SurfaceRef{}, false, t::ShellId{0}, t::LoopId{}, t::FaceId{}, true});
  return b;
}

// The tetrahedron with face 3 moved into a second shell of the same lump.
t::Body two_shells() {
  t::Body b = topo_test::tetrahedron(kTol);
  const t::ShellId s1 = t::add(b, t::Shell{t::LumpId{0}, t::FaceId{3}, t::ShellId{}, true});
  t::at(b, t::ShellId{0}).next = s1;
  t::at(b, t::FaceId{2}).next = t::FaceId{};
  t::at(b, t::FaceId{3}).shell = s1;
  return b;
}

// The cube with its four sides moved into a second shell of the same lump: shell 0 keeps the bottom
// and the top, which share no edge — they meet only through the sides, in the other shell.
t::Body cube_split() {
  t::Body b = topo_test::cube(kTol);
  const t::ShellId s1 = t::add(b, t::Shell{t::LumpId{0}, t::FaceId{2}, t::ShellId{}, true});
  t::at(b, t::ShellId{0}).next = s1;
  t::at(b, t::FaceId{1}).next = t::FaceId{};
  for (std::uint32_t f = 2; f < 6; ++f) t::at(b, t::FaceId{f}).shell = s1;
  return b;
}

}  // namespace

CAD_TEST(valid_bodies) {
  CAD_CHECK(only(topo_test::tetrahedron(kTol), {}));
  CAD_CHECK(only(topo_test::cube(kTol), {}));
  CAD_CHECK(only(t::Body{}, {}));
  CAD_CHECK(only(sphere_like(), {}));
  {
    t::Body b;
    add_equator(b, add_lump(b));
    CAD_CHECK(only(b, {}));
    add_equator(b, add_lump(b));  // two lumps, each one connected shell
    CAD_CHECK(only(b, {}));
  }
}

CAD_TEST(deep_union_tree) {
  CAD_CHECK(only(banded(), {}));
  // Faces 1, 2 and 4 moved to a second lump: the edge between faces 3 and 4 (coedges 5 and 7) now
  // crosses shells, and each shell (0 - 3, and 4 - 1 - 2) is connected.
  t::Body b = banded();
  const t::ShellId s1 = add_lump(b);
  t::at(b, t::FaceId{3}).next = t::FaceId{};
  t::at(b, t::FaceId{0}).next = t::FaceId{3};
  t::at(b, s1).first_face = t::FaceId{1};
  t::at(b, t::FaceId{1}).next = t::FaceId{2};
  t::at(b, t::FaceId{2}).next = t::FaceId{4};
  t::at(b, t::FaceId{4}).next = t::FaceId{};
  for (const std::uint32_t f : {1u, 2u, 4u}) t::at(b, t::FaceId{f}).shell = s1;
  CAD_CHECK(only(b, {{K, CO, 5}, {K, CO, 7}}));
}

CAD_TEST(partners_across_shells) {
  {
    // Tetrahedron face 3 in its own shell: its 3 coedges and their 3 partners cross; both shells are
    // still connected (faces 0, 1, 2 share edges pairwise; face 3 is alone).
    const t::Body b = two_shells();
    const Want w = coedges_touching(b, {3});
    CAD_CHECK(w.size() == 6);
    CAD_CHECK(only(b, w));
  }
  {
    // Cube bottom and top in shell 0, sides in shell 1: the 8 coedges of the bottom and top and their
    // 8 partners cross, and shell 0 is in two pieces; shell 1 (a band of four sides) is connected.
    const t::Body b = cube_split();
    Want w = coedges_touching(b, {0, 1});
    CAD_CHECK(w.size() == 16);
    w.emplace_back(K, SH, 0);
    CAD_CHECK(only(b, w));
  }
}

CAD_TEST(pieces_in_one_shell) {
  {
    // Two equator pairs in one shell: no partner crosses, but the shell is two pieces.
    t::Body b;
    const t::ShellId s = add_lump(b);
    add_equator(b, s);
    add_equator(b, s);
    CAD_CHECK(only(b, {{K, SH, 0}}));
  }
  {
    // Two faces with no loops in one shell: nothing joins them.
    t::Body b = sphere_like();
    t::add(b, t::Face{t::SurfaceRef{}, false, t::ShellId{0}, t::LoopId{}, t::FaceId{}, true});
    t::at(b, t::FaceId{0}).next = t::FaceId{1};
    CAD_CHECK(only(b, {{K, SH, 0}}));
  }
  {
    // A face with no loops beside an equator pair, in the second of two shells.
    t::Body b;
    add_equator(b, add_lump(b));
    const t::ShellId s = add_lump(b);
    add_equator(b, s);
    t::add(b, t::Face{t::SurfaceRef{}, false, s, t::LoopId{}, t::FaceId{}, true});
    t::at(b, t::FaceId{3}).next = t::FaceId{4};
    CAD_CHECK(only(b, {{K, SH, 1}}));
  }
  {
    // A shell whose first face is not the one the others join: face 0 alone, faces 1 and 2 an
    // equator pair.
    t::Body b = sphere_like();
    add_equator(b, t::ShellId{0});
    CAD_CHECK(only(b, {{K, SH, 0}}));
  }
}

CAD_TEST(partners_swapped_between_lumps) {
  // Lump 0 has faces 0, 1 (coedges 0, 1); lump 1 faces 2, 3 (coedges 2, 3). Partners swapped across
  // the lumps (T4 objects too; called directly, T7 reports its own part): all four coedges cross, and
  // each shell is two pieces, since crossing partners join nothing.
  t::Body b;
  add_equator(b, add_lump(b));
  add_equator(b, add_lump(b));
  t::at(b, t::CoedgeId{0}).partner = t::CoedgeId{2};
  t::at(b, t::CoedgeId{2}).partner = t::CoedgeId{0};
  t::at(b, t::CoedgeId{1}).partner = t::CoedgeId{3};
  t::at(b, t::CoedgeId{3}).partner = t::CoedgeId{1};
  CAD_CHECK(same(direct(b), {{K, CO, 0}, {K, CO, 1}, {K, CO, 2}, {K, CO, 3}, {K, SH, 0}, {K, SH, 1}}));
}

CAD_TEST(dead_entities) {
  {
    // A dead coedge whose partner is in another lump's shell: not checked, and joins nothing.
    t::Body b;
    add_equator(b, add_lump(b));
    add_equator(b, add_lump(b));
    t::add(b, t::Coedge{t::EdgeId{0}, t::LoopId{0}, t::CoedgeId{0}, t::CoedgeId{0}, t::CoedgeId{2}, true, false});
    CAD_CHECK(only(b, {}));
  }
  {
    // A dead coedge that would join the two pieces of a shell: they stay two pieces.
    t::Body b;
    const t::ShellId s = add_lump(b);
    add_equator(b, s);
    add_equator(b, s);
    t::add(b, t::Coedge{t::EdgeId{0}, t::LoopId{0}, t::CoedgeId{0}, t::CoedgeId{0}, t::CoedgeId{2}, true, false});
    CAD_CHECK(only(b, {{K, SH, 0}}));
  }
  {
    // A dead face naming shell 0, beside a one-face shell: not counted.
    t::Body b = sphere_like();
    t::add(b, t::Face{t::SurfaceRef{}, false, t::ShellId{0}, t::LoopId{}, t::FaceId{}, false});
    CAD_CHECK(only(b, {}));
  }
  {
    // A dead shell is not reported, and its dead faces count for nothing.
    t::Body b = sphere_like();
    t::add(b, t::Shell{t::LumpId{0}, t::FaceId{1}, t::ShellId{}, false});
    t::add(b, t::Face{t::SurfaceRef{}, false, t::ShellId{1}, t::LoopId{}, t::FaceId{2}, false});
    t::add(b, t::Face{t::SurfaceRef{}, false, t::ShellId{1}, t::LoopId{}, t::FaceId{}, false});
    CAD_CHECK(only(b, {}));
  }
}

CAD_TEST(runs_after_owners) {
  // A T6 defect and a T7 defect at once: T6's comes first.
  t::Body b = two_shells();
  t::at(b, t::LoopId{0}).face = t::FaceId{1};  // loop 0 listed by face 0; T2 to T5 do not look at it
  const std::vector<Defect> d = t::check_topology(b);
  CAD_CHECK(!d.empty() && d[0].code == DefectCode::owner);
  bool any_connected = false;
  for (const Defect& x : d) any_connected = any_connected || x.code == K;
  CAD_CHECK(any_connected);
}

CAD_TEST(cascade_from_owner_field) {
  // Tetrahedron loop 2 naming face 1 (T6): no coedge's loop names face 2 any more, so face 2 is joined
  // to nothing and shell 0 is in two pieces (T7). Both are reported.
  t::Body b = topo_test::tetrahedron(kTol);
  t::at(b, t::LoopId{2}).face = t::FaceId{1};
  CAD_CHECK(only(b, {{DefectCode::owner, EntityKind::loop, 2}, {K, SH, 0}}));
}

CAD_TEST(runs_only_after_t1) {
  t::Body b = two_shells();
  t::at(b, t::FaceId{0}).shell = t::ShellId{1000};
  CAD_CHECK(only(b, {{H, EntityKind::face, 0}}));
}

CAD_TEST(appends) {
  t::Body b;
  const t::ShellId s = add_lump(b);
  add_equator(b, s);
  add_equator(b, s);
  std::vector<Defect> out{Defect{DefectCode::euler, EntityKind::body, 7}};
  t::check_connected(b, out);
  CAD_CHECK(same(out, {{DefectCode::euler, EntityKind::body, 7}, {K, SH, 0}}));
}
