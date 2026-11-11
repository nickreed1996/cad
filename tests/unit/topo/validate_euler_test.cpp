// validate_euler_test.cpp — acceptance tests for T-068: check T8 (Euler) in cad/topo/validate.hpp,
// and check_topology running it after T1 to T7.
//
// - valid shells: tetrahedron, cube (2), a torus-shaped polyhedron (0), a sphere cut by one closed
//   edge (2), a tetrahedron built by Euler operators, a spur (a vertex used only as an edge's v1),
//   an empty body;
// - a stray isolated-vertex loop at a vertex already used (odd) is a defect; at a new vertex it is
//   not (V counts the vertices of isolated-vertex loops);
// - two pieces in one shell (4, above 2) is a defect; -2 (even, below 2) is not;
// - skipped shells: a face with no loops, a torus face (other curved faces are checked);
// - vertices are counted per shell: one shared by two shells counts in each;
// - dead entities are not counted; dead shells are not reported;
// - order (ascending shells, after T7) and appending.
#include "cad/topo/euler.hpp"
#include "cad/topo/validate.hpp"
#include "cad_test.hpp"
#include "polyhedron_fixture.hpp"

#include <cstdint>
#include <cstdio>
#include <string>
#include <tuple>
#include <vector>

namespace t = cad::topo;
using cad::math::Point3;
using t::Defect;
using t::DefectCode;
using t::EntityKind;
using Want = std::vector<std::tuple<DefectCode, EntityKind, std::uint32_t>>;

namespace {

const double kTol = 1e-9;
constexpr DefectCode EU = DefectCode::euler;
constexpr DefectCode K = DefectCode::connected;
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

bool only(const t::Body& b, const Want& want) { return same(t::check_topology(b), want); }

bool direct(const t::Body& b, const Want& want) {
  std::vector<Defect> d;
  t::check_euler(b, d);
  return same(d, want);
}

// A 4 x 4 grid of quads wrapped both ways: a torus-shaped polyhedron, V 16, E 32, F 16, L 16.
t::Body torus_grid() {
  const double c[4] = {1.0, 0.0, -1.0, 0.0};  // cos and sin of 0, 90, 180, 270 degrees
  const double s[4] = {0.0, 1.0, 0.0, -1.0};
  std::vector<Point3> pts;
  for (int i = 0; i < 4; ++i)
    for (int j = 0; j < 4; ++j) {
      const double rad = 3.0 + c[j];
      pts.push_back(Point3{rad * c[i], rad * s[i], s[j]});
    }
  std::vector<std::vector<int>> faces;
  for (int i = 0; i < 4; ++i)
    for (int j = 0; j < 4; ++j) {
      const int i1 = (i + 1) % 4, j1 = (j + 1) % 4;
      faces.push_back({i * 4 + j, i1 * 4 + j, i1 * 4 + j1, i * 4 + j1});
    }
  return topo_test::build_polyhedron(pts, faces, kTol);
}

// Append an isolated-vertex loop at vertex v to face f's loop list. Returns the loop.
t::LoopId add_vertex_loop(t::Body& b, t::FaceId f, t::VertexId v) {
  const t::LoopId l = t::add(b, t::Loop{f, t::CoedgeId{}, v, t::LoopId{}, true});
  t::LoopId x = t::at(b, f).first_loop;
  while (t::at(b, x).next.valid()) x = t::at(b, x).next;
  t::at(b, x).next = l;
  return l;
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

// Append to the end of shell s's face list two faces sharing one closed edge at vertex v (a new
// vertex when v is invalid): a sphere cut by its equator, topologically.
void add_equator(t::Body& b, t::ShellId s, t::VertexId v = t::VertexId{}) {
  const t::FaceId f0{static_cast<std::uint32_t>(b.faces.size())};
  const t::FaceId f1{f0.index + 1};
  const t::LoopId l0{static_cast<std::uint32_t>(b.loops.size())};
  const t::LoopId l1{l0.index + 1};
  const t::CoedgeId c0{static_cast<std::uint32_t>(b.coedges.size())};
  const t::CoedgeId c1{c0.index + 1};
  if (!v.valid()) v = t::add(b, t::Vertex{{0.0, 0.0, 0.0}, kTol, true});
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
}

// A tetrahedron by Euler operators: mvfs, mev, mev, mef, mev, mef, mef.
t::Body euler_tetrahedron() {
  t::Body b;
  b.tol = kTol;
  const t::LoopId l = t::mvfs(b, Point3{0, 0, 0}).loop;
  const t::MevResult a = *t::mev(b, l, t::CoedgeId{}, Point3{1, 0, 0});
  t::mev(b, l, a.c1, Point3{0, 1, 0});
  t::mef(b, l, t::CoedgeId{2}, t::CoedgeId{1});
  t::mev(b, l, t::CoedgeId{4}, Point3{0, 0, 1});
  t::mef(b, l, t::CoedgeId{6}, t::CoedgeId{0});
  t::mef(b, l, t::CoedgeId{2}, t::CoedgeId{6});
  return b;
}

}  // namespace

CAD_TEST(valid_shells) {
  CAD_CHECK(only(topo_test::tetrahedron(kTol), {}));
  CAD_CHECK(only(topo_test::cube(kTol), {}));
  CAD_CHECK(only(torus_grid(), {}));
  CAD_CHECK(only(t::Body{}, {}));
  {
    const t::Body b = euler_tetrahedron();
    CAD_CHECK(b.faces.size() == 4 && b.edges.size() == 6 && b.vertices.size() == 4);
    CAD_CHECK(only(b, {}));
  }
  {
    t::Body b;
    add_equator(b, add_lump(b));
    CAD_CHECK(only(b, {}));
  }
  {
    // A spur (mvfs, mev): V 2, E 1, F 1, L 1. Its new vertex is only ever an edge's v1.
    t::Body b;
    b.tol = kTol;
    const t::LoopId l = t::mvfs(b, Point3{0, 0, 0}).loop;
    t::mev(b, l, t::CoedgeId{}, Point3{1, 0, 0});
    CAD_CHECK(only(b, {}));
  }
}

CAD_TEST(stray_vertex_loop) {
  {
    // At vertex 0, already used by face 0's edges: L + 1 only, so the value is 1.
    t::Body b = topo_test::tetrahedron(kTol);
    add_vertex_loop(b, t::FaceId{0}, t::VertexId{0});
    CAD_CHECK(only(b, {{EU, SH, 0}}));
  }
  {
    // At a new vertex: V + 1 and L + 1, the value stays 2.
    t::Body b = topo_test::tetrahedron(kTol);
    const t::VertexId v = t::add(b, t::Vertex{{0.2, 0.2, 0.0}, kTol, true});
    add_vertex_loop(b, t::FaceId{0}, v);
    CAD_CHECK(only(b, {}));
  }
  {
    // On the torus grid (value 0): one stray loop gives -1 (odd), two give -2 (even, allowed).
    t::Body b = torus_grid();
    add_vertex_loop(b, t::FaceId{5}, t::VertexId{5});
    CAD_CHECK(only(b, {{EU, SH, 0}}));
    add_vertex_loop(b, t::FaceId{9}, t::VertexId{9});
    CAD_CHECK(only(b, {}));
  }
}

CAD_TEST(two_pieces_in_one_shell) {
  // Two equator pairs in one shell: 2 + 2 = 4 > 2. T7 objects first.
  t::Body b;
  const t::ShellId s = add_lump(b);
  add_equator(b, s);
  add_equator(b, s);
  CAD_CHECK(direct(b, {{EU, SH, 0}}));
  CAD_CHECK(only(b, {{K, SH, 0}, {EU, SH, 0}}));
}

CAD_TEST(skipped_shells) {
  {
    // A torus face: not checked, even with a stray loop.
    t::Body b = topo_test::tetrahedron(kTol);
    t::at(b, t::FaceId{2}).surface.kind = t::SurfaceKind::torus;
    add_vertex_loop(b, t::FaceId{0}, t::VertexId{0});
    CAD_CHECK(only(b, {}));
  }
  {
    // Other curved faces are checked: cylinder, cone, sphere.
    for (const t::SurfaceKind k : {t::SurfaceKind::cylinder, t::SurfaceKind::cone, t::SurfaceKind::sphere}) {
      t::Body b = topo_test::tetrahedron(kTol);
      t::at(b, t::FaceId{2}).surface.kind = k;
      add_vertex_loop(b, t::FaceId{0}, t::VertexId{0});
      CAD_CHECK(only(b, {{EU, SH, 0}}));
    }
  }
  {
    // A face with no loops: not checked (called directly; T7 objects to the loose face).
    t::Body b = topo_test::tetrahedron(kTol);
    add_vertex_loop(b, t::FaceId{0}, t::VertexId{0});
    t::add(b, t::Face{t::SurfaceRef{}, false, t::ShellId{0}, t::LoopId{}, t::FaceId{}, true});
    t::at(b, t::FaceId{3}).next = t::FaceId{4};
    CAD_CHECK(direct(b, {}));
  }
  {
    // A one-face shell with no loops (a full sphere) beside a bad shell: only the bad one.
    t::Body b;
    const t::ShellId s0 = add_lump(b);
    t::add(b, t::Face{t::SurfaceRef{}, false, s0, t::LoopId{}, t::FaceId{}, true});
    t::at(b, s0).first_face = t::FaceId{0};
    const t::ShellId s1 = add_lump(b);
    add_equator(b, s1);
    add_vertex_loop(b, t::FaceId{1}, t::VertexId{0});
    CAD_CHECK(only(b, {{EU, SH, 1}}));
  }
}

CAD_TEST(vertices_per_shell) {
  // Two lumps, each an equator pair on the same vertex 0: each shell counts it, value 2 each.
  t::Body b;
  add_equator(b, add_lump(b));
  add_equator(b, add_lump(b), t::VertexId{0});
  CAD_CHECK(b.vertices.size() == 1);
  CAD_CHECK(only(b, {}));
  // A vertex loop at vertex 0 in shell 1 repeats a vertex already counted there: value 1.
  add_vertex_loop(b, t::FaceId{2}, t::VertexId{0});
  CAD_CHECK(only(b, {{EU, SH, 1}}));
}

CAD_TEST(dead_entities) {
  {
    // Dead face, loop and edge naming shell 0's records: not counted.
    t::Body b = topo_test::tetrahedron(kTol);
    t::add(b, t::Face{t::SurfaceRef{}, false, t::ShellId{0}, t::LoopId{0}, t::FaceId{}, false});
    t::add(b, t::Loop{t::FaceId{0}, t::CoedgeId{}, t::VertexId{0}, t::LoopId{}, false});
    t::add(b, t::Edge{t::CurveRef{}, 0.0, 0.0, t::VertexId{0}, t::VertexId{1}, t::CoedgeId{0}, kTol, false});
    CAD_CHECK(only(b, {}));
  }
  {
    // A dead face with no loops, or with a torus surface, does not make its shell skipped.
    t::Body b = topo_test::tetrahedron(kTol);
    add_vertex_loop(b, t::FaceId{0}, t::VertexId{0});
    t::add(b, t::Face{t::SurfaceRef{}, false, t::ShellId{0}, t::LoopId{}, t::FaceId{}, false});
    t::add(b, t::Face{t::SurfaceRef{t::SurfaceKind::torus, 0}, false, t::ShellId{0}, t::LoopId{0}, t::FaceId{}, false});
    CAD_CHECK(only(b, {{EU, SH, 0}}));
  }
  {
    // A dead shell is not reported.
    t::Body b;
    add_equator(b, add_lump(b));
    t::add(b, t::Shell{t::LumpId{0}, t::FaceId{0}, t::ShellId{}, false});
    CAD_CHECK(direct(b, {}));
  }
}

CAD_TEST(order_and_appends) {
  t::Body b;
  for (int k = 0; k < 3; ++k) add_equator(b, add_lump(b));
  add_vertex_loop(b, t::FaceId{4}, t::VertexId{2});  // shell 2
  add_vertex_loop(b, t::FaceId{0}, t::VertexId{0});  // shell 0
  CAD_CHECK(only(b, {{EU, SH, 0}, {EU, SH, 2}}));
  std::vector<Defect> out{Defect{DefectCode::handle, EntityKind::body, 7}};
  t::check_euler(b, out);
  CAD_CHECK(same(out, {{DefectCode::handle, EntityKind::body, 7}, {EU, SH, 0}, {EU, SH, 2}}));
}
