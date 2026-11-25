// step_brep_test.cpp — acceptance tests for T-168: step_brep_faces and step_brep in
// cad/io/step_brep.hpp, the surfaces, loops, faces, shell and solid of a named body as STEP instances
// (docs/algorithms/step.md, "The entity subset").
//
// - a hand-built body (only the records these functions read): the faces section exactly, after the
//   instances step_brep_edges wrote — surfaces used by live faces (planes, then cylinders), each live
//   face's loops in chain order from first_loop (FACE_OUTER_BOUND for the first, FACE_BOUND after),
//   each loop's coedges from its first around its next chain, .F. for a reversed coedge, the face
//   name through step_string, .F. for a reversed face, the dead face and its plane skipped, then
//   CLOSED_SHELL and MANIFOLD_SOLID_BREP with the part name;
// - step_brep on a body phase 1 refuses: the check returned, nothing written;
// - a stock block with a round hole (ops::round_hole): one instance per live vertex, edge, coedge,
//   loop and face, one per live shell; every reference points to an earlier instance; the faces in
//   index order with their names and senses; the seam edge used once each way; the solid last.
#include "cad/io/step_brep.hpp"
#include "cad_test.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "cad/ops/recess_op.hpp"
#include "cad/ops/stock.hpp"

namespace io = cad::io;
namespace geom = cad::geom;
namespace ops = cad::ops;
namespace topo = cad::topo;
using cad::math::Point3;
using cad::math::Vec3;

namespace {

std::string ref(int n) { return "#" + std::to_string(n); }

topo::Coedge coedge(std::size_t edge, std::size_t next, bool reversed) {
  topo::Coedge c;
  c.edge = topo::make_handle<topo::EdgeTag>(edge);
  c.next = topo::make_handle<topo::CoedgeTag>(next);
  c.reversed = reversed;
  return c;
}

topo::Edge edge(topo::CurveKind kind, std::uint32_t curve, std::size_t v0, std::size_t v1) {
  topo::Edge e;
  e.curve = topo::CurveRef{kind, curve};
  e.v0 = topo::make_handle<topo::VertexTag>(v0);
  e.v1 = topo::make_handle<topo::VertexTag>(v1);
  return e;
}

// Face 0: a plane with an outer loop of three lines and an inner loop of one circle (coedge
// reversed); its loops are stored inner first, chained outer -> inner. Face 1: dead, on an unused
// plane. Face 2: a reversed cylinder whose loop is circle, seam, circle, seam reversed, starting at
// coedge 5.
topo::Body hand_body() {
  topo::Body b;
  for (const Point3 p : {Point3{0.0, 0.0, 0.0}, Point3{10.0, 0.0, 0.0}, Point3{0.0, 10.0, 0.0},
                         Point3{6.0, 5.0, 0.0}, Point3{6.0, 5.0, -3.0}}) {
    topo::Vertex v;
    v.point = p;
    b.vertices.push_back(v);
  }
  geom::Line l0;
  geom::Line l1;
  l1.origin = Point3{10.0, 0.0, 0.0};
  l1.dir = Vec3{-0.6, 0.8, 0.0};
  geom::Line l2;
  l2.origin = Point3{0.0, 10.0, 0.0};
  l2.dir = Vec3{0.0, -1.0, 0.0};
  geom::Line seam;
  seam.origin = Point3{6.0, 5.0, 0.0};
  seam.dir = Vec3{0.0, 0.0, -1.0};
  b.lines = {l0, l1, l2, seam};
  geom::Circle top;
  top.frame.origin = Point3{5.0, 5.0, 0.0};
  top.radius = 1.0;
  geom::Circle bottom = top;
  bottom.frame.origin = Point3{5.0, 5.0, -3.0};
  b.circles = {top, bottom};
  b.edges = {edge(topo::CurveKind::line, 0, 0, 1),   edge(topo::CurveKind::line, 1, 1, 2),
             edge(topo::CurveKind::line, 2, 2, 0),   edge(topo::CurveKind::circle, 0, 3, 3),
             edge(topo::CurveKind::line, 3, 3, 4),   edge(topo::CurveKind::circle, 1, 4, 4)};
  b.coedges = {coedge(0, 1, false), coedge(1, 2, false), coedge(2, 0, false), coedge(3, 3, true),
               coedge(3, 5, false), coedge(4, 6, false), coedge(5, 7, false), coedge(4, 4, true)};
  topo::Loop inner;
  inner.first = topo::make_handle<topo::CoedgeTag>(3);
  topo::Loop outer;
  outer.first = topo::make_handle<topo::CoedgeTag>(0);
  outer.next = topo::make_handle<topo::LoopTag>(0);
  topo::Loop wall;
  wall.first = topo::make_handle<topo::CoedgeTag>(5);
  b.loops = {inner, outer, wall};
  geom::Plane xy;
  geom::Plane unused;
  unused.origin = Point3{0.0, 0.0, 99.0};
  b.planes = {xy, unused};
  geom::Cylinder hole;
  hole.frame.origin = Point3{5.0, 5.0, 0.0};
  hole.radius = 1.0;
  b.cylinders = {hole};
  topo::Face f0;
  f0.surface = topo::SurfaceRef{topo::SurfaceKind::plane, 0};
  f0.first_loop = topo::make_handle<topo::LoopTag>(1);
  topo::Face f1;
  f1.surface = topo::SurfaceRef{topo::SurfaceKind::plane, 1};
  f1.alive = false;
  topo::Face f2;
  f2.surface = topo::SurfaceRef{topo::SurfaceKind::cylinder, 0};
  f2.reversed = true;
  f2.first_loop = topo::make_handle<topo::LoopTag>(2);
  b.faces = {f0, f1, f2};
  b.shells.resize(1);
  return b;
}

std::size_t count_prefix(const io::StepFile& f, std::string_view prefix) {
  std::size_t n = 0;
  for (const std::string& s : f.instances) {
    if (s.rfind(prefix, 0) == 0) ++n;
  }
  return n;
}

// Every "#n" in instance k (numbered from 1) has n < k.
bool references_point_back(const io::StepFile& f) {
  for (std::size_t k = 0; k < f.instances.size(); ++k) {
    const std::string& s = f.instances[k];
    for (std::size_t i = 0; i < s.size(); ++i) {
      if (s[i] != '#') continue;
      std::size_t n = 0;
      std::size_t j = i + 1;
      while (j < s.size() && s[j] >= '0' && s[j] <= '9') n = n * 10 + static_cast<std::size_t>(s[j++] - '0');
      if (j == i + 1 || n < 1 || n > k) return false;
    }
  }
  return true;
}

}  // namespace

CAD_TEST(faces_text) {
  const topo::Body b = hand_body();
  const std::vector<std::string> names = {"top", "dead", "o'ring.wall"};
  io::StepFile f;
  const io::StepBrepIds ids = io::step_brep_edges(f, b);
  const int n = static_cast<int>(f.instances.size());
  const int solid = io::step_brep_faces(f, b, ids, names, "it's");
  CAD_CHECK(solid == n + 28);
  CAD_CHECK(f.instances.size() == static_cast<std::size_t>(n + 28));
  const auto e = [&](std::size_t i) { return ref(ids.edges[i]); };
  const std::vector<std::string> expected = {
      "CARTESIAN_POINT('',(0.,0.,0.))",
      "DIRECTION('',(0.,0.,1.))",
      "DIRECTION('',(1.,0.,0.))",
      "AXIS2_PLACEMENT_3D(''," + ref(n + 1) + "," + ref(n + 2) + "," + ref(n + 3) + ")",
      "PLANE(''," + ref(n + 4) + ")",
      "CARTESIAN_POINT('',(5.,5.,0.))",
      "DIRECTION('',(0.,0.,1.))",
      "DIRECTION('',(1.,0.,0.))",
      "AXIS2_PLACEMENT_3D(''," + ref(n + 6) + "," + ref(n + 7) + "," + ref(n + 8) + ")",
      "CYLINDRICAL_SURFACE(''," + ref(n + 9) + ",1.)",
      "ORIENTED_EDGE('',*,*," + e(0) + ",.T.)",
      "ORIENTED_EDGE('',*,*," + e(1) + ",.T.)",
      "ORIENTED_EDGE('',*,*," + e(2) + ",.T.)",
      "EDGE_LOOP('',(" + ref(n + 11) + "," + ref(n + 12) + "," + ref(n + 13) + "))",
      "FACE_OUTER_BOUND(''," + ref(n + 14) + ",.T.)",
      "ORIENTED_EDGE('',*,*," + e(3) + ",.F.)",
      "EDGE_LOOP('',(" + ref(n + 16) + "))",
      "FACE_BOUND(''," + ref(n + 17) + ",.T.)",
      "ADVANCED_FACE('top',(" + ref(n + 15) + "," + ref(n + 18) + ")," + ref(n + 5) + ",.T.)",
      "ORIENTED_EDGE('',*,*," + e(4) + ",.T.)",
      "ORIENTED_EDGE('',*,*," + e(5) + ",.T.)",
      "ORIENTED_EDGE('',*,*," + e(4) + ",.F.)",
      "ORIENTED_EDGE('',*,*," + e(3) + ",.T.)",
      "EDGE_LOOP('',(" + ref(n + 20) + "," + ref(n + 21) + "," + ref(n + 22) + "," + ref(n + 23) + "))",
      "FACE_OUTER_BOUND(''," + ref(n + 24) + ",.T.)",
      "ADVANCED_FACE('o''ring.wall',(" + ref(n + 25) + ")," + ref(n + 10) + ",.F.)",
      "CLOSED_SHELL('',(" + ref(n + 19) + "," + ref(n + 26) + "))",
      "MANIFOLD_SOLID_BREP('it''s'," + ref(n + 27) + ")",
  };
  for (std::size_t i = 0; i < expected.size(); ++i) {
    const std::size_t k = static_cast<std::size_t>(n) + i;
    CAD_CHECK(k < f.instances.size() && f.instances[k] == expected[i]);
  }
  CAD_CHECK(references_point_back(f));
}

CAD_TEST(step_brep_whole) {
  const topo::Body b = hand_body();
  const std::vector<std::string> names = {"top", "dead", "o'ring.wall"};
  io::StepFile edges_only;
  io::step_brep_edges(edges_only, b);
  io::StepFile f;
  io::step_add(f, "DUMMY()");
  const io::StepBrep r = io::step_brep(f, b, names, "part");
  CAD_CHECK(r.check.error == io::StepBrepError::none);
  CAD_CHECK(r.solid == static_cast<int>(f.instances.size()));
  CAD_CHECK(f.instances.size() == 1 + edges_only.instances.size() + 28);
  CAD_CHECK(f.instances[1] == edges_only.instances[0]);
  CAD_CHECK(f.instances.back().rfind("MANIFOLD_SOLID_BREP('part',#", 0) == 0);
  CAD_CHECK(references_point_back(f));
}

CAD_TEST(step_brep_refused) {
  topo::Body b = hand_body();
  b.faces[2].surface.kind = topo::SurfaceKind::sphere;
  const std::vector<std::string> names = {"top", "dead", "o'ring.wall"};
  io::StepFile f;
  io::step_add(f, "DUMMY()");
  const io::StepBrep r = io::step_brep(f, b, names, "part");
  CAD_CHECK(r.check.error == io::StepBrepError::surface);
  CAD_CHECK(r.check.index == 2);
  CAD_CHECK(r.solid == 0);
  CAD_CHECK(f.instances.size() == 1);
}

CAD_TEST(stock_with_round_hole) {
  const double tol = 1e-6;
  const ops::StockBuild s = ops::make_stock({40.0, 30.0, 20.0}, tol);
  CAD_CHECK(s.error == ops::StockError::none);
  const ops::RecessOpResult h = ops::round_hole(s.body, Vec3{0.0, 0.0, 1.0}, {20.0, 15.0}, 3.0, 8.0, tol);
  CAD_CHECK(h.error == ops::RecessOpError::none);
  if (h.error != ops::RecessOpError::none) return;
  const topo::Body& b = h.body;
  std::vector<std::string> names;
  for (std::size_t i = 0; i < b.faces.size(); ++i) names.push_back("f" + std::to_string(i));
  io::StepFile f;
  const io::StepBrep r = io::step_brep(f, b, names, "block");
  CAD_CHECK(r.check.error == io::StepBrepError::none);
  CAD_CHECK(r.solid == static_cast<int>(f.instances.size()));
  std::size_t faces = 0, reversed = 0, loops = 0, coedges = 0, edges = 0, vertices = 0;
  for (const topo::Face& x : b.faces) {
    if (!x.alive) continue;
    ++faces;
    if (x.reversed) ++reversed;
  }
  for (const topo::Loop& x : b.loops) loops += x.alive ? 1 : 0;
  for (const topo::Coedge& x : b.coedges) coedges += x.alive ? 1 : 0;
  for (const topo::Edge& x : b.edges) edges += x.alive ? 1 : 0;
  for (const topo::Vertex& x : b.vertices) vertices += x.alive ? 1 : 0;
  CAD_CHECK(count_prefix(f, "ADVANCED_FACE(") == faces);
  CAD_CHECK(count_prefix(f, "EDGE_LOOP(") == loops);
  CAD_CHECK(count_prefix(f, "ORIENTED_EDGE(") == coedges);
  CAD_CHECK(count_prefix(f, "EDGE_CURVE(") == edges);
  CAD_CHECK(count_prefix(f, "VERTEX_POINT(") == vertices);
  CAD_CHECK(count_prefix(f, "FACE_OUTER_BOUND(") == faces);
  CAD_CHECK(count_prefix(f, "FACE_OUTER_BOUND(") + count_prefix(f, "FACE_BOUND(") == loops);
  CAD_CHECK(count_prefix(f, "CYLINDRICAL_SURFACE(") >= 1);
  CAD_CHECK(count_prefix(f, "CLOSED_SHELL(") == 1);
  CAD_CHECK(count_prefix(f, "MANIFOLD_SOLID_BREP(") == 1);
  CAD_CHECK(f.instances.back().rfind("MANIFOLD_SOLID_BREP('block',#", 0) == 0);
  CAD_CHECK(references_point_back(f));
  // The faces in index order, with their names and senses.
  std::size_t next_face = 0;
  std::size_t written_reversed = 0;
  for (const std::string& line : f.instances) {
    if (line.rfind("ADVANCED_FACE(", 0) != 0) continue;
    while (next_face < b.faces.size() && !b.faces[next_face].alive) ++next_face;
    CAD_CHECK(next_face < b.faces.size());
    if (next_face >= b.faces.size()) break;
    CAD_CHECK(line.rfind("ADVANCED_FACE('f" + std::to_string(next_face) + "',(", 0) == 0);
    const bool rev = line.size() > 5 && line.compare(line.size() - 5, 5, ",.F.)") == 0;
    CAD_CHECK(rev == b.faces[next_face].reversed);
    if (rev) ++written_reversed;
    ++next_face;
  }
  CAD_CHECK(written_reversed == reversed);
  // Some edge is used by two ORIENTED_EDGEs of one EDGE_LOOP with opposite senses: the seam.
  bool seam = false;
  for (const std::string& line : f.instances) {
    if (line.rfind("EDGE_LOOP(", 0) != 0) continue;
    std::vector<std::string> used;
    std::size_t i = line.find('#');
    while (i != std::string::npos) {
      std::size_t j = i + 1;
      while (j < line.size() && line[j] >= '0' && line[j] <= '9') ++j;
      const std::size_t k = static_cast<std::size_t>(std::stoul(line.substr(i + 1, j - i - 1))) - 1;
      used.push_back(f.instances[k]);
      i = line.find('#', j);
    }
    for (std::size_t a = 0; a < used.size(); ++a) {
      for (std::size_t c = a + 1; c < used.size(); ++c) {
        const std::string& x = used[a];
        const std::string& y = used[c];
        if (x.size() == y.size() && x.size() > 5 && x.compare(0, x.size() - 4, y, 0, y.size() - 4) == 0 &&
            x.compare(x.size() - 4, 4, y, y.size() - 4, 4) != 0)
          seam = true;
      }
    }
  }
  CAD_CHECK(seam);
}
