// step_brep_edges_test.cpp — acceptance tests for T-167: step_brep_check and step_brep_edges in
// cad/io/step_brep_edges.hpp, the refusal of what phase 1 cannot write and the STEP instances of a
// body's vertices, curves and edges (docs/algorithms/step.md, "The entity subset").
//
// A hand-built body: only the records these functions read are filled in.
// - step_brep_check: a plane/cylinder/line/circle body passes; the first live face on another
//   surface (cone, sphere, torus, none) is refused by index, a dead one is ignored; then the first
//   live edge on another curve (ellipse, none); then a body without exactly one live shell, with the
//   number of live shells; faces are checked before edges, edges before shells;
// - step_brep_edges: vertices in index order (point then VERTEX_POINT), dead ones skipped; each line
//   then each circle used by a live edge, once, in index order, unused and dead-only ones skipped;
//   edges in index order with their vertices and curve, .T.; a closed circle edge uses one vertex at
//   both ends; the ids returned, sized like the body's arrays, 0 where nothing was written; numbering
//   continues after instances already in the file.
#include "cad/io/step_brep_edges.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace io = cad::io;
namespace geom = cad::geom;
namespace topo = cad::topo;
using cad::math::Point3;
using cad::math::Vec3;

namespace {

topo::Vertex vertex(double x, double y, double z, bool alive = true) {
  topo::Vertex v;
  v.point = Point3{x, y, z};
  v.alive = alive;
  return v;
}

topo::Edge edge(topo::CurveKind kind, std::uint32_t curve, std::size_t v0, std::size_t v1, bool alive = true) {
  topo::Edge e;
  e.curve = topo::CurveRef{kind, curve};
  e.v0 = topo::make_handle<topo::VertexTag>(v0);
  e.v1 = topo::make_handle<topo::VertexTag>(v1);
  e.t0 = 0.0;
  e.t1 = 1.0;
  e.alive = alive;
  return e;
}

topo::Face face(topo::SurfaceKind kind, bool alive = true) {
  topo::Face f;
  f.surface = topo::SurfaceRef{kind, 0};
  f.alive = alive;
  return f;
}

// Two live vertices around a dead one, a line used only by a dead edge, a line and a circle used by
// live edges, and a circle used by nobody.
topo::Body sample_body() {
  topo::Body b;
  b.vertices = {vertex(0.0, 0.0, 0.0), vertex(5.0, 5.0, 5.0, false), vertex(10.0, 0.0, 0.0)};
  geom::Line unused_line;
  unused_line.origin = Point3{0.0, 7.0, 0.0};
  geom::Line x_axis;
  b.lines = {unused_line, x_axis};
  geom::Circle rim;
  rim.radius = 10.0;
  geom::Circle unused_circle;
  unused_circle.radius = 4.0;
  b.circles = {rim, unused_circle};
  b.edges = {edge(topo::CurveKind::line, 1, 0, 2), edge(topo::CurveKind::line, 0, 0, 2, false),
             edge(topo::CurveKind::circle, 0, 2, 2)};
  b.faces = {face(topo::SurfaceKind::plane), face(topo::SurfaceKind::cylinder)};
  b.shells.resize(1);
  return b;
}

}  // namespace

CAD_TEST(check_passes) {
  const topo::Body b = sample_body();
  const io::StepBrepCheck c = io::step_brep_check(b);
  CAD_CHECK(c.error == io::StepBrepError::none);
  CAD_CHECK(c.index == 0);
}

CAD_TEST(check_surfaces) {
  topo::Body b = sample_body();
  b.faces.push_back(face(topo::SurfaceKind::sphere, false));  // dead: ignored
  b.faces.push_back(face(topo::SurfaceKind::cone));
  b.faces.push_back(face(topo::SurfaceKind::torus));
  b.edges.push_back(edge(topo::CurveKind::ellipse, 0, 0, 0));  // faces are checked first
  io::StepBrepCheck c = io::step_brep_check(b);
  CAD_CHECK(c.error == io::StepBrepError::surface);
  CAD_CHECK(c.index == 3);
  b.faces[3].alive = false;
  c = io::step_brep_check(b);
  CAD_CHECK(c.error == io::StepBrepError::surface);
  CAD_CHECK(c.index == 4);
  topo::Body n = sample_body();
  n.faces[1].surface.kind = topo::SurfaceKind::none;
  c = io::step_brep_check(n);
  CAD_CHECK(c.error == io::StepBrepError::surface);
  CAD_CHECK(c.index == 1);
}

CAD_TEST(check_curves) {
  topo::Body b = sample_body();
  b.edges.push_back(edge(topo::CurveKind::ellipse, 0, 0, 0, false));  // dead: ignored
  b.edges.push_back(edge(topo::CurveKind::ellipse, 0, 0, 0));
  b.shells.clear();  // edges are checked before shells
  io::StepBrepCheck c = io::step_brep_check(b);
  CAD_CHECK(c.error == io::StepBrepError::curve);
  CAD_CHECK(c.index == 4);
  topo::Body n = sample_body();
  n.edges[2].curve.kind = topo::CurveKind::none;
  c = io::step_brep_check(n);
  CAD_CHECK(c.error == io::StepBrepError::curve);
  CAD_CHECK(c.index == 2);
}

CAD_TEST(check_shells) {
  topo::Body b = sample_body();
  b.shells.clear();
  io::StepBrepCheck c = io::step_brep_check(b);
  CAD_CHECK(c.error == io::StepBrepError::shells);
  CAD_CHECK(c.index == 0);
  b.shells.resize(3);
  c = io::step_brep_check(b);
  CAD_CHECK(c.error == io::StepBrepError::shells);
  CAD_CHECK(c.index == 3);
  b.shells[0].alive = false;
  b.shells[2].alive = false;
  c = io::step_brep_check(b);
  CAD_CHECK(c.error == io::StepBrepError::none);
}

CAD_TEST(edges_text) {
  const topo::Body b = sample_body();
  io::StepFile f;
  const io::StepBrepIds ids = io::step_brep_edges(f, b);
  const std::vector<std::string> expected = {
      "CARTESIAN_POINT('',(0.,0.,0.))",
      "VERTEX_POINT('',#1)",
      "CARTESIAN_POINT('',(10.,0.,0.))",
      "VERTEX_POINT('',#3)",
      "CARTESIAN_POINT('',(0.,0.,0.))",
      "DIRECTION('',(1.,0.,0.))",
      "VECTOR('',#6,1.)",
      "LINE('',#5,#7)",
      "CARTESIAN_POINT('',(0.,0.,0.))",
      "DIRECTION('',(0.,0.,1.))",
      "DIRECTION('',(1.,0.,0.))",
      "AXIS2_PLACEMENT_3D('',#9,#10,#11)",
      "CIRCLE('',#12,10.)",
      "EDGE_CURVE('',#2,#4,#8,.T.)",
      "EDGE_CURVE('',#4,#4,#13,.T.)",
  };
  CAD_CHECK(f.instances.size() == expected.size());
  for (std::size_t i = 0; i < expected.size() && i < f.instances.size(); ++i) {
    CAD_CHECK(f.instances[i] == expected[i]);
  }
  CAD_CHECK((ids.vertices == std::vector<int>{2, 0, 4}));
  CAD_CHECK((ids.lines == std::vector<int>{0, 8}));
  CAD_CHECK((ids.circles == std::vector<int>{13, 0}));
  CAD_CHECK((ids.edges == std::vector<int>{14, 0, 15}));
}

CAD_TEST(edges_after_existing_instances) {
  topo::Body b = sample_body();
  b.edges[0].v0 = topo::make_handle<topo::VertexTag>(2);  // reversed ends: v0 = vertex 2, v1 = vertex 0
  b.edges[0].v1 = topo::make_handle<topo::VertexTag>(0);
  io::StepFile f;
  io::step_add(f, "DUMMY()");
  io::step_add(f, "DUMMY()");
  const io::StepBrepIds ids = io::step_brep_edges(f, b);
  CAD_CHECK(f.instances.size() == 17);
  CAD_CHECK((ids.vertices == std::vector<int>{4, 0, 6}));
  CAD_CHECK((ids.edges == std::vector<int>{16, 0, 17}));
  CAD_CHECK(f.instances[15] == "EDGE_CURVE('',#6,#4,#10,.T.)");
  CAD_CHECK(f.instances[16] == "EDGE_CURVE('',#6,#6,#15,.T.)");
}

CAD_TEST(edges_shared_curve_written_once) {
  topo::Body b = sample_body();
  b.vertices.push_back(vertex(20.0, 0.0, 0.0));
  b.edges.push_back(edge(topo::CurveKind::line, 1, 2, 3));  // a second edge on the x axis
  io::StepFile f;
  const io::StepBrepIds ids = io::step_brep_edges(f, b);
  std::size_t lines = 0;
  for (const std::string& s : f.instances) {
    if (s.rfind("LINE(", 0) == 0) ++lines;
  }
  CAD_CHECK(lines == 1);
  CAD_CHECK(ids.edges.size() == 4);
  CAD_CHECK(ids.edges[3] == ids.edges[2] + 1);
  CAD_CHECK(f.instances.back() == "EDGE_CURVE('',#4,#" + std::to_string(ids.vertices[3]) + ",#" +
                                      std::to_string(ids.lines[1]) + ",.T.)");
}

CAD_TEST(edges_empty_body) {
  const topo::Body b;
  io::StepFile f;
  const io::StepBrepIds ids = io::step_brep_edges(f, b);
  CAD_CHECK(f.instances.empty());
  CAD_CHECK(ids.vertices.empty() && ids.lines.empty() && ids.circles.empty() && ids.edges.empty());
}
