// validate_ends_test.cpp — acceptance tests for T-072: check G2 (ends) in
// cad/topo/validate_geometry.hpp, and check_geometry running G4, G1 and G2 in that order.
//
// - the tetrahedron and cube fixtures, a closed circle and ellipse edge, and an open ellipse arc are
//   clean;
// - a vertex moved off its edges: every live edge that uses it is reported once, ascending;
// - the tolerance is max(edge.tol, vertex.tol), per end, and inclusive (a distance of exactly the
//   tolerance passes, the next double above fails);
// - a changed t0 or t1, swapped vertices, a NaN vertex point or NaN curve: reported;
// - edges that fail G4 or G1, and dead edges, are skipped (each problem reported once);
// - check_geometry: G4, then G1, then G2.
#include "cad/topo/validate_geometry.hpp"
#include "cad_test.hpp"
#include "polyhedron_fixture.hpp"

#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

namespace t = cad::topo;
using cad::math::Point3;
using cad::math::Vec3;

namespace {

const double kTol = 1e-7;
const double kNan = std::numeric_limits<double>::quiet_NaN();

bool same(const std::vector<t::Defect>& got, const std::vector<t::Defect>& want) {
  if (got.size() != want.size()) return false;
  for (std::size_t i = 0; i < got.size(); ++i)
    if (got[i].code != want[i].code || got[i].kind != want[i].kind || got[i].index != want[i].index) return false;
  return true;
}

t::Defect kinds_edge(std::uint32_t i) { return t::Defect{t::DefectCode::kinds, t::EntityKind::edge, i}; }
t::Defect kinds_face(std::uint32_t i) { return t::Defect{t::DefectCode::kinds, t::EntityKind::face, i}; }
t::Defect range_edge(std::uint32_t i) { return t::Defect{t::DefectCode::range, t::EntityKind::edge, i}; }
t::Defect ends_edge(std::uint32_t i) { return t::Defect{t::DefectCode::ends, t::EntityKind::edge, i}; }

std::vector<t::Defect> ends(const t::Body& b) {
  std::vector<t::Defect> out;
  t::check_ends(b, out);
  return out;
}

// The live edges that use vertex v, as ends defects, ascending.
std::vector<t::Defect> users(const t::Body& b, std::uint32_t v) {
  std::vector<t::Defect> r;
  for (std::uint32_t i = 0; i < b.edges.size(); ++i)
    if (b.edges[i].alive && (b.edges[i].v0.index == v || b.edges[i].v1.index == v)) r.push_back(ends_edge(i));
  return r;
}

// Two faces on the plane z = 0 sharing one edge 0 on a circle (or an ellipse with semi-axes 2 and
// 1): closed at one vertex with t0 = 0.25, t1 = 0.25 + kTwoPi, or (open) an arc from t0 = 0.25 to
// t1 = 2.0 between two vertices. Each vertex is the curve's point at its parameter.
t::Body curved(bool ellipse, bool open) {
  t::Body b;
  b.tol = kTol;
  const cad::geom::Plane pl = *cad::geom::make_plane(Point3{0, 0, 0}, Vec3{0, 0, 1}, Vec3{1, 0, 0}, 0.0);
  const t::SurfaceRef s = t::add_surface(b, pl);
  const t::CurveRef c = ellipse ? t::add_curve(b, *cad::geom::make_ellipse(pl, 2.0, 1.0, 0.0))
                                : t::add_curve(b, *cad::geom::make_circle(pl, 1.0, 0.0));
  const double t0 = 0.25, t1 = open ? 2.0 : 0.25 + cad::geom::kTwoPi;
  b.first_lump = t::add(b, t::Lump{t::ShellId{0}, t::LumpId{}, true});
  t::add(b, t::Shell{t::LumpId{0}, t::FaceId{0}, t::ShellId{}, true});
  t::add(b, t::Face{s, false, t::ShellId{0}, t::LoopId{0}, t::FaceId{1}, true});
  t::add(b, t::Face{s, true, t::ShellId{0}, t::LoopId{1}, t::FaceId{}, true});
  t::add(b, t::Loop{t::FaceId{0}, t::CoedgeId{0}, t::VertexId{}, t::LoopId{}, true});
  t::add(b, t::Loop{t::FaceId{1}, t::CoedgeId{1}, t::VertexId{}, t::LoopId{}, true});
  t::add(b, t::Vertex{t::curve_point(b, c, t0), kTol, true});
  if (open) t::add(b, t::Vertex{t::curve_point(b, c, t1), kTol, true});
  const t::VertexId v1{open ? 1u : 0u};
  t::add(b, t::Edge{c, t0, t1, t::VertexId{0}, v1, t::CoedgeId{0}, kTol, true});
  t::add(b, t::Coedge{t::EdgeId{0}, t::LoopId{0}, t::CoedgeId{0}, t::CoedgeId{0}, t::CoedgeId{1}, false, true});
  t::add(b, t::Coedge{t::EdgeId{0}, t::LoopId{1}, t::CoedgeId{1}, t::CoedgeId{1}, t::CoedgeId{0}, true, true});
  return b;
}

}  // namespace

CAD_TEST(clean_bodies) {
  CAD_CHECK(t::check_geometry(topo_test::tetrahedron(kTol)).empty());
  CAD_CHECK(t::check_geometry(topo_test::cube(kTol)).empty());
  for (int ell = 0; ell < 2; ++ell)
    for (int open = 0; open < 2; ++open) CAD_CHECK(t::check_geometry(curved(ell == 1, open == 1)).empty());
}

CAD_TEST(moved_vertex) {
  for (std::uint32_t v = 0; v < 4; ++v) {
    t::Body b = topo_test::tetrahedron(kTol);
    t::at(b, t::VertexId{v}).point.y += 0.5 * kTol;  // within tolerance
    CAD_CHECK(ends(b).empty());
    t::at(b, t::VertexId{v}).point.y += 2.0 * kTol;  // 2.5 tol away
    const std::vector<t::Defect> want = users(b, v);
    CAD_CHECK(want.size() == 3);
    CAD_CHECK(same(ends(b), want));
  }
  // A dead edge that uses the moved vertex is skipped.
  t::Body b = topo_test::tetrahedron(kTol);
  t::at(b, t::VertexId{0}).point.x = -1.0;
  std::vector<t::Defect> want = users(b, 0);
  t::at(b, t::EdgeId{want[1].index}).alive = false;
  want.erase(want.begin() + 1);
  CAD_CHECK(same(ends(b), want));
}

CAD_TEST(tolerance_is_inclusive) {
  // Vertex 1 of the tetrahedron is (1, 0, 0). With every tolerance 0.5, moving it to x = 1.5 puts it
  // exactly 0.5 from each edge end there (the subtraction and the square root are exact): no defect.
  // The next double above 1.5 is a defect for its three edges.
  t::Body b = topo_test::tetrahedron(0.5);
  for (auto& e : b.edges) e.tol = 0.5;
  for (auto& v : b.vertices) v.tol = 0.5;
  t::at(b, t::VertexId{1}).point.x = 1.5;
  CAD_CHECK(ends(b).empty());
  t::at(b, t::VertexId{1}).point.x = std::nextafter(1.5, 2.0);
  CAD_CHECK(same(ends(b), users(b, 1)));
}

CAD_TEST(tolerance_is_the_larger_per_end) {
  // Edge 0 runs from v0 to v1. Its own tolerance is tiny; each end may use its vertex's tolerance.
  const t::Body base = topo_test::tetrahedron(kTol);
  const t::Edge e0 = t::at(base, t::EdgeId{0});
  const std::uint32_t a = e0.v0.index, z = e0.v1.index;
  {
    t::Body b = base;
    t::at(b, t::EdgeId{0}).tol = 1e-12;
    t::at(b, t::VertexId{a}).tol = 0.5;
    t::at(b, t::VertexId{a}).point.z += 0.3;  // within v0's tolerance
    std::vector<t::Defect> got = ends(b);
    // Edge 0 passes; the other edges at a use their own tolerance kTol < 0.3 ... unless the vertex's
    // is larger, which it is: they pass too.
    CAD_CHECK(got.empty());
    t::at(b, t::VertexId{a}).tol = 1e-12;
    t::at(b, t::EdgeId{0}).tol = 0.5;  // now edge 0 passes by its own tolerance, the others fail
    got = ends(b);
    std::vector<t::Defect> want;
    for (const t::Defect& d : users(b, a))
      if (d.index != 0) want.push_back(d);
    CAD_CHECK(same(got, want));
  }
  {
    // The v1 end uses v1's tolerance, not v0's: v0 has a large tolerance, v1 is moved.
    t::Body b = base;
    t::at(b, t::EdgeId{0}).tol = 1e-12;
    t::at(b, t::VertexId{a}).tol = 0.5;
    t::at(b, t::VertexId{z}).tol = 1e-12;
    t::at(b, t::VertexId{z}).point.z += 0.3;
    CAD_CHECK(same(ends(b), users(b, z)));
    t::at(b, t::VertexId{z}).tol = 0.5;
    CAD_CHECK(ends(b).empty());
  }
}

CAD_TEST(parameters_and_vertices) {
  {
    t::Body b = topo_test::tetrahedron(kTol);
    t::at(b, t::EdgeId{3}).t1 = 0.5;  // ends half way
    CAD_CHECK(same(ends(b), {ends_edge(3)}));
  }
  {
    t::Body b = topo_test::tetrahedron(kTol);
    t::at(b, t::EdgeId{3}).t0 = 0.5;  // starts half way
    CAD_CHECK(same(ends(b), {ends_edge(3)}));
  }
  {
    t::Body b = topo_test::tetrahedron(kTol);
    t::Edge& e = t::at(b, t::EdgeId{4});
    const t::VertexId v = e.v0;
    e.v0 = e.v1;
    e.v1 = v;  // both ends wrong: one defect
    CAD_CHECK(same(ends(b), {ends_edge(4)}));
  }
  {
    t::Body b = topo_test::tetrahedron(kTol);
    t::at(b, t::VertexId{2}).point.x = kNan;
    CAD_CHECK(same(ends(b), users(b, 2)));
  }
  {
    t::Body b = topo_test::tetrahedron(kTol);
    b.lines[static_cast<std::size_t>(t::at(b, t::EdgeId{5}).curve.index)].dir.x = kNan;
    CAD_CHECK(same(ends(b), {ends_edge(5)}));
  }
  for (int ell = 0; ell < 2; ++ell) {
    t::Body b = curved(ell == 1, true);
    t::at(b, t::EdgeId{0}).t1 = 2.1;  // the arc's end moved along the curve
    CAD_CHECK(same(ends(b), {ends_edge(0)}));
    t::Body c = curved(ell == 1, false);
    t::at(c, t::VertexId{0}).point.z = 1e-6;  // off a closed edge
    CAD_CHECK(same(ends(c), {ends_edge(0)}));
  }
}

CAD_TEST(skips_edges_failing_kinds_or_range) {
  t::Body b = topo_test::tetrahedron(kTol);
  t::at(b, t::VertexId{3}).point = Point3{5, 5, 5};  // every edge at vertex 3 is off
  const std::vector<t::Defect> at3 = users(b, 3);
  CAD_REQUIRE(at3.size() == 3);
  t::at(b, t::EdgeId{at3[0].index}).curve = t::CurveRef{};        // G4
  t::at(b, t::EdgeId{at3[1].index}).t0 = 1.0;                     // G1: t0 == t1
  CAD_CHECK(same(ends(b), {at3[2]}));
  CAD_CHECK(same(t::check_geometry(b), {kinds_edge(at3[0].index), range_edge(at3[1].index), at3[2]}));
  // A closed circle edge whose t1 breaks the exact one-turn rule is G1's, not G2's.
  t::Body c = curved(false, false);
  t::at(c, t::EdgeId{0}).t1 = 7.0;
  t::at(c, t::VertexId{0}).point.z = 1.0;
  CAD_CHECK(ends(c).empty());
  CAD_CHECK(same(t::check_geometry(c), {range_edge(0)}));
}

CAD_TEST(check_geometry_order) {
  t::Body b = topo_test::tetrahedron(kTol);
  t::at(b, t::VertexId{0}).point.x = 0.25;
  std::vector<t::Defect> want = {kinds_face(1)};
  t::at(b, t::FaceId{1}).surface = t::SurfaceRef{};
  t::at(b, t::EdgeId{5}).t1 = -1.0;
  want.push_back(range_edge(5));
  for (const t::Defect& d : users(b, 0))
    if (d.index != 5) want.push_back(d);
  CAD_CHECK(same(t::check_geometry(b), want));
}
