// validate_on_face_test.cpp — acceptance tests for T-074: check G3 (on face) in
// cad/topo/validate_geometry.hpp, and check_geometry running G4, G1, G2 and G3 in that order.
//
// - the tetrahedron and cube fixtures, and a closed circle edge shared by a plane face and a
//   cylinder face, are clean;
// - a face's surface moved off: every live edge with a coedge on that face is reported once,
//   ascending, whether the face is reached through the edge's own coedge or its partner;
// - the tolerance is the edge's own (not the body's), inclusive;
// - the samples are the 9 points t0 + (t1 - t0) * (j / 8), j = 0 .. 8: both ends are among them,
//   and an off-surface bulge between the ends is found exactly as 8 intervals find it;
// - NaN in a surface or a curve is a defect;
// - edges that fail G4 or G1, faces whose surface fails G4, and dead edges are skipped;
// - check_geometry: G4, then G1, then G2, then G3.
#include "cad/topo/validate_geometry.hpp"
#include "cad_test.hpp"
#include "polyhedron_fixture.hpp"

#include <cmath>
#include <cstdint>
#include <limits>
#include <numbers>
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

t::Defect on_face_edge(std::uint32_t i) { return t::Defect{t::DefectCode::on_face, t::EntityKind::edge, i}; }

std::vector<t::Defect> on_face(const t::Body& b) {
  std::vector<t::Defect> out;
  t::check_on_face(b, out);
  return out;
}

// The live edges with a coedge on face f (or on any face in fs), as on_face defects, ascending.
std::vector<t::Defect> face_edges(const t::Body& b, const std::vector<std::uint32_t>& fs) {
  std::vector<t::Defect> r;
  for (std::uint32_t i = 0; i < b.edges.size(); ++i) {
    const t::Edge& e = b.edges[i];
    if (!e.alive) continue;
    const t::Coedge& c = t::at(b, e.coedge);
    const std::uint32_t f0 = t::at(b, c.loop).face.index;
    const std::uint32_t f1 = t::at(b, t::at(b, c.partner).loop).face.index;
    bool hit = false;
    for (std::uint32_t f : fs) hit = hit || f == f0 || f == f1;
    if (hit) r.push_back(on_face_edge(i));
  }
  return r;
}

// The plane of face f (the fixtures give every face its own plane).
cad::geom::Plane& plane_of(t::Body& b, std::uint32_t f) {
  return b.planes[static_cast<std::size_t>(t::at(b, t::FaceId{f}).surface.index)];
}

// Moves face f's plane by d along its normal.
void shift(t::Body& b, std::uint32_t f, double d) {
  cad::geom::Plane& p = plane_of(b, f);
  p.origin = p.origin + p.normal * d;
}

// Two faces sharing one closed circle edge 0 (radius 1 about the z axis, in the plane z = 0) at one
// vertex, from t0 to t0 + kTwoPi. Face 0 lies on the plane z = 0 (planes[0]); face 1 on the same
// plane, or (cyl) on the cylinder of radius 1 about the z axis (cylinders[0]).
t::Body disc(double t0, bool cyl) {
  t::Body b;
  b.tol = kTol;
  const cad::geom::Plane pl = *cad::geom::make_plane(Point3{0, 0, 0}, Vec3{0, 0, 1}, Vec3{1, 0, 0}, 0.0);
  const t::SurfaceRef s0 = t::add_surface(b, pl);
  const t::SurfaceRef s1 = cyl ? t::add_surface(b, *cad::geom::make_cylinder(pl, 1.0, 0.0)) : s0;
  const t::CurveRef c = t::add_curve(b, *cad::geom::make_circle(pl, 1.0, 0.0));
  b.first_lump = t::add(b, t::Lump{t::ShellId{0}, t::LumpId{}, true});
  t::add(b, t::Shell{t::LumpId{0}, t::FaceId{0}, t::ShellId{}, true});
  t::add(b, t::Face{s0, false, t::ShellId{0}, t::LoopId{0}, t::FaceId{1}, true});
  t::add(b, t::Face{s1, false, t::ShellId{0}, t::LoopId{1}, t::FaceId{}, true});
  t::add(b, t::Loop{t::FaceId{0}, t::CoedgeId{0}, t::VertexId{}, t::LoopId{}, true});
  t::add(b, t::Loop{t::FaceId{1}, t::CoedgeId{1}, t::VertexId{}, t::LoopId{}, true});
  t::add(b, t::Vertex{t::curve_point(b, c, t0), kTol, true});
  t::add(b, t::Edge{c, t0, t0 + cad::geom::kTwoPi, t::VertexId{0}, t::VertexId{0}, t::CoedgeId{0}, kTol, true});
  t::add(b, t::Coedge{t::EdgeId{0}, t::LoopId{0}, t::CoedgeId{0}, t::CoedgeId{0}, t::CoedgeId{1}, false, true});
  t::add(b, t::Coedge{t::EdgeId{0}, t::LoopId{1}, t::CoedgeId{1}, t::CoedgeId{1}, t::CoedgeId{0}, true, true});
  return b;
}

// Tilts the plane of every face of a disc about the x axis so that the circle point at angle t is
// sa * |sin t| from it (sa = sin of the tilt), and gives edge 0 tolerance tol.
void tilt(t::Body& b, double sa, double tol) {
  const double ca = std::sqrt(1.0 - sa * sa);
  b.planes[0] = *cad::geom::make_plane(Point3{0, 0, 0}, Vec3{0, -sa, ca}, Vec3{1, 0, 0}, 0.0);
  t::at(b, t::EdgeId{0}).tol = tol;
}

}  // namespace

CAD_TEST(clean_bodies) {
  CAD_CHECK(t::check_geometry(topo_test::tetrahedron(kTol)).empty());
  CAD_CHECK(t::check_geometry(topo_test::cube(kTol)).empty());
  CAD_CHECK(on_face(topo_test::tetrahedron(kTol)).empty());
  CAD_CHECK(on_face(topo_test::cube(kTol)).empty());
  for (int cyl = 0; cyl < 2; ++cyl) {
    CAD_CHECK(t::check_geometry(disc(0.3, cyl == 1)).empty());
    CAD_CHECK(on_face(disc(0.3, cyl == 1)).empty());
  }
}

CAD_TEST(moved_face) {
  // Each tetrahedron face in turn. The fixture makes an edge's first use (its `coedge`) the earlier
  // face, so face 0 is reached only through `coedge` and face 3 only through `partner`.
  for (std::uint32_t f = 0; f < 4; ++f) {
    t::Body b = topo_test::tetrahedron(kTol);
    shift(b, f, 0.5 * kTol);  // within tolerance
    CAD_CHECK(on_face(b).empty());
    shift(b, f, 1.5 * kTol);  // 2 tol away
    const std::vector<t::Defect> want = face_edges(b, {f});
    CAD_CHECK(want.size() == 3);
    CAD_CHECK(same(on_face(b), want));
  }
  // Two faces off: their shared edge is reported once.
  t::Body b = topo_test::tetrahedron(kTol);
  shift(b, 0, 2.0 * kTol);
  shift(b, 1, -2.0 * kTol);
  const std::vector<t::Defect> want = face_edges(b, {0, 1});
  CAD_CHECK(want.size() == 5);
  CAD_CHECK(same(on_face(b), want));
  // A closed circle edge: face 1 (reached through the partner) on a cylinder of the wrong radius.
  t::Body d = disc(0.3, true);
  d.cylinders[0].radius = 1.0 + 0.5 * kTol;
  CAD_CHECK(on_face(d).empty());
  d.cylinders[0].radius = 1.0 + 2.0 * kTol;
  CAD_CHECK(same(on_face(d), {on_face_edge(0)}));
  // Face 0 (reached through the edge's own coedge) off: same edge, once.
  d.planes[0].origin.z = 2.0 * kTol;
  CAD_CHECK(same(on_face(d), {on_face_edge(0)}));
  d.cylinders[0].radius = 1.0;
  CAD_CHECK(same(on_face(d), {on_face_edge(0)}));
}

CAD_TEST(tolerance_is_the_edges_and_inclusive) {
  // Cube face 0 lies on z = 0 with normal (0, 0, -1) and origin (0, 0, 0). Moving its origin to
  // z = -0.5 puts every point of its edges exactly 0.5 from it (the subtraction and the products are
  // exact). Each edge has tolerance 0.5; the body and the vertices have a tiny one, which G3 does not
  // use.
  t::Body b = topo_test::cube(1e-12);
  for (auto& e : b.edges) e.tol = 0.5;
  plane_of(b, 0).origin.z = -0.5;
  CAD_CHECK(on_face(b).empty());
  plane_of(b, 0).origin.z = std::nextafter(-0.5, -1.0);
  const std::vector<t::Defect> want = face_edges(b, {0});
  CAD_CHECK(want.size() == 4);
  CAD_CHECK(same(on_face(b), want));
  // Only the edges' own tolerances matter: tighten one edge of face 0, the rest stay passing.
  plane_of(b, 0).origin.z = -0.25;
  CAD_CHECK(on_face(b).empty());
  t::at(b, t::EdgeId{want[2].index}).tol = 0.2;
  CAD_CHECK(same(on_face(b), {want[2]}));
}

CAD_TEST(samples_include_both_ends) {
  // Cube face 0 (cycle 0 3 2 1 on z = 0) is given a plane through the x axis tilted so a point
  // (x, y, 0) is s * y from it, s just under 0.01. Its edges are 0 = (0,0,0)->(0,1,0),
  // 1 = (0,1,0)->(1,1,0), 2 = (1,1,0)->(1,0,0), 3 = (1,0,0)->(0,0,0). With edge tolerance 0.0095,
  // between 7/8 s and s, only a point at y = 1 is off: edge 0 only at t1, edge 2 only at t0, edge 1
  // everywhere, edge 3 nowhere.
  t::Body b = topo_test::cube(1e-12);
  plane_of(b, 0) = *cad::geom::make_plane(Point3{0, 0, 0}, Vec3{0, -0.01, -1}, Vec3{0, 1, 0}, 0.0);
  for (auto& e : b.edges) e.tol = 0.0095;
  CAD_CHECK(same(on_face(b), {on_face_edge(0), on_face_edge(1), on_face_edge(2)}));
  // The ends alone are not enough: a closed circle from t0 = 0 on a plane tilted through its
  // start point is off only between the ends.
  t::Body d = disc(0.0, false);
  tilt(d, 0.1, kTol);
  CAD_CHECK(same(on_face(d), {on_face_edge(0)}));
}

CAD_TEST(eight_intervals) {
  // A full circle on a plane tilted by sa = 0.1: the point at angle t is 0.1 * |sin t| off. The nine
  // samples from t0 are 45 degrees apart.
  // From t0 = pi/4 they hit t = pi/2 (distance 0.1): a defect with tolerance 0.085. (Four intervals,
  // 90 degrees apart, would see at most 0.1 * sin(pi/4) = 0.0707.)
  t::Body a = disc(std::numbers::pi / 4.0, false);
  tilt(a, 0.1, 0.085);
  CAD_CHECK(same(on_face(a), {on_face_edge(0)}));
  // From t0 = pi/8 the samples see at most 0.1 * sin(3 pi / 8) = 0.0924: no defect with tolerance
  // 0.096. (Sixteen intervals would hit pi/2.)
  t::Body c = disc(std::numbers::pi / 8.0, false);
  tilt(c, 0.1, 0.096);
  CAD_CHECK(on_face(c).empty());
  t::at(c, t::EdgeId{0}).tol = 0.09;
  CAD_CHECK(same(on_face(c), {on_face_edge(0)}));
}

CAD_TEST(nan_is_a_defect) {
  {
    t::Body b = topo_test::tetrahedron(kTol);
    plane_of(b, 2).normal.x = kNan;
    CAD_CHECK(same(on_face(b), face_edges(b, {2})));
  }
  {
    t::Body b = topo_test::tetrahedron(kTol);
    b.lines[static_cast<std::size_t>(t::at(b, t::EdgeId{5}).curve.index)].dir.x = kNan;
    CAD_CHECK(same(on_face(b), {on_face_edge(5)}));
  }
  {
    t::Body d = disc(0.3, true);
    d.cylinders[0].radius = kNan;
    CAD_CHECK(same(on_face(d), {on_face_edge(0)}));
  }
}

CAD_TEST(skips) {
  {
    // An edge that fails G4 (no curve) or G1 (a NaN or backwards range) is not sampled.
    t::Body b = topo_test::tetrahedron(kTol);
    t::at(b, t::EdgeId{3}).curve = t::CurveRef{};
    t::at(b, t::EdgeId{2}).t0 = kNan;
    t::at(b, t::EdgeId{4}).t0 = 2.0;
    CAD_CHECK(on_face(b).empty());
    // Moving every face off reports the other edges only.
    for (std::uint32_t f = 0; f < 4; ++f) shift(b, f, 1.0);
    CAD_CHECK(same(on_face(b), {on_face_edge(0), on_face_edge(1), on_face_edge(5)}));
  }
  {
    // A face whose surface fails G4 is skipped; its edges are still checked against their other face.
    t::Body b = topo_test::tetrahedron(kTol);
    t::at(b, t::FaceId{0}).surface = t::SurfaceRef{};
    CAD_CHECK(on_face(b).empty());
    shift(b, 1, 1.0);
    CAD_CHECK(same(on_face(b), face_edges(b, {1})));
  }
  {
    // A dead edge is skipped.
    t::Body b = topo_test::tetrahedron(kTol);
    shift(b, 1, 1.0);
    std::vector<t::Defect> want = face_edges(b, {1});
    t::at(b, t::EdgeId{want[1].index}).alive = false;
    want.erase(want.begin() + 1);
    CAD_CHECK(same(on_face(b), want));
  }
}

CAD_TEST(check_geometry_order) {
  // One defect of each check: face 0 has no surface (G4), edge 1's t1 is NaN (G1), vertex 3 is
  // moved (G2) and face 2's plane is moved (G3).
  t::Body b = topo_test::tetrahedron(kTol);
  t::at(b, t::FaceId{0}).surface = t::SurfaceRef{};
  t::at(b, t::EdgeId{1}).t1 = kNan;
  t::at(b, t::VertexId{3}).point.x += 1.0;
  shift(b, 2, 1.0);
  std::vector<t::Defect> k, r, e, o;
  t::check_kinds(b, k);
  t::check_range(b, r);
  t::check_ends(b, e);
  t::check_on_face(b, o);
  CAD_CHECK(k.size() == 1 && r.size() == 1 && !e.empty() && !o.empty());
  std::vector<t::Defect> want = k;
  want.insert(want.end(), r.begin(), r.end());
  want.insert(want.end(), e.begin(), e.end());
  want.insert(want.end(), o.begin(), o.end());
  CAD_CHECK(same(t::check_geometry(b), want));
}
