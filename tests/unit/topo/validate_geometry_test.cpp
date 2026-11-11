// validate_geometry_test.cpp — acceptance tests for T-071: checks G4 (kinds) and G1 (range) in
// cad/topo/validate_geometry.hpp.
//
// - the tetrahedron fixture (planes and lines, t in [0, 1]) is clean;
// - G4: a face or edge whose reference is none, past its array's end, into an empty array, or of a
//   kind byte the enum does not name; dead entities skipped; faces before edges, ascending;
// - G1: t0 == t1, t0 > t1, NaN, +inf and -inf ends; one defect per edge however many faults;
//   an edge that fails G4 is not also reported by G1;
// - G1's closed-edge rule: a closed circle or ellipse edge must store exactly t0 + kTwoPi as t1 (the
//   neighbouring doubles fail); an open circle edge and a closed line edge are not held to it;
// - check_geometry: G4 then G1, appended in that order.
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
const double kInf = std::numeric_limits<double>::infinity();
const double kNan = std::numeric_limits<double>::quiet_NaN();

bool same(const std::vector<t::Defect>& got, const std::vector<t::Defect>& want) {
  if (got.size() != want.size()) return false;
  for (std::size_t i = 0; i < got.size(); ++i)
    if (got[i].code != want[i].code || got[i].kind != want[i].kind || got[i].index != want[i].index) return false;
  return true;
}

t::Defect kinds_face(std::uint32_t i) { return t::Defect{t::DefectCode::kinds, t::EntityKind::face, i}; }
t::Defect kinds_edge(std::uint32_t i) { return t::Defect{t::DefectCode::kinds, t::EntityKind::edge, i}; }
t::Defect range_edge(std::uint32_t i) { return t::Defect{t::DefectCode::range, t::EntityKind::edge, i}; }

std::vector<t::Defect> kinds(const t::Body& b) {
  std::vector<t::Defect> out;
  t::check_kinds(b, out);
  return out;
}

std::vector<t::Defect> range(const t::Body& b) {
  std::vector<t::Defect> out;
  t::check_range(b, out);
  return out;
}

// A body with one closed edge 0 at vertex 0 (mvfs, then mef from the isolated vertex, built by hand
// here so this test needs only body.hpp): two faces on the plane z = 0, the edge on curve c with
// t0 = 0.25 and t1 = 0.25 + kTwoPi, its vertex the curve's point at t0.
t::Body closed_edge(bool ellipse) {
  t::Body b;
  b.tol = kTol;
  const cad::geom::Plane pl = *cad::geom::make_plane(Point3{0, 0, 0}, Vec3{0, 0, 1}, Vec3{1, 0, 0}, 0.0);
  const t::SurfaceRef s = t::add_surface(b, pl);
  const t::CurveRef c = ellipse ? t::add_curve(b, *cad::geom::make_ellipse(pl, 2.0, 1.0, 0.0))
                                : t::add_curve(b, *cad::geom::make_circle(pl, 1.0, 0.0));
  b.first_lump = t::add(b, t::Lump{t::ShellId{0}, t::LumpId{}, true});
  t::add(b, t::Shell{t::LumpId{0}, t::FaceId{0}, t::ShellId{}, true});
  t::add(b, t::Face{s, false, t::ShellId{0}, t::LoopId{0}, t::FaceId{1}, true});
  t::add(b, t::Face{s, true, t::ShellId{0}, t::LoopId{1}, t::FaceId{}, true});
  t::add(b, t::Loop{t::FaceId{0}, t::CoedgeId{0}, t::VertexId{}, t::LoopId{}, true});
  t::add(b, t::Loop{t::FaceId{1}, t::CoedgeId{1}, t::VertexId{}, t::LoopId{}, true});
  t::add(b, t::Vertex{t::curve_point(b, c, 0.25), kTol, true});  // on the curve at t0, for G2
  t::add(b, t::Edge{c, 0.25, 0.25 + cad::geom::kTwoPi, t::VertexId{0}, t::VertexId{0}, t::CoedgeId{0}, kTol, true});
  t::add(b, t::Coedge{t::EdgeId{0}, t::LoopId{0}, t::CoedgeId{0}, t::CoedgeId{0}, t::CoedgeId{1}, false, true});
  t::add(b, t::Coedge{t::EdgeId{0}, t::LoopId{1}, t::CoedgeId{1}, t::CoedgeId{1}, t::CoedgeId{0}, true, true});
  return b;
}

}  // namespace

CAD_TEST(fixtures_are_clean) {
  const t::Body tet = topo_test::tetrahedron(kTol);
  CAD_CHECK(t::check_geometry(tet).empty());
  CAD_CHECK(t::check_geometry(topo_test::cube(kTol)).empty());
  CAD_CHECK(t::check_topology(tet).empty());
  CAD_CHECK(t::check_geometry(closed_edge(false)).empty());
  CAD_CHECK(t::check_geometry(closed_edge(true)).empty());
  CAD_CHECK(t::check_topology(closed_edge(false)).empty());
}

CAD_TEST(kinds_faces) {
  t::Body b = topo_test::tetrahedron(kTol);  // 4 planes, 6 lines
  t::at(b, t::FaceId{3}).surface = t::SurfaceRef{};                                // none
  t::at(b, t::FaceId{1}).surface.index = 4;                                         // one past the end
  CAD_CHECK(same(kinds(b), {kinds_face(1), kinds_face(3)}));
  t::Body c = topo_test::tetrahedron(kTol);
  t::at(c, t::FaceId{0}).surface = t::SurfaceRef{t::SurfaceKind::cylinder, 0};      // empty array
  t::at(c, t::FaceId{2}).surface.kind = static_cast<t::SurfaceKind>(9);             // no such kind
  CAD_CHECK(same(kinds(c), {kinds_face(0), kinds_face(2)}));
  t::Body d = topo_test::tetrahedron(kTol);
  t::at(d, t::FaceId{2}).surface.index = 1000;
  t::at(d, t::FaceId{2}).alive = false;                                             // dead: skipped
  CAD_CHECK(kinds(d).empty());
  t::at(d, t::FaceId{2}).alive = true;
  CAD_CHECK(same(kinds(d), {kinds_face(2)}));
}

CAD_TEST(kinds_edges) {
  t::Body b = topo_test::tetrahedron(kTol);
  t::at(b, t::EdgeId{5}).curve = t::CurveRef{};                                     // none
  t::at(b, t::EdgeId{0}).curve.index = 6;                                           // one past the end
  t::at(b, t::EdgeId{2}).curve = t::CurveRef{t::CurveKind::circle, 0};              // empty array
  t::at(b, t::EdgeId{3}).curve.kind = static_cast<t::CurveKind>(200);               // no such kind
  t::at(b, t::EdgeId{4}).curve.index = 5;                                           // last slot: fine
  CAD_CHECK(same(kinds(b), {kinds_edge(0), kinds_edge(2), kinds_edge(3), kinds_edge(5)}));
  t::at(b, t::EdgeId{3}).alive = false;
  CAD_CHECK(same(kinds(b), {kinds_edge(0), kinds_edge(2), kinds_edge(5)}));
  // Faces come first, whatever the indices.
  t::at(b, t::FaceId{3}).surface = t::SurfaceRef{};
  CAD_CHECK(same(kinds(b), {kinds_face(3), kinds_edge(0), kinds_edge(2), kinds_edge(5)}));
}

CAD_TEST(range_order_and_ends) {
  const double nan = kNan;
  struct Case {
    double t0, t1;
    bool bad;
  };
  const Case cases[] = {
      {0.0, 1.0, false},  {-3.0, -2.5, false}, {0.5, 0.5, true},   {1.0, 0.0, true},
      {nan, 1.0, true},   {0.0, nan, true},    {nan, nan, true},   {0.0, kInf, true},
      {-kInf, 0.0, true}, {-kInf, kInf, true}, {0.0, std::nextafter(0.0, 1.0), false},
  };
  for (const Case& k : cases) {
    t::Body b = topo_test::tetrahedron(kTol);
    t::at(b, t::EdgeId{2}).t0 = k.t0;
    t::at(b, t::EdgeId{2}).t1 = k.t1;
    const std::vector<t::Defect> got = range(b);
    CAD_CHECK(k.bad ? same(got, {range_edge(2)}) : got.empty());
  }
  // Several edges, each reported once, ascending; a dead edge skipped.
  t::Body b = topo_test::tetrahedron(kTol);
  t::at(b, t::EdgeId{4}).t0 = 2.0;
  t::at(b, t::EdgeId{1}).t0 = nan;
  t::at(b, t::EdgeId{1}).t1 = -kInf;
  t::at(b, t::EdgeId{3}).t1 = 0.0;
  t::at(b, t::EdgeId{3}).alive = false;
  CAD_CHECK(same(range(b), {range_edge(1), range_edge(4)}));
}

CAD_TEST(range_skips_edges_that_fail_kinds) {
  t::Body b = topo_test::tetrahedron(kTol);
  t::at(b, t::EdgeId{1}).t1 = -1.0;
  t::at(b, t::EdgeId{1}).curve = t::CurveRef{};                  // none, as an Euler operator leaves it
  t::at(b, t::EdgeId{2}).t1 = -1.0;
  t::at(b, t::EdgeId{2}).curve.index = 99;
  t::at(b, t::EdgeId{3}).t1 = -1.0;
  CAD_CHECK(same(range(b), {range_edge(3)}));
  CAD_CHECK(same(t::check_geometry(b), {kinds_edge(1), kinds_edge(2), range_edge(3)}));
}

CAD_TEST(range_closed_circle_and_ellipse) {
  for (int ell = 0; ell < 2; ++ell) {
    const t::Body good = closed_edge(ell == 1);
    CAD_CHECK(range(good).empty());
    const double t0 = 0.25, t1 = 0.25 + cad::geom::kTwoPi;
    const double bad_t1[] = {std::nextafter(t1, 10.0), std::nextafter(t1, 0.0), t0 + 6.283185307, t0 + 1.0, 7.0};
    for (double x : bad_t1) {
      t::Body b = good;
      t::at(b, t::EdgeId{0}).t1 = x;
      CAD_CHECK(same(range(b), {range_edge(0)}));
    }
    // Other starts: t1 must be that start + kTwoPi, computed the same way.
    const double starts[] = {0.0, -1.0, 3.0, 1e-300, 100.125};
    for (double s : starts) {
      t::Body b = good;
      t::at(b, t::EdgeId{0}).t0 = s;
      t::at(b, t::EdgeId{0}).t1 = s + cad::geom::kTwoPi;
      CAD_CHECK(range(b).empty());
      t::at(b, t::EdgeId{0}).t1 = std::nextafter(s + cad::geom::kTwoPi, 1e9);
      CAD_CHECK(same(range(b), {range_edge(0)}));
    }
    // Open: v1 a second vertex. Any t0 < t1 is fine.
    t::Body open = good;
    t::add(open, t::Vertex{Point3{-1, 0, 0}, kTol, true});
    t::at(open, t::EdgeId{0}).v1 = t::VertexId{1};
    t::at(open, t::EdgeId{0}).t1 = 0.25 + 1.0;
    CAD_CHECK(range(open).empty());
    // The closed-edge rule still requires t0 < t1 first: t1 = t0 is one defect, not two.
    t::Body flat = good;
    t::at(flat, t::EdgeId{0}).t1 = 0.25;
    CAD_CHECK(same(range(flat), {range_edge(0)}));
  }
  // A closed edge on a line is not held to the 2 pi rule (G2 is what catches its ends).
  t::Body line = closed_edge(false);
  const t::CurveRef l = t::add_curve(line, cad::geom::Line{Point3{1, 0, 0}, Vec3{0, 1, 0}});
  t::at(line, t::EdgeId{0}).curve = l;
  t::at(line, t::EdgeId{0}).t1 = 1.0;
  CAD_CHECK(range(line).empty());
}

CAD_TEST(check_geometry_order) {
  t::Body b = topo_test::tetrahedron(kTol);
  t::at(b, t::EdgeId{0}).t1 = -5.0;
  t::at(b, t::EdgeId{5}).curve.kind = t::CurveKind::none;
  t::at(b, t::FaceId{2}).surface.index = 50;
  CAD_CHECK(same(t::check_geometry(b), {kinds_face(2), kinds_edge(5), range_edge(0)}));
  // check_geometry starts from an empty list and does not run the topological checks.
  t::Body c = topo_test::tetrahedron(kTol);
  t::at(c, t::CoedgeId{0}).next = t::CoedgeId{1000};
  CAD_CHECK(t::check_geometry(c).empty());
}
