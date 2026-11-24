// block_box_test.cpp — acceptance tests for T-271: block_box (cad/ops/block_box.hpp) says whether a
// body is an axis-aligned block and, if so, gives its box and which face is on which side.
//
// - the stock, a face-milled stock (from above and from the side) and a rect extruded on each plane
//   are blocks, with the box of their vertices and the six faces in the order -X +X -Y +Y -Z +Z;
// - dead entities are ignored;
// - not a block: an empty body, a triangle and an L prism, a cylinder, a block turned 45 degrees, a
//   sheared block, a stock with a pocket, a block with one vertex or one plane moved, a reversed face;
// - the tolerance: a vertex or plane within tol of the box still counts, further off does not; a
//   block thinner than 2 tol is refused; a bad tolerance comes first.
#include "cad/ops/block_box.hpp"
#include "cad_test.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/ops/cylinder_solid.hpp"
#include "cad/ops/extrude.hpp"
#include "cad/ops/face_mill.hpp"
#include "cad/ops/prism.hpp"
#include "cad/ops/recess_op.hpp"
#include "cad/ops/stock.hpp"
#include "cad/topo/body.hpp"

namespace o = cad::ops;
namespace t = cad::topo;
namespace m = cad::math;
using E = o::BlockBoxError;

namespace {

constexpr double kTol = 1e-6;

t::Body stock(double x, double y, double z) {
  o::StockBuild s = o::make_stock({x, y, z}, kTol);
  return s.error == o::StockError::none ? s.body : t::Body{};
}

bool near(double a, double b) { return std::fabs(a - b) < 1e-12; }

bool box_is(const o::BlockBox& r, std::array<double, 3> lo, std::array<double, 3> hi) {
  return r.error == E::none && near(r.box.lo.x, lo[0]) && near(r.box.lo.y, lo[1]) && near(r.box.lo.z, lo[2]) &&
         near(r.box.hi.x, hi[0]) && near(r.box.hi.y, hi[1]) && near(r.box.hi.z, hi[2]);
}

// The outward normal of face f: its plane's normal, turned round when the face is reversed.
m::Vec3 outward(const t::Body& b, std::uint32_t f) {
  const t::Face& face = b.faces[f];
  const m::Vec3 n = b.planes[face.surface.index].normal;
  return face.reversed ? m::Vec3{-n.x, -n.y, -n.z} : n;
}

// Every entry of r.face is a different live face whose outward normal is the side's direction.
bool faces_fit(const t::Body& b, const o::BlockBox& r) {
  const std::array<m::Vec3, 6> want = {m::Vec3{-1, 0, 0}, m::Vec3{1, 0, 0}, m::Vec3{0, -1, 0},
                                       m::Vec3{0, 1, 0},  m::Vec3{0, 0, -1}, m::Vec3{0, 0, 1}};
  for (std::size_t s = 0; s < 6; ++s) {
    if (r.face[s] >= b.faces.size() || !b.faces[r.face[s]].alive) return false;
    const m::Vec3 n = outward(b, r.face[s]);
    if (!near(n.x, want[s].x) || !near(n.y, want[s].y) || !near(n.z, want[s].z)) return false;
    for (std::size_t q = 0; q < s; ++q)
      if (r.face[q] == r.face[s]) return false;
  }
  return true;
}

bool refused(const t::Body& b, double tol = kTol) {
  const o::BlockBox r = o::block_box(b, tol);
  // A refusal leaves the default box (empty) and faces (all 0).
  return r.error == E::not_block && r.face == std::array<std::uint32_t, 6>{} && r.box.lo.x > r.box.hi.x;
}

}  // namespace

CAD_TEST(the_stock) {
  const t::Body b = stock(100, 60, 20);
  const o::BlockBox r = o::block_box(b, kTol);
  CAD_CHECK(box_is(r, {0, 0, 0}, {100, 60, 20}));
  CAD_CHECK(faces_fit(b, r));
  // make_stock's faces: 0 top, 1 bottom, 2 side[-Y], 3 side[+X], 4 side[+Y], 5 side[-X].
  CAD_CHECK(r.face == (std::array<std::uint32_t, 6>{5, 3, 2, 4, 1, 0}));
}

CAD_TEST(a_face_milled_stock) {
  {  // 1 mm off the top: the boolean's body, whatever order its faces are in
    const o::FaceMillResult fm = o::face_mill(stock(100, 60, 20), m::Vec3{0, 0, 1}, 1.0, kTol);
    CAD_REQUIRE(fm.error == o::FaceMillError::none);
    const o::BlockBox r = o::block_box(fm.body, kTol);
    CAD_CHECK(box_is(r, {0, 0, 0}, {100, 60, 19}));
    CAD_CHECK(faces_fit(fm.body, r));
    // The floor of the mill is the +Z face.
    CAD_REQUIRE(fm.floor.size() == 1u);
    CAD_CHECK(r.face[5] == fm.floor[0]);
  }
  {  // 2.5 mm off the -X side
    const o::FaceMillResult fm = o::face_mill(stock(100, 60, 20), m::Vec3{-1, 0, 0}, 2.5, kTol);
    CAD_REQUIRE(fm.error == o::FaceMillError::none);
    const o::BlockBox r = o::block_box(fm.body, kTol);
    CAD_CHECK(box_is(r, {2.5, 0, 0}, {100, 60, 20}));
    CAD_CHECK(faces_fit(fm.body, r));
    CAD_REQUIRE(fm.floor.size() == 1u);
    CAD_CHECK(r.face[0] == fm.floor[0]);
  }
}

CAD_TEST(an_extruded_rect_on_each_plane) {
  const std::vector<std::array<double, 2>> rect = {{10, 20}, {50, 20}, {50, 45}, {10, 45}};
  {  // XY at z = 3, 7 high
    const o::ExtrudeResult e = o::extrude_polygon(rect, 2, 3.0, 7.0, kTol);
    CAD_REQUIRE(e.error == o::ExtrudeError::none);
    const o::BlockBox r = o::block_box(e.body, kTol);
    CAD_CHECK(box_is(r, {10, 20, 3}, {50, 45, 10}) && faces_fit(e.body, r));
    CAD_CHECK(r.face[5] == o::kExtrudeEnd && r.face[4] == o::kExtrudeStart);
  }
  {  // XZ at y = -4: (u, v) = (x, z)
    const o::ExtrudeResult e = o::extrude_polygon(rect, 1, -4.0, 7.0, kTol);
    CAD_REQUIRE(e.error == o::ExtrudeError::none);
    const o::BlockBox r = o::block_box(e.body, kTol);
    CAD_CHECK(box_is(r, {10, -4, 20}, {50, 3, 45}) && faces_fit(e.body, r));
    CAD_CHECK(r.face[3] == o::kExtrudeEnd && r.face[2] == o::kExtrudeStart);
  }
  {  // YZ at x = 0: (u, v) = (y, z)
    const o::ExtrudeResult e = o::extrude_polygon(rect, 0, 0.0, 7.0, kTol);
    CAD_REQUIRE(e.error == o::ExtrudeError::none);
    const o::BlockBox r = o::block_box(e.body, kTol);
    CAD_CHECK(box_is(r, {0, 10, 20}, {7, 50, 45}) && faces_fit(e.body, r));
    CAD_CHECK(r.face[1] == o::kExtrudeEnd && r.face[0] == o::kExtrudeStart);
  }
}

CAD_TEST(dead_entities_are_ignored) {
  t::Body b = stock(10, 20, 30);
  // A dead vertex far outside, a dead face with no surface, before nothing and after everything.
  t::Vertex dv;
  dv.point = m::Point3{500, 500, 500};
  dv.alive = false;
  b.vertices.push_back(dv);
  t::Face df;
  df.alive = false;
  b.faces.push_back(df);
  const o::BlockBox r = o::block_box(b, kTol);
  CAD_CHECK(box_is(r, {0, 0, 0}, {10, 20, 30}) && faces_fit(b, r));
  // The same two alive: a ninth vertex, a seventh face.
  t::Body c = stock(10, 20, 30);
  dv.alive = true;
  c.vertices.push_back(dv);
  CAD_CHECK(refused(c));
  t::Body d = stock(10, 20, 30);
  d.faces.push_back(d.faces[0]);
  CAD_CHECK(refused(d));
  // A block with a dead face among the six is a block of five faces.
  t::Body e = stock(10, 20, 30);
  e.faces[3].alive = false;
  CAD_CHECK(refused(e));
  t::Body f = stock(10, 20, 30);
  f.vertices[6].alive = false;
  CAD_CHECK(refused(f));
}

CAD_TEST(bodies_that_are_no_block) {
  CAD_CHECK(refused(t::Body{}));
  {  // a triangle prism: 5 faces, 6 vertices
    const std::vector<std::array<double, 2>> tri = {{0, 0}, {10, 0}, {0, 10}};
    const o::ExtrudeResult e = o::extrude_polygon(tri, 2, 0.0, 5.0, kTol);
    CAD_REQUIRE(e.error == o::ExtrudeError::none);
    CAD_CHECK(refused(e.body));
  }
  {  // an L: every face axis-aligned, but 8 faces and 12 vertices
    const std::vector<std::array<double, 2>> ell = {{0, 0}, {30, 0}, {30, 10}, {10, 10}, {10, 30}, {0, 30}};
    const o::ExtrudeResult e = o::extrude_polygon(ell, 2, 0.0, 5.0, kTol);
    CAD_REQUIRE(e.error == o::ExtrudeError::none);
    CAD_CHECK(refused(e.body));
  }
  {  // a cylinder
    const o::CylinderSolidBuild c = o::make_cylinder_solid(cad::geom::Plane{}, 0, 0, 5, 10, kTol);
    CAD_REQUIRE(c.error == o::CylinderSolidError::none);
    CAD_CHECK(refused(c.body));
  }
  {  // a block turned 45 degrees about Z: 6 planes, 8 vertices, four normals off the axes
    const std::vector<std::array<double, 2>> diamond = {{10, 0}, {20, 10}, {10, 20}, {0, 10}};
    const o::ExtrudeResult e = o::extrude_polygon(diamond, 2, 0.0, 5.0, kTol);
    CAD_REQUIRE(e.error == o::ExtrudeError::none);
    CAD_CHECK(refused(e.body));
  }
  {  // a sheared block: the top is shifted 3 along X, so four vertices are off the box's corners
    const std::vector<m::Point3> base = {{0, 0, 0}, {10, 0, 0}, {10, 10, 0}, {0, 10, 0}};
    const o::PrismBuild p = o::make_prism(base, m::Vec3{3, 0, 10}, kTol);
    CAD_REQUIRE(p.error == o::PrismError::none);
    CAD_CHECK(refused(p.body));
  }
  {  // a stock with a round pocket: the six faces are still there, and two more
    const o::RecessOpResult h = o::round_hole(stock(100, 60, 20), m::Vec3{0, 0, 1}, {50, 30}, 10.0, 5.0, kTol);
    CAD_REQUIRE(h.error == o::RecessOpError::none);
    CAD_CHECK(refused(h.body));
  }
}

CAD_TEST(a_block_with_something_moved) {
  {  // one vertex pulled in: it is at no corner of the box
    t::Body b = stock(10, 20, 30);
    for (t::Vertex& v : b.vertices)
      if (v.point.x > 5 && v.point.y > 10 && v.point.z > 15) v.point.x = 9.0;
    CAD_CHECK(refused(b));
  }
  {  // two vertices at the same corner
    t::Body b = stock(10, 20, 30);
    b.vertices[1].point = b.vertices[0].point;
    CAD_CHECK(refused(b));
  }
  {  // a plane away from its side of the box
    t::Body b = stock(10, 20, 30);
    b.planes[b.faces[0].surface.index].origin.z = 29.0;
    CAD_CHECK(refused(b));
  }
  {  // a face turned round: two faces now point down and none up
    t::Body b = stock(10, 20, 30);
    b.faces[0].reversed = !b.faces[0].reversed;
    CAD_CHECK(refused(b));
  }
  {  // both ends turned round AND their planes swapped: again one face a side, so a block
    t::Body b = stock(10, 20, 30);
    b.faces[0].reversed = !b.faces[0].reversed;
    b.faces[1].reversed = !b.faces[1].reversed;
    const std::uint32_t i0 = b.faces[0].surface.index;
    const std::uint32_t i1 = b.faces[1].surface.index;
    const double z0 = b.planes[i0].origin.z;
    b.planes[i0].origin.z = b.planes[i1].origin.z;
    b.planes[i1].origin.z = z0;
    const o::BlockBox r = o::block_box(b, kTol);
    CAD_CHECK(r.error == E::none && r.face[5] == 1u && r.face[4] == 0u);
  }
  {  // a normal slightly off the axis, either way
    t::Body b = stock(10, 20, 30);
    b.planes[b.faces[2].surface.index].normal.x = 1e-9;
    CAD_CHECK(refused(b));
    t::Body c = stock(10, 20, 30);
    c.planes[c.faces[2].surface.index].normal.z = -1e-9;
    CAD_CHECK(refused(c));
  }
  {  // the top turned round and its plane put at the bottom: two faces on -Z, none on +Z
    t::Body b = stock(10, 20, 30);
    b.faces[0].reversed = !b.faces[0].reversed;
    b.planes[b.faces[0].surface.index].origin.z = 0.0;
    CAD_CHECK(refused(b));
  }
  {  // a normal that is not a unit vector
    t::Body b = stock(10, 20, 30);
    m::Vec3& n = b.planes[b.faces[0].surface.index].normal;
    n = m::Vec3{n.x * 2, n.y * 2, n.z * 2};
    CAD_CHECK(refused(b));
  }
  {  // a face that is no plane, and a plane index out of range
    t::Body b = stock(10, 20, 30);
    b.faces[4].surface.kind = t::SurfaceKind::cylinder;
    CAD_CHECK(refused(b));
    t::Body c = stock(10, 20, 30);
    c.faces[4].surface.index = static_cast<std::uint32_t>(c.planes.size());
    CAD_CHECK(refused(c));
  }
}

CAD_TEST(the_tolerance) {
  {  // a vertex 0.5 tol inside its corner still counts; the box is the vertices' own
    t::Body b = stock(10, 20, 30);
    for (t::Vertex& v : b.vertices)
      if (v.point.x > 5 && v.point.y > 10 && v.point.z > 15) v.point.y = 20.0 - 0.5e-3;
    CAD_CHECK(o::block_box(b, 1e-3).error == E::none);
    CAD_CHECK(refused(b, 1e-4));
  }
  {  // a plane 0.5 tol off its side still counts
    t::Body b = stock(10, 20, 30);
    b.planes[b.faces[0].surface.index].origin.z = 30.0 + 0.5e-3;
    CAD_CHECK(o::block_box(b, 1e-3).error == E::none);
    CAD_CHECK(refused(b, 1e-4));
  }
  {  // thinner than 2 tol along one axis: lo and hi could not be told apart
    const t::Body b = stock(10, 20, 30);
    CAD_CHECK(o::block_box(b, 4.9).error == E::none);    // 10 > 9.8
    CAD_CHECK(refused(b, 5.0));                          // 10 > 10 is false
    CAD_CHECK(refused(b, 6.0));
  }
  // A bad tolerance is reported before the body is looked at.
  const t::Body b = stock(10, 20, 30);
  CAD_CHECK(o::block_box(b, 0.0).error == E::bad_tolerance && o::block_box(b, -1.0).error == E::bad_tolerance);
  CAD_CHECK(o::block_box(b, std::numeric_limits<double>::quiet_NaN()).error == E::bad_tolerance);
  CAD_CHECK(o::block_box(b, std::numeric_limits<double>::infinity()).error == E::bad_tolerance);
  CAD_CHECK(o::block_box(t::Body{}, 0.0).error == E::bad_tolerance);
}
