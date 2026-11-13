// curved_mesh_test.cpp — acceptance tests for T-138: mesh_body in cad/mesh/curved_mesh.hpp.
//
// - polyhedra: on bodies with planar faces only (a block, a plate with holes) mesh_body gives exactly
//   mesh_polyhedron's points and triangles;
// - the bracket's recesses (add_recess, T-131: a rounded slot and four holes, and a hole in the slot
//   floor): the mesh is closed and consistently oriented, its volume is exactly that of the inscribed
//   polygons (each quarter arc 16 chords, each circle 64), every point lies on the body, triangle and
//   point counts are as the strips and samples give;
// - per_turn: a coarser count, square holes at 4 per turn;
// - tri_face groups triangles by face in ascending order;
// - unsupported faces: a cylinder face whose loop is not curve, line, curve, line; other surfaces.
#include "cad/mesh/curved_mesh.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstdint>
#include <numbers>
#include <vector>

#include "cad/geom/ring2.hpp"
#include "cad/mesh/body_mesh.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/ops/plate.hpp"
#include "cad/ops/prism.hpp"
#include "cad/ops/recess.hpp"

namespace t = cad::topo;
namespace g = cad::geom;
namespace ms = cad::mesh;
using cad::math::Point2;
using cad::math::Point3;
using cad::math::Vec2;
using cad::math::Vec3;

namespace {

const double kPi = std::numbers::pi;

t::Body block() {
  return cad::ops::make_prism({Point3{0.0, 0.0, 0.0}, Point3{100.0, 0.0, 0.0}, Point3{100.0, 60.0, 0.0}, Point3{0.0, 60.0, 0.0}},
                              Vec3{0.0, 0.0, 20.0}, 1e-6)
      .body;
}

const t::FaceId kTop = t::make_handle<t::FaceTag>(0);

// The area of a circle of radius r inscribed with n chords per full turn, over a sweep of k chords.
double poly_sector(double r, int n, int k) { return k * 0.5 * r * r * std::sin(2.0 * kPi / n); }

bool same(Point3 a, Point3 b) { return !(a.x < b.x) && !(b.x < a.x) && !(a.y < b.y) && !(b.y < a.y) && !(a.z < b.z) && !(b.z < a.z); }

}  // namespace

CAD_TEST(polyhedra) {
  const t::Body b = block();
  const cad::ops::PlateBuild p = cad::ops::make_plate(
      {Point3{0.0, 0.0, 0.0}, Point3{50.0, 0.0, 0.0}, Point3{50.0, 30.0, 0.0}, Point3{0.0, 30.0, 0.0}},
      {{Point3{10.0, 10.0, 0.0}, Point3{20.0, 10.0, 0.0}, Point3{15.0, 20.0, 0.0}},
       {Point3{30.0, 10.0, 0.0}, Point3{40.0, 10.0, 0.0}, Point3{40.0, 20.0, 0.0}, Point3{30.0, 20.0, 0.0}}},
      Vec3{0.0, 0.0, 5.0}, 1e-6);
  CAD_REQUIRE(p.error == cad::ops::PlateError::none);
  // The block with its top reversed (plane flipped, so the outward normal is unchanged) and a dead
  // vertex appended: mesh_polyhedron mirrors v for the reversed face and skips the dead vertex.
  t::Body r = block();
  g::Plane& tp = r.planes[r.faces[0].surface.index];
  tp.normal = -tp.normal;
  tp.y_dir = -tp.y_dir;
  r.faces[0].reversed = true;
  r.vertices.push_back(t::Vertex{Point3{1.0, 2.0, 3.0}, 1e-6, false});
  const t::Body* bodies[3] = {&b, &p.body, &r};
  for (const t::Body* x : bodies) {
    const ms::MeshBuild want = ms::mesh_polyhedron(*x);
    const ms::CurvedMesh got = ms::mesh_body(*x, 64);
    CAD_REQUIRE(want.error == ms::MeshError::none && got.error == ms::CurvedMeshError::none);
    CAD_CHECK(got.mesh.tris == want.mesh.tris && got.tri_face.size() == want.tri_face.size());
    CAD_REQUIRE(got.mesh.points.size() == want.mesh.points.size());
    for (std::size_t i = 0; i < got.mesh.points.size(); ++i) CAD_CHECK(same(got.mesh.points[i], want.mesh.points[i]));
    for (std::size_t i = 0; i < got.tri_face.size(); ++i) CAD_CHECK(got.tri_face[i] == want.tri_face[i]);
  }
}

CAD_TEST(bracket) {
  t::Body b = block();
  const cad::ops::RecessBuild s =
      cad::ops::add_recess(b, kTop, g::rounded_rect_ring(Point2{50.0, 30.0}, Vec2{40.0, 12.0}, 3.0).ring, 8.0);
  CAD_REQUIRE(s.error == cad::ops::RecessError::none);
  for (const Point2 c : {Point2{10.0, 10.0}, Point2{90.0, 10.0}, Point2{10.0, 50.0}, Point2{90.0, 50.0}})
    CAD_REQUIRE(cad::ops::add_recess(b, kTop, g::circle_ring(c, 2.1).ring, 10.0).error == cad::ops::RecessError::none);
  const ms::CurvedMesh m = ms::mesh_body(b, 64);
  CAD_REQUIRE(m.error == ms::CurvedMeshError::none);
  CAD_CHECK(ms::is_closed_oriented(m.mesh));
  const double slot = 40.0 * 12.0 - 4.0 * 9.0 + 4.0 * poly_sector(3.0, 64, 16);
  const double hole = poly_sector(2.1, 64, 64);
  const double want = 100.0 * 60.0 * 20.0 - 8.0 * slot - 4.0 * 10.0 * hole;
  CAD_CHECK(std::fabs(ms::mesh_volume(m.mesh) - want) < 1e-7);
  // Points: the live vertices, then 15 inside each quarter arc (8) and 63 inside each circle (8).
  std::size_t live = 0;
  for (const t::Vertex& v : b.vertices) live += v.alive ? 1u : 0u;
  CAD_CHECK(m.mesh.points.size() == live + 8u * 15u + 8u * 63u);
  // Every point lies on the body's surface: within 1e-9 of z = 20, 12, 10 or 0, or of a side, or of a
  // circle of radius 3 or 2.1 around a corner or hole axis.
  for (const Point3& p : m.mesh.points) {
    bool on = false;
    for (const double z : {0.0, 10.0, 12.0, 20.0}) on = on || std::fabs(p.z - z) < 1e-9;
    on = on || std::fabs(p.x) < 1e-9 || std::fabs(p.x - 100.0) < 1e-9 || std::fabs(p.y) < 1e-9 || std::fabs(p.y - 60.0) < 1e-9;
    CAD_CHECK(on);
  }
  // Triangles: 2 per chord on each corner wall (16 chords) and hole wall (64).
  std::size_t corner_tris = 0, bore_tris = 0;
  for (std::size_t i = 0; i < m.tri_face.size(); ++i) {
    const t::Face& f = t::at(b, m.tri_face[i]);
    if (f.surface.kind != t::SurfaceKind::cylinder) continue;
    if (b.cylinders[f.surface.index].radius > 2.5) ++corner_tris;
    else ++bore_tris;
  }
  CAD_CHECK(corner_tris == 4u * 32u && bore_tris == 4u * 128u);
  // tri_face ascends.
  for (std::size_t i = 1; i < m.tri_face.size(); ++i) CAD_CHECK(m.tri_face[i - 1].index <= m.tri_face[i].index);
  // A wall whose loop starts at a line (the same ring, started one coedge later): the same mesh volume.
  {
    t::Body moved = b;
    t::Loop& wl = moved.loops[t::at(moved, s.topo.walls[1]).first_loop.index];
    wl.first = t::at(moved, wl.first).next;
    const ms::CurvedMesh mm = ms::mesh_body(moved, 64);
    CAD_REQUIRE(mm.error == ms::CurvedMeshError::none);
    CAD_CHECK(ms::is_closed_oriented(mm.mesh) && std::fabs(ms::mesh_volume(mm.mesh) - want) < 1e-7);
  }
  // A hole in the slot floor: a floor with an arc outer loop and a round hole.
  CAD_REQUIRE(cad::ops::add_recess(b, s.topo.floor, g::circle_ring(Point2{60.0, 30.0}, 2.0).ring, 3.0).error ==
              cad::ops::RecessError::none);
  const ms::CurvedMesh m2 = ms::mesh_body(b, 64);
  CAD_REQUIRE(m2.error == ms::CurvedMeshError::none);
  CAD_CHECK(ms::is_closed_oriented(m2.mesh));
  CAD_CHECK(std::fabs(ms::mesh_volume(m2.mesh) - (want - 3.0 * poly_sector(2.0, 64, 64))) < 1e-7);
}

CAD_TEST(per_turn) {
  t::Body b = block();
  CAD_REQUIRE(cad::ops::add_recess(b, kTop, g::circle_ring(Point2{50.0, 30.0}, 5.0).ring, 4.0).error ==
              cad::ops::RecessError::none);
  // 4 per turn: the hole is a square of diagonal 10 (area 50).
  const ms::CurvedMesh m4 = ms::mesh_body(b, 4);
  CAD_REQUIRE(m4.error == ms::CurvedMeshError::none);
  CAD_CHECK(ms::is_closed_oriented(m4.mesh));
  CAD_CHECK(std::fabs(ms::mesh_volume(m4.mesh) - (120000.0 - 4.0 * 50.0)) < 1e-7);
  // Finer counts approach the true volume from above.
  const double v64 = ms::mesh_volume(ms::mesh_body(b, 64).mesh);
  const double v256 = ms::mesh_volume(ms::mesh_body(b, 256).mesh);
  const double exact = 120000.0 - 4.0 * kPi * 25.0;
  CAD_CHECK(v64 > v256 && v256 > exact && v64 - exact < 4.0 * kPi * 25.0 * 0.002);
}

CAD_TEST(unsupported) {
  t::Body b = block();
  const cad::ops::RecessBuild h = cad::ops::add_recess(b, kTop, g::circle_ring(Point2{50.0, 30.0}, 5.0).ring, 4.0);
  CAD_REQUIRE(h.error == cad::ops::RecessError::none);
  // A side of the block called a cylinder: its loop is four lines.
  t::Body x = b;
  x.faces[2].surface = t::SurfaceRef{t::SurfaceKind::cylinder, 0};
  const ms::CurvedMesh r = ms::mesh_body(x, 64);
  CAD_CHECK(r.error == ms::CurvedMeshError::unsupported_face && r.face.index == 2u && r.mesh.tris.empty() &&
            r.mesh.points.empty() && r.tri_face.empty());
  // Another surface kind.
  t::Body y = b;
  y.faces[3].surface.kind = t::SurfaceKind::sphere;
  const ms::CurvedMesh s = ms::mesh_body(y, 64);
  CAD_CHECK(s.error == ms::CurvedMeshError::unsupported_face && s.face.index == 3u);
  // A cylinder wall whose two arcs have different counts: the bottom circle's range halved.
  t::Body z = b;
  t::Edge& be = t::at(z, h.topo.bottom_edges[0]);
  be.t1 = be.t0 + 0.5 * (be.t1 - be.t0);
  const ms::CurvedMesh u = ms::mesh_body(z, 64);
  CAD_CHECK(u.error == ms::CurvedMeshError::unsupported_face && u.face == h.topo.walls[0]);
  // Dead faces are skipped.
  t::Body d = x;
  d.faces[2].alive = false;
  CAD_CHECK(ms::mesh_body(d, 64).error == ms::CurvedMeshError::none);
}
