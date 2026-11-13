// build_test.cpp — acceptance tests for T-108: build_body in cad/topo/build.hpp.
//
// - a tetrahedron: every record field, exactly (the fixed creation order);
// - a cube of quads and a plate with a through hole (hole rings): valid topology, counts, genus, and
//   with planes and lines added, valid geometry and the right volume;
// - closed triangle meshes (from mesh_polyhedron of prisms and plates) turned back into bodies;
// - every error, in the documented order, with the face, ring, edge or point it names; an empty body on
//   error.
#include "cad/topo/build.hpp"
#include "cad_test.hpp"

#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <vector>

#include "cad/geom/line.hpp"
#include "cad/geom/plane.hpp"
#include "cad/math/vec3.hpp"
#include "cad/mesh/body_mesh.hpp"
#include "cad/ops/prism.hpp"
#include "cad/ops/through_hole.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"
#include "cad/topo/volume.hpp"

namespace t = cad::topo;
using cad::math::Point3;
using cad::math::Vec3;
using E = t::BuildError;
using Ring = std::vector<std::uint32_t>;

namespace {

const double kTol = 1e-7;

bool same(double a, double b) { return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b); }

t::FaceRings face(std::vector<Ring> rings) { return t::FaceRings{std::move(rings)}; }

// Newell normal of a loop's ring: outward for an anticlockwise outer ring.
Vec3 newell(const t::Body& b, t::LoopId l) {
  Vec3 n{0, 0, 0};
  const t::CoedgeId c0 = t::at(b, l).first;
  t::CoedgeId c = c0;
  do {
    const Point3 p = t::at(b, t::start(b, c)).point;
    const Point3 q = t::at(b, t::end(b, c)).point;
    n.x += (p.y - q.y) * (p.z + q.z);
    n.y += (p.z - q.z) * (p.x + q.x);
    n.z += (p.x - q.x) * (p.y + q.y);
    c = t::at(b, c).next;
  } while (c != c0);
  return n;
}

void add_geometry(t::Body& b) {
  for (std::size_t f = 0; f < b.faces.size(); ++f) {
    const t::LoopId l = b.faces[f].first_loop;
    const t::CoedgeId c = t::at(b, l).first;
    const Point3 o = t::at(b, t::start(b, c)).point;
    const Point3 o2 = t::at(b, t::end(b, c)).point;
    b.faces[f].surface = t::add_surface(b, *cad::geom::make_plane(o, newell(b, l), o2 - o, 0.0));
  }
  for (t::Edge& e : b.edges) {
    const Point3 a = t::at(b, e.v0).point;
    const Point3 z = t::at(b, e.v1).point;
    e.curve = t::add_curve(b, *cad::geom::line_through(a, z, 0.0));
    e.t0 = 0.0;
    e.t1 = cad::math::length(z - a);
  }
}

bool empty_body(const t::Body& b) {
  return b.vertices.empty() && b.edges.empty() && b.coedges.empty() && b.loops.empty() && b.faces.empty() &&
         b.shells.empty() && b.lumps.empty();
}

bool fails(const std::vector<Point3>& pts, const std::vector<t::FaceRings>& faces, E e, std::uint32_t f,
           std::uint32_t r, std::array<std::uint32_t, 2> edge, std::uint32_t point, double tol = kTol) {
  const t::BodyBuild bb = t::build_body(pts, faces, tol);
  return bb.error == e && bb.face == f && bb.ring == r && bb.edge == edge && bb.point == point && empty_body(bb.body);
}

const std::vector<Point3> kCubePts{{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}, {0, 0, 1}, {1, 0, 1}, {1, 1, 1}, {0, 1, 1}};
// Outward-anticlockwise quads.
const std::vector<t::FaceRings> kCube{face({{0, 3, 2, 1}}), face({{4, 5, 6, 7}}), face({{0, 1, 5, 4}}),
                                      face({{1, 2, 6, 5}}), face({{2, 3, 7, 6}}), face({{3, 0, 4, 7}})};

const std::vector<Point3> kTetPts{{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
const std::vector<t::FaceRings> kTet{face({{0, 2, 1}}), face({{0, 1, 3}}), face({{1, 2, 3}}), face({{2, 0, 3}})};

}  // namespace

CAD_TEST(tetrahedron_records) {
  const t::BodyBuild bb = t::build_body(kTetPts, kTet, kTol);
  CAD_REQUIRE(bb.error == E::none);
  const t::Body& b = bb.body;
  CAD_CHECK(t::check_topology(b).empty());
  CAD_CHECK(same(b.tol, kTol));
  CAD_REQUIRE(b.vertices.size() == 4u && b.edges.size() == 6u && b.coedges.size() == 12u && b.loops.size() == 4u &&
              b.faces.size() == 4u && b.shells.size() == 1u && b.lumps.size() == 1u);
  for (std::size_t v = 0; v < 4; ++v) {
    CAD_CHECK(same(b.vertices[v].tol, kTol) && b.vertices[v].alive);
    CAD_CHECK(same(b.vertices[v].point.x, kTetPts[v].x) && same(b.vertices[v].point.y, kTetPts[v].y) &&
              same(b.vertices[v].point.z, kTetPts[v].z));
  }
  CAD_CHECK(b.first_lump.index == 0u && b.lumps[0].first_shell.index == 0u && !b.lumps[0].next.valid());
  CAD_CHECK(b.shells[0].lump.index == 0u && b.shells[0].first_face.index == 0u && !b.shells[0].next.valid());
  // Faces in input order, chained; one loop each; coedges 3f .. 3f+2 in ring order.
  for (std::uint32_t f = 0; f < 4; ++f) {
    CAD_CHECK(b.faces[f].shell.index == 0u && b.faces[f].first_loop.index == f && !b.faces[f].reversed);
    CAD_CHECK(b.faces[f].surface.kind == t::SurfaceKind::none);
    CAD_CHECK(f < 3 ? b.faces[f].next.index == f + 1 : !b.faces[f].next.valid());
    CAD_CHECK(b.loops[f].face.index == f && b.loops[f].first.index == 3 * f && !b.loops[f].next.valid() &&
              !b.loops[f].vertex.valid());
    for (std::uint32_t k = 0; k < 3; ++k) {
      const t::Coedge& c = b.coedges[3 * f + k];
      CAD_CHECK(c.loop.index == f && c.next.index == 3 * f + (k + 1) % 3 && c.prev.index == 3 * f + (k + 2) % 3);
    }
  }
  // Edges at first use, v0 -> v1 as first used: (0,2) (2,1) (1,0) (1,3) (3,0) (2,3).
  const std::vector<std::array<std::uint32_t, 2>> want_edges{{0, 2}, {2, 1}, {1, 0}, {1, 3}, {3, 0}, {2, 3}};
  const std::vector<std::uint32_t> want_first{0, 1, 2, 4, 5, 7};
  for (std::size_t e = 0; e < 6; ++e) {
    CAD_CHECK(b.edges[e].v0.index == want_edges[e][0] && b.edges[e].v1.index == want_edges[e][1]);
    CAD_CHECK(b.edges[e].coedge.index == want_first[e] && same(b.edges[e].tol, kTol));
    CAD_CHECK(b.edges[e].curve.kind == t::CurveKind::none);
  }
  // Coedge -> edge, reversed, partner.
  const std::vector<std::uint32_t> edge_of{0, 1, 2, 2, 3, 4, 1, 5, 3, 0, 4, 5};
  const std::vector<bool> rev{false, false, false, true, false, false, true, false, true, true, true, true};
  const std::vector<std::uint32_t> partner{9, 6, 3, 2, 8, 10, 1, 11, 4, 0, 5, 7};
  for (std::uint32_t c = 0; c < 12; ++c) {
    CAD_CHECK(b.coedges[c].edge.index == edge_of[c] && b.coedges[c].reversed == rev[c] &&
              b.coedges[c].partner.index == partner[c]);
  }
}

CAD_TEST(cube_and_plate_are_valid) {
  {
    t::BodyBuild bb = t::build_body(kCubePts, kCube, kTol);
    CAD_REQUIRE(bb.error == E::none);
    CAD_CHECK(t::check_topology(bb.body).empty());
    CAD_CHECK(bb.body.vertices.size() == 8u && bb.body.edges.size() == 12u && bb.body.faces.size() == 6u);
    add_geometry(bb.body);
    CAD_CHECK(t::check_geometry(bb.body).empty());
    const std::optional<double> vol = t::polyhedron_volume(bb.body);
    CAD_CHECK(vol.has_value() && std::fabs(*vol - 1.0) < 1e-12);
  }
  {
    // A 4 x 4 x 1 plate with a 2 x 2 square hole: the top and bottom have a hole ring each (clockwise
    // about the outward normal), and four inner side faces.
    std::vector<Point3> p;
    for (double z : {0.0, 1.0}) {
      for (const auto& xy : {std::array<double, 2>{0, 0}, {4, 0}, {4, 4}, {0, 4}, {1, 1}, {3, 1}, {3, 3}, {1, 3}})
        p.push_back(Point3{xy[0], xy[1], z});
    }
    // Bottom ids 0..7, top ids 8..15.
    const std::vector<t::FaceRings> faces{
        face({{8, 9, 10, 11}, {12, 15, 14, 13}}),  // top: outer anticlockwise from +z, hole clockwise
        face({{0, 3, 2, 1}, {4, 5, 6, 7}}),        // bottom: seen from -z
        face({{0, 1, 9, 8}}), face({{1, 2, 10, 9}}), face({{2, 3, 11, 10}}), face({{3, 0, 8, 11}}),
        face({{4, 12, 13, 5}}), face({{5, 13, 14, 6}}), face({{6, 14, 15, 7}}), face({{7, 15, 12, 4}})};
    t::BodyBuild bb = t::build_body(p, faces, kTol);
    CAD_REQUIRE(bb.error == E::none);
    CAD_CHECK(t::check_topology(bb.body).empty());
    CAD_CHECK(bb.body.loops.size() == 12u && bb.body.edges.size() == 24u);
    add_geometry(bb.body);
    CAD_CHECK(t::check_geometry(bb.body).empty());
    const std::optional<double> vol = t::polyhedron_volume(bb.body);
    CAD_CHECK(vol.has_value() && std::fabs(*vol - 12.0) < 1e-12);
  }
}

CAD_TEST(meshes_back_to_bodies) {
  // Closed triangle meshes of prisms and of a plate with holes become valid bodies with the mesh's
  // counts: V = points, F = triangles, E = 3F / 2.
  std::vector<cad::mesh::TriMesh> meshes;
  {
    const std::vector<Point3> base{{0, 0, 0}, {7, 0, 0}, {9, 4, 0}, {3, 6, 0}, {-1, 3, 0}};
    const cad::ops::PrismBuild pb = cad::ops::make_prism(base, Vec3{0.5, -0.25, 3}, kTol);
    CAD_REQUIRE(pb.error == cad::ops::PrismError::none);
    const cad::mesh::MeshBuild mb = cad::mesh::mesh_polyhedron(pb.body);
    CAD_REQUIRE(mb.error == cad::mesh::MeshError::none);
    meshes.push_back(mb.mesh);
  }
  {
    const std::vector<Point3> base{{0, 0, 0}, {10, 0, 0}, {10, 10, 0}, {0, 10, 0}};
    cad::ops::PrismBuild pb = cad::ops::make_prism(base, Vec3{0, 0, 2}, kTol);
    CAD_REQUIRE(pb.error == cad::ops::PrismError::none);
    t::Body b = pb.body;
    const std::vector<Point3> hole{{2, 2, 2}, {4, 2, 2}, {4, 4, 2}, {2, 4, 2}};
    CAD_REQUIRE(cad::ops::add_through_hole(b, t::FaceId{0}, t::FaceId{1}, hole, Vec3{0, 0, -2}).has_value());
    add_geometry(b);
    const cad::mesh::MeshBuild mb = cad::mesh::mesh_polyhedron(b);
    CAD_REQUIRE(mb.error == cad::mesh::MeshError::none);
    meshes.push_back(mb.mesh);
  }
  for (const cad::mesh::TriMesh& m : meshes) {
    std::vector<t::FaceRings> faces;
    for (const auto& tri : m.tris) faces.push_back(face({{tri[0], tri[1], tri[2]}}));
    t::BodyBuild bb = t::build_body(m.points, faces, kTol);
    CAD_REQUIRE(bb.error == E::none);
    CAD_CHECK(t::check_topology(bb.body).empty());
    CAD_CHECK(bb.body.vertices.size() == m.points.size() && bb.body.faces.size() == m.tris.size() &&
              2 * bb.body.edges.size() == 3 * m.tris.size());
    add_geometry(bb.body);
    CAD_CHECK(t::check_geometry(bb.body).empty());
  }
}

CAD_TEST(errors) {
  const double nan = std::nan("");
  CAD_CHECK(fails(kTetPts, kTet, E::bad_tolerance, 0, 0, {0, 0}, 0, 0.0));
  CAD_CHECK(fails(kTetPts, kTet, E::bad_tolerance, 0, 0, {0, 0}, 0, nan));
  CAD_CHECK(fails(kTetPts, kTet, E::bad_tolerance, 0, 0, {0, 0}, 0, std::numeric_limits<double>::infinity()));
  CAD_CHECK(fails(kTetPts, kTet, E::bad_tolerance, 0, 0, {0, 0}, 0, -1e-7));
  CAD_CHECK(fails(kTetPts, {}, E::no_faces, 0, 0, {0, 0}, 0));
  CAD_CHECK(fails(kTetPts, {kTet[0], face({}), kTet[2]}, E::no_rings, 1, 0, {0, 0}, 0));
  CAD_CHECK(fails(kTetPts, {kTet[0], face({{0, 1, 3}, {1, 2}})}, E::short_ring, 1, 1, {0, 0}, 0));
  CAD_CHECK(fails(kTetPts, {kTet[0], kTet[1], face({{1, 2, 9}})}, E::bad_index, 2, 0, {0, 0}, 9));
  CAD_CHECK(fails(kTetPts, {kTet[0], face({{0, 1, 3, 1}})}, E::repeated_vertex, 1, 0, {0, 0}, 1));
  CAD_CHECK(fails(kTetPts, {kTet[0], face({{0, 1, 1, 3}})}, E::repeated_vertex, 1, 0, {0, 0}, 1));
  // Ring checks for every face come before edge checks: face 1 uses an edge in the same direction as
  // face 0, and face 2 has a short ring.
  CAD_CHECK(fails(kTetPts, {kTet[0], kTet[0], face({{0, 1}})}, E::short_ring, 2, 0, {0, 0}, 0));
  // An edge used twice in the same direction: at its second use.
  CAD_CHECK(fails(kTetPts, {kTet[0], kTet[1], face({{2, 1, 3}}), kTet[3]}, E::same_direction, 2, 0, {2, 1}, 0));
  // An edge used once (a missing face): the first such edge in order of first use, at that use.
  CAD_CHECK(fails(kTetPts, {kTet[0], kTet[1], kTet[2]}, E::unpaired, 0, 0, {0, 2}, 0));
  // A point no ring uses.
  std::vector<Point3> extra = kTetPts;
  extra.push_back(Point3{5, 5, 5});
  CAD_CHECK(fails(extra, kTet, E::unused_point, 0, 0, {0, 0}, 4));
  // Two separate tetrahedra: not connected through edges; the first face not reached from face 0.
  std::vector<Point3> two = kTetPts;
  for (const Point3& p : kTetPts) two.push_back(Point3{p.x + 5, p.y, p.z});
  std::vector<t::FaceRings> faces = kTet;
  for (const t::FaceRings& f : kTet) {
    Ring r = f.rings[0];
    for (std::uint32_t& v : r) v += 4;
    faces.push_back(face({r}));
  }
  CAD_CHECK(fails(two, faces, E::not_connected, 4, 0, {0, 0}, 0));
  // Same, with the second tetrahedron's faces first in the list.
  std::vector<t::FaceRings> swapped(faces.begin() + 4, faces.end());
  swapped.insert(swapped.end(), faces.begin(), faces.begin() + 4);
  CAD_CHECK(fails(two, swapped, E::not_connected, 4, 0, {0, 0}, 0));
}
