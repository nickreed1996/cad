// body_mesh_holes_test.cpp — acceptance tests for T-091: cad::mesh::mesh_polyhedron in
// cad/mesh/body_mesh.hpp meshes faces with holes (loops projected, joined by bridge_holes, ear-clipped).
//
// Bodies: rectangular plates with rectangular through holes. The fixture builds each plate with its
// top and bottom faces already bridged (one ring running out to each hole and back along a bridge
// edge), and kemr then kills each bridge edge, leaving the top and bottom faces with one hole loop per
// through hole. They are checked valid (check_topology, check_geometry) before meshing.
//
// - a square frame (one hole): the mesh is closed and consistently oriented, has the expected number of
//   triangles, and its volume is the plate's minus the hole's; the top face's triangles are exactly
//   ear_clip of the bridge_holes ring of the face's projected loops, mapped to points;
// - random plates with one to three holes, some turned by a random rotation, and some with the top and
//   bottom faces reversed: closed, oriented, the counts, the volume, and the same as polyhedron_volume;
// (Faces without holes give the same triangles as before: body_mesh_test pins them.)
// - errors: a hole loop of two coedges is bridge_failed for its face; not planar is reported before
//   bridging.
#include "cad/mesh/body_mesh.hpp"
#include "cad/mesh/bridge_holes.hpp"
#include "cad/mesh/ear_clip.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/topo/euler.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"
#include "cad/topo/volume.hpp"
#include "cad_test.hpp"
#include "../topo/polyhedron_fixture.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <random>
#include <vector>

namespace m = cad::mesh;
namespace t = cad::topo;
using cad::math::Point2;
using cad::math::Point3;
using Tri = std::array<std::uint32_t, 3>;

namespace {

const double kTol = 1e-7;

struct Rect {
  double x0, y0, x1, y1;
};

struct Plate {
  t::Body body;
  double volume = 0.0;
};

// Plate [0, w] x [0, d] x [0, h] with through holes hs (disjoint in x, sorted by x0, inside the
// plate). Each hole is bridged from its corner (x0, y0) straight down to (x0, 0) on the front edge.
// rot rotates every point about the origin (a rotation matrix, rows).
Plate plate(double w, double d, double h, const std::vector<Rect>& hs, const std::array<double, 9>& rot) {
  // 2D top ring: front edge with a vertex below each hole, then for each hole the bridge excursion.
  std::vector<Point2> p2;
  std::vector<int> top;      // indices into p2, the top face's bridged ring (anticlockwise from +z)
  std::vector<std::array<int, 2>> bridges;  // (V, M) per hole
  const auto add2 = [&](double x, double y) {
    p2.push_back(Point2{x, y});
    return static_cast<int>(p2.size()) - 1;
  };
  top.push_back(add2(0, 0));
  for (const Rect& r : hs) {
    const int v = add2(r.x0, 0);
    const int mm = add2(r.x0, r.y0);
    const int a = add2(r.x0, r.y1), b = add2(r.x1, r.y1), c = add2(r.x1, r.y0);
    // V, M, then the hole clockwise from above (M, (x0, y1), (x1, y1), (x1, y0)), M, V.
    top.insert(top.end(), {v, mm, a, b, c, mm, v});
    bridges.push_back({v, mm});
  }
  top.push_back(add2(w, 0));
  top.push_back(add2(w, d));
  top.push_back(add2(0, d));
  const int n = static_cast<int>(p2.size());
  std::vector<Point3> pts;
  for (int z = 0; z < 2; ++z)
    for (const Point2& q : p2) {
      const double x = q.x, y = q.y, zz = z == 0 ? 0.0 : h;
      pts.push_back(Point3{rot[0] * x + rot[1] * y + rot[2] * zz, rot[3] * x + rot[4] * y + rot[5] * zz,
                           rot[6] * x + rot[7] * y + rot[8] * zz});
    }
  // Faces: top (indices + n), bottom (reversed ring, indices as is), and a side quad under each
  // top-ring edge that is not a bridge: [a_bot, b_bot, b_top, a_top].
  std::vector<std::vector<int>> faces;
  std::vector<int> tf, bf;
  for (int i : top) tf.push_back(i + n);
  for (auto it = top.rbegin(); it != top.rend(); ++it) bf.push_back(*it);
  faces.push_back(tf);
  faces.push_back(bf);
  const std::size_t k = top.size();
  for (std::size_t i = 0; i < k; ++i) {
    const int a = top[i], b = top[(i + 1) % k];
    bool bridge = false;
    for (const auto& br : bridges) bridge = bridge || (a == br[0] && b == br[1]) || (a == br[1] && b == br[0]);
    if (!bridge) faces.push_back({a, b, b + n, a + n});
  }
  Plate out{topo_test::build_polyhedron(pts, faces, kTol), 0.0};
  // Kill each bridge edge with kemr on its coedge from M to V (top and bottom), which keeps the outer
  // ring in the face's first loop and moves the hole ring to a new loop.
  for (const t::FaceId f : {t::FaceId{0}, t::FaceId{1}})
    for (const auto& br : bridges) {
      const int off = f == t::FaceId{0} ? n : 0;
      const t::VertexId vv{static_cast<std::uint32_t>(br[0] + off)}, mv{static_cast<std::uint32_t>(br[1] + off)};
      const t::LoopId l = t::at(out.body, f).first_loop;
      t::CoedgeId c = t::at(out.body, l).first, found{};
      do {
        if (t::start(out.body, c) == mv && t::end(out.body, c) == vv) found = c;
        c = t::at(out.body, c).next;
      } while (c != t::at(out.body, l).first);
      t::kemr(out.body, found);
    }
  double area = w * d;
  for (const Rect& r : hs) area -= (r.x1 - r.x0) * (r.y1 - r.y0);
  out.volume = area * h;
  return out;
}

const std::array<double, 9> kIdentity{1, 0, 0, 0, 1, 0, 0, 0, 1};

// Rotation from a random unit quaternion.
std::array<double, 9> random_rotation(std::mt19937& g) {
  std::normal_distribution<double> nd(0.0, 1.0);
  double a = nd(g), b = nd(g), c = nd(g), d = nd(g);
  const double s = std::sqrt(a * a + b * b + c * c + d * d);
  a /= s, b /= s, c /= s, d /= s;
  return {a * a + b * b - c * c - d * d, 2 * (b * c - a * d), 2 * (b * d + a * c),
          2 * (b * c + a * d), a * a - b * b + c * c - d * d, 2 * (c * d - a * b),
          2 * (b * d - a * c), 2 * (c * d + a * b), a * a - b * b - c * c + d * d};
}

// Turn face f inside out the way the T-081 tests do: its plane's normal and y direction negated,
// reversed = true. The same oriented face, so the same mesh.
void reverse_face(t::Body& b, t::FaceId f) {
  cad::geom::Plane& pl = b.planes[t::at(b, f).surface.index];
  pl.normal = -pl.normal;
  pl.y_dir = -pl.y_dir;
  t::at(b, f).reversed = true;
}

bool valid(const t::Body& b) { return t::check_topology(b).empty() && t::check_geometry(b).empty(); }

// Triangles a face must give: per loop its ring length, plus 2 per hole, minus 2.
std::size_t expected_tris(const t::Body& b) {
  std::size_t n = 0;
  for (std::size_t fi = 0; fi < b.faces.size(); ++fi) {
    if (!b.faces[fi].alive) continue;
    std::size_t s = 0, loops = 0;
    for (t::LoopId l = b.faces[fi].first_loop; l.valid(); l = t::at(b, l).next) {
      ++loops;
      t::CoedgeId c = t::at(b, l).first;
      do {
        ++s;
        c = t::at(b, c).next;
      } while (c != t::at(b, l).first);
    }
    n += s + 2 * (loops - 1) - 2;
  }
  return n;
}

std::size_t loop_count(const t::Body& b, t::FaceId f) {
  std::size_t k = 0;
  for (t::LoopId l = t::at(b, f).first_loop; l.valid(); l = t::at(b, l).next) ++k;
  return k;
}

void check_plate(const Plate& p) {
  CAD_REQUIRE(valid(p.body));
  const m::MeshBuild r = m::mesh_polyhedron(p.body);
  CAD_REQUIRE(r.error == m::MeshError::none);
  CAD_CHECK(!r.face.valid());
  CAD_CHECK(r.mesh.tris.size() == expected_tris(p.body));
  CAD_CHECK(m::is_closed_oriented(r.mesh));
  CAD_CHECK(std::fabs(m::mesh_volume(r.mesh) - p.volume) <= 1e-9 * p.volume);
  CAD_CHECK(std::fabs(m::mesh_volume(r.mesh) - *t::polyhedron_volume(p.body)) <= 1e-9 * p.volume);
}

}  // namespace

CAD_TEST(frame_exact_top_face) {
  const Plate p = plate(4, 4, 1, {Rect{1, 1, 3, 3}}, kIdentity);
  CAD_REQUIRE(loop_count(p.body, t::FaceId{0}) == 2u && loop_count(p.body, t::FaceId{1}) == 2u);
  check_plate(p);
  // The top face (face 0) comes first in the mesh: the bridge_holes ring of its projected loops,
  // ear-clipped, mapped through the vertex indices (points = vertices here: none is dead).
  const t::Body& b = p.body;
  const cad::geom::Plane& pl = b.planes[t::at(b, t::FaceId{0}).surface.index];
  std::vector<Point2> outer;
  std::vector<std::vector<Point2>> holes;
  std::vector<std::uint32_t> verts;
  for (t::LoopId l = t::at(b, t::FaceId{0}).first_loop; l.valid(); l = t::at(b, l).next) {
    std::vector<Point2>& dst = l == t::at(b, t::FaceId{0}).first_loop ? outer : holes.emplace_back();
    t::CoedgeId c = t::at(b, l).first;
    do {
      const t::VertexId v = t::start(b, c);
      verts.push_back(v.index);
      const std::array<double, 2> q = cad::geom::project(pl, t::at(b, v).point);
      dst.push_back(Point2{q[0], q[1]});
      c = t::at(b, c).next;
    } while (c != t::at(b, l).first);
  }
  const std::optional<std::vector<std::size_t>> idx = m::bridge_holes(outer, holes);
  CAD_REQUIRE(idx.has_value() && idx->size() == 5u + 4u + 2u);
  std::vector<Point2> all = outer;
  all.insert(all.end(), holes[0].begin(), holes[0].end());
  std::vector<Point2> ring;
  for (std::size_t i : *idx) ring.push_back(all[i]);
  const std::optional<std::vector<m::TriIndex>> tri = m::ear_clip(ring);
  CAD_REQUIRE(tri.has_value() && tri->size() == 9u);
  const m::MeshBuild r = m::mesh_polyhedron(b);
  CAD_REQUIRE(r.mesh.tris.size() >= 9u);
  for (std::size_t k = 0; k < 9u; ++k) {
    const m::TriIndex& x = (*tri)[k];
    CAD_CHECK((r.mesh.tris[k] == Tri{verts[(*idx)[x.a]], verts[(*idx)[x.b]], verts[(*idx)[x.c]]}));
  }
}

CAD_TEST(random_plates) {
  std::mt19937 g(9101);
  const auto u = [&](double lo, double hi) { return lo + (hi - lo) * (static_cast<double>(g()) / 4294967296.0); };
  for (int trial = 0; trial < 120; ++trial) {
    const int nh = 1 + trial % 3;
    const double w = 3.0 * nh + u(0.5, 3.0), d = u(2.0, 6.0), h = u(0.2, 3.0);
    std::vector<Rect> hs;
    for (int i = 0; i < nh; ++i) {
      // Column i is [3i + 0.5, 3i + 3]: the hole sits inside it, clear of the plate's edges.
      const double x0 = 3.0 * i + u(0.6, 1.5), x1 = x0 + u(0.3, 1.4);
      const double y0 = u(0.3, d / 2), y1 = y0 + u(0.2, d / 2 - 0.3);
      hs.push_back(Rect{x0, y0, x1, y1});
    }
    const std::array<double, 9> rot = trial % 2 == 0 ? kIdentity : random_rotation(g);
    Plate p = plate(w, d, h, hs, rot);
    CAD_REQUIRE(loop_count(p.body, t::FaceId{0}) == static_cast<std::size_t>(nh + 1));
    if (trial % 4 == 3) {
      reverse_face(p.body, t::FaceId{0});
      reverse_face(p.body, t::FaceId{1});
    }
    check_plate(p);
  }
}

CAD_TEST(errors) {
  {
    // A spur into face 0, cut off by kemr (an isolated-vertex loop at its tip), then a spur out of
    // that vertex: a hole loop of two coedges. bridge_holes rejects a hole of fewer than 3 vertices.
    t::Body b = topo_test::cube(kTol);
    const t::LoopId outer = t::at(b, t::FaceId{0}).first_loop;
    const t::MevResult s = *t::mev(b, outer, t::at(b, outer).first, Point3{0.5, 0.5, 0.0});
    const t::LoopId tip = t::kemr(b, s.c2)->loop;
    CAD_REQUIRE(t::mev(b, tip, t::CoedgeId{}, Point3{0.6, 0.5, 0.0}).has_value());
    CAD_REQUIRE(t::check_topology(b).empty());
    const m::MeshBuild r = m::mesh_polyhedron(b);
    CAD_CHECK(r.error == m::MeshError::bridge_failed);
    CAD_CHECK(r.face == t::FaceId{0});
    CAD_CHECK(r.mesh.points.empty() && r.mesh.tris.empty());
  }
  {
    // Not planar is reported before bridging, on a face with a hole.
    Plate p = plate(4, 4, 1, {Rect{1, 1, 3, 3}}, kIdentity);
    t::at(p.body, t::FaceId{1}).surface = t::SurfaceRef{t::SurfaceKind::cone, 0};
    const m::MeshBuild r = m::mesh_polyhedron(p.body);
    CAD_CHECK(r.error == m::MeshError::not_planar_face);
    CAD_CHECK(r.face == t::FaceId{1});
  }
}
