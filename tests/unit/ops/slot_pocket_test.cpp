// slot_pocket_test.cpp — acceptance tests for T-212: slot_pocket in cad/ops/recess_op.hpp, the recess
// of the inline profile `slot` (SPEC §4.2.4): a pocket whose outline is slot_ring's (T-210).
//
// - a slot in the milled top: valid body, the face found, 4 walls (2 planes, 2 half cylinders of
//   radius width / 2 whose axes are the end centres), the floor, the footprint;
// - every access direction, long in u and long in v: the footprint where D-012's part axes say,
//   whatever the face's own frame (including a frame whose x direction is along v);
// - the volume removed is the slot's area times the depth;
// - errors: the ring's (a square is too_round, a bad size), placement, and the order with the
//   others; rounded_pocket and round_hole are as they were.
#include "cad/ops/recess_op.hpp"
#include "cad_test.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <vector>

#include "cad/geom/cylinder.hpp"
#include "cad/mesh/curved_mesh.hpp"
#include "cad/mesh/mesh_props.hpp"
#include "cad/ops/face_mill.hpp"
#include "cad/ops/prism.hpp"
#include "cad/ops/stock.hpp"
#include "cad/topo/validate.hpp"
#include "cad/topo/validate_geometry.hpp"

namespace t = cad::topo;
namespace g = cad::geom;
namespace ops = cad::ops;
using cad::math::Point3;
using cad::math::Vec3;
using E = ops::RecessOpError;

namespace {

const double kTol = 1e-6;

bool near(double a, double b, double tol = 1e-9) { return std::fabs(a - b) <= tol; }

bool valid(const t::Body& b) { return t::check_topology(b).empty() && t::check_geometry(b).empty(); }

t::Body stock() { return ops::make_stock({100.0, 60.0, 20.0}, kTol).body; }

// The points of a list of vertices, sorted (x, then y, then z), for comparing footprints as sets.
std::vector<std::array<double, 3>> sorted_points(const t::Body& b, const std::vector<t::VertexId>& vs) {
  std::vector<std::array<double, 3>> out;
  for (const t::VertexId v : vs) {
    const Point3 p = t::at(b, v).point;
    out.push_back({p.x, p.y, p.z});
  }
  std::sort(out.begin(), out.end());
  return out;
}

bool same_points(std::vector<std::array<double, 3>> a, std::vector<std::array<double, 3>> b) {
  std::sort(b.begin(), b.end());
  if (a.size() != b.size()) return false;
  for (std::size_t i = 0; i < a.size(); ++i)
    for (std::size_t k = 0; k < 3; ++k)
      if (!near(a[i][k], b[i][k])) return false;
  return true;
}

// The 4 corner points of slot_ring's ring for center (a, b) and size (sa, sb) in part axes (ai, bi),
// with the third coordinate `level` on axis `axis`: where the straight sides meet the ends.
std::vector<std::array<double, 3>> slot_points(int axis, int ai, int bi, double level, double a, double b, double sa,
                                               double sb) {
  const double a0 = a - sa / 2.0, a1 = a + sa / 2.0, b0 = b - sb / 2.0, b1 = b + sb / 2.0;
  const double r = (sa > sb ? sb : sa) / 2.0;
  const double along_a[4][2] = {{a0 + r, b0}, {a1 - r, b0}, {a1 - r, b1}, {a0 + r, b1}};
  const double along_b[4][2] = {{a1, b0 + r}, {a1, b1 - r}, {a0, b1 - r}, {a0, b0 + r}};
  std::vector<std::array<double, 3>> out;
  for (std::size_t k = 0; k < 4; ++k) {
    const double* q = sa > sb ? along_a[k] : along_b[k];
    std::array<double, 3> p{};
    p[static_cast<std::size_t>(axis)] = level;
    p[static_cast<std::size_t>(ai)] = q[0];
    p[static_cast<std::size_t>(bi)] = q[1];
    out.push_back(p);
  }
  return out;
}

double volume(const t::Body& b) {
  const cad::mesh::CurvedMesh cm = cad::mesh::mesh_body(b, 256);
  return cm.error == cad::mesh::CurvedMeshError::none ? cad::mesh::mesh_volume(cm.mesh) : -1.0;
}

const double kPi = std::numbers::pi;

}  // namespace

CAD_TEST(in_the_milled_top) {
  const ops::FaceMillResult fm = ops::face_mill(stock(), Vec3{0.0, 0.0, 1.0}, 1.0, kTol);
  CAD_REQUIRE(fm.error == ops::FaceMillError::none && fm.floor.size() == 1u);
  const ops::RecessOpResult p = ops::slot_pocket(fm.body, Vec3{0.0, 0.0, 1.0}, {50.0, 30.0}, {40.0, 12.0}, 8.0, kTol);
  CAD_REQUIRE(p.error == E::none);
  CAD_CHECK(p.face.index == fm.floor[0]);
  CAD_CHECK(valid(p.body));
  CAD_REQUIRE(p.topo.walls.size() == 4u);
  const g::Plane& fl = p.body.planes[t::at(p.body, p.topo.floor).surface.index];
  CAD_CHECK(near(fl.origin.z, 11.0) && near(fl.normal.z, 1.0));
  CAD_CHECK(same_points(sorted_points(p.body, p.topo.top), slot_points(2, 0, 1, 19.0, 50.0, 30.0, 40.0, 12.0)));
  CAD_CHECK(same_points(sorted_points(p.body, p.topo.bottom), slot_points(2, 0, 1, 11.0, 50.0, 30.0, 40.0, 12.0)));
  // Two planar walls and two half cylinders of radius 6 about the end centres (36, 30) and (64, 30).
  std::size_t planes = 0;
  std::vector<double> axes_x;
  for (const t::FaceId w : p.topo.walls) {
    const t::Face& face = t::at(p.body, w);
    if (face.surface.kind == t::SurfaceKind::plane) {
      ++planes;
      continue;
    }
    CAD_REQUIRE(face.surface.kind == t::SurfaceKind::cylinder);
    const g::Cylinder& cyl = p.body.cylinders[face.surface.index];
    CAD_CHECK(near(cyl.radius, 6.0) && near(cyl.frame.origin.y, 30.0) && near(std::fabs(cyl.frame.normal.z), 1.0));
    axes_x.push_back(cyl.frame.origin.x);
  }
  std::sort(axes_x.begin(), axes_x.end());
  CAD_CHECK(planes == 2u);
  CAD_REQUIRE(axes_x.size() == 2u);
  CAD_CHECK(near(axes_x[0], 36.0) && near(axes_x[1], 64.0));
  // 6 stock faces, the floor and 4 walls.
  std::size_t live = 0;
  for (const t::Face& f : p.body.faces) live += f.alive ? 1u : 0u;
  CAD_CHECK(live == 6u + 5u);
  // Volume: the milled block less the slot, with 256 chords per turn a little more than exact.
  const double exact = 100.0 * 60.0 * 19.0 - 8.0 * (28.0 * 12.0 + kPi * 36.0);
  const double v = volume(p.body);
  CAD_CHECK(v > exact && v < exact + 0.2);
}

CAD_TEST(every_access) {
  struct Case {
    Vec3 access;
    int axis, ai, bi;
    double level, depth_sign;
    std::array<double, 2> center;
  };
  const Case cases[] = {
      {Vec3{0.0, 0.0, 1.0}, 2, 0, 1, 20.0, -1.0, {30.0, 20.0}},  {Vec3{0.0, 0.0, -1.0}, 2, 0, 1, 0.0, 1.0, {30.0, 20.0}},
      {Vec3{1.0, 0.0, 0.0}, 0, 1, 2, 100.0, -1.0, {25.0, 10.0}}, {Vec3{-1.0, 0.0, 0.0}, 0, 1, 2, 0.0, 1.0, {25.0, 10.0}},
      {Vec3{0.0, 1.0, 0.0}, 1, 0, 2, 60.0, -1.0, {70.0, 10.0}},  {Vec3{0.0, -1.0, 0.0}, 1, 0, 2, 0.0, 1.0, {70.0, 10.0}},
  };
  for (const Case& c : cases) {
    // Long in u, then long in v.
    for (const std::array<double, 2> size : {std::array<double, 2>{14.0, 6.0}, std::array<double, 2>{6.0, 14.0}}) {
      const ops::RecessOpResult r = ops::slot_pocket(stock(), c.access, c.center, size, 4.0, kTol);
      CAD_REQUIRE(r.error == E::none);
      CAD_CHECK(valid(r.body));
      CAD_CHECK(r.topo.walls.size() == 4u);
      CAD_CHECK(same_points(sorted_points(r.body, r.topo.top),
                            slot_points(c.axis, c.ai, c.bi, c.level, c.center[0], c.center[1], size[0], size[1])));
      CAD_CHECK(same_points(sorted_points(r.body, r.topo.bottom),
                            slot_points(c.axis, c.ai, c.bi, c.level + 4.0 * c.depth_sign, c.center[0], c.center[1],
                                        size[0], size[1])));
      const double exact = 100.0 * 60.0 * 20.0 - 4.0 * (8.0 * 6.0 + kPi * 9.0);
      const double v = volume(r.body);
      CAD_CHECK(v > exact && v < exact + 0.05);
    }
  }
}

CAD_TEST(turned_frame) {
  // A block whose base starts along +Y: its top's x direction is (0, 1, 0), along v. The slot is still
  // 40 along x and 12 along y; and one written 12 by 40 is long in y.
  const t::Body turned = ops::make_prism({Point3{100.0, 0.0, 0.0}, Point3{100.0, 60.0, 0.0}, Point3{0.0, 60.0, 0.0},
                                          Point3{0.0, 0.0, 0.0}},
                                         Vec3{0.0, 0.0, 20.0}, kTol)
                             .body;
  const g::Plane& top = turned.planes[turned.faces[0].surface.index];
  CAD_REQUIRE(near(std::fabs(top.x_dir.y), 1.0) && near(top.normal.z, 1.0));
  const ops::RecessOpResult r = ops::slot_pocket(turned, Vec3{0.0, 0.0, 1.0}, {50.0, 30.0}, {40.0, 12.0}, 8.0, kTol);
  CAD_REQUIRE(r.error == E::none);
  CAD_CHECK(valid(r.body));
  CAD_CHECK(same_points(sorted_points(r.body, r.topo.top), slot_points(2, 0, 1, 20.0, 50.0, 30.0, 40.0, 12.0)));
  const ops::RecessOpResult q = ops::slot_pocket(turned, Vec3{0.0, 0.0, 1.0}, {50.0, 30.0}, {12.0, 40.0}, 8.0, kTol);
  CAD_REQUIRE(q.error == E::none);
  CAD_CHECK(valid(q.body));
  CAD_CHECK(same_points(sorted_points(q.body, q.topo.top), slot_points(2, 0, 1, 20.0, 50.0, 30.0, 12.0, 40.0)));
}

CAD_TEST(errors) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const Vec3 up{0.0, 0.0, 1.0};
  const t::Body b = stock();
  // Order: tolerance, depth, access, ring, vertices, face, placement.
  CAD_CHECK(ops::slot_pocket(t::Body{}, Vec3{1.0, 1.0, 0.0}, {nan, 0.0}, {-1.0, 1.0}, -1.0, 0.0).error == E::bad_tolerance);
  CAD_CHECK(ops::slot_pocket(t::Body{}, Vec3{1.0, 1.0, 0.0}, {nan, 0.0}, {-1.0, 1.0}, 0.0, kTol).error == E::bad_depth);
  CAD_CHECK(ops::slot_pocket(t::Body{}, Vec3{1.0, 1.0, 0.0}, {nan, 0.0}, {-1.0, 1.0}, 1.0, kTol).error == E::bad_access);
  const ops::RecessOpResult rc = ops::slot_pocket(t::Body{}, up, {nan, 0.0}, {-1.0, 1.0}, 1.0, kTol);
  CAD_CHECK(rc.error == E::ring && rc.ring == g::RingError::bad_center);
  const ops::RecessOpResult rs = ops::slot_pocket(t::Body{}, up, {50.0, 30.0}, {40.0, 0.0}, 1.0, kTol);
  CAD_CHECK(rs.error == E::ring && rs.ring == g::RingError::bad_size);
  // A square is a circle, not a slot.
  const ops::RecessOpResult sq = ops::slot_pocket(b, up, {50.0, 30.0}, {12.0, 12.0}, 1.0, kTol);
  CAD_CHECK(sq.error == E::ring && sq.ring == g::RingError::too_round && sq.body.faces.empty());
  CAD_CHECK(ops::slot_pocket(t::Body{}, up, {50.0, 30.0}, {40.0, 12.0}, 1.0, kTol).error == E::no_vertices);
  CAD_CHECK(ops::slot_pocket(b, up, {150.0, 30.0}, {40.0, 12.0}, 1.0, kTol).error == E::no_face);
  // Placement, carried with the face found: over the edge of the face (an end, then a side); too deep.
  const ops::RecessOpResult end = ops::slot_pocket(b, up, {85.0, 30.0}, {40.0, 12.0}, 1.0, kTol);
  CAD_CHECK(end.error == E::placement && end.placement.error == ops::PlacementError::crosses_edge &&
            end.body.faces.empty());
  const ops::RecessOpResult side = ops::slot_pocket(b, up, {50.0, 55.0}, {40.0, 12.0}, 1.0, kTol);
  CAD_CHECK(side.error == E::placement && side.placement.error == ops::PlacementError::crosses_edge);
  // The same centre and length fit when the slot is narrow enough.
  CAD_CHECK(ops::slot_pocket(b, up, {50.0, 55.0}, {40.0, 6.0}, 1.0, kTol).error == E::none);
  const ops::RecessOpResult deep = ops::slot_pocket(b, up, {50.0, 30.0}, {40.0, 12.0}, 25.0, kTol);
  CAD_CHECK(deep.error == E::placement && deep.placement.error == ops::PlacementError::too_close);
}

CAD_TEST(the_other_recesses) {
  // rounded_pocket and round_hole as before: 8 walls and 1.
  const Vec3 up{0.0, 0.0, 1.0};
  const ops::RecessOpResult p = ops::rounded_pocket(stock(), up, {50.0, 30.0}, {40.0, 12.0}, 3.0, 8.0, kTol);
  CAD_REQUIRE(p.error == E::none);
  CAD_CHECK(p.topo.walls.size() == 8u && valid(p.body));
  const ops::RecessOpResult h = ops::round_hole(p.body, up, {10.0, 10.0}, 2.1, 10.0, kTol);
  CAD_REQUIRE(h.error == E::none);
  CAD_CHECK(h.topo.walls.size() == 1u && valid(h.body));
  // A slot next to them, and a slot inside which a hole cannot start.
  const ops::RecessOpResult s = ops::slot_pocket(h.body, up, {50.0, 50.0}, {30.0, 6.0}, 2.0, kTol);
  CAD_REQUIRE(s.error == E::none);
  CAD_CHECK(valid(s.body));
  CAD_CHECK(ops::round_hole(s.body, up, {50.0, 50.0}, 1.0, 1.0, kTol).error == E::no_face);
}
