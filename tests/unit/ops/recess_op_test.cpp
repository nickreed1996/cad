// recess_op_test.cpp — acceptance tests for T-133: rounded_pocket and round_hole in
// cad/ops/recess_op.hpp.
//
// - bracket: SPEC §0 from the stock: face_mill top_face 1, the cable_slot pocket 40 x 12 with corner
//   radius 3 and depth 8 (floor at z = 11), the four M5 tap-drill holes (r 2.1) 10 deep (bottom at
//   z = 9): valid bodies, the face found, the floor and the footprint where the part axes say;
// - every access direction: the profile in D-012's part axes lands where it should on all six faces,
//   whatever the face's own plane frame (including frames whose x direction is along v);
// - finding the face: the right piece of a top face split by a slot, the first face in index order;
// - errors in order: tolerance, depth, access, ring (in part axes), no vertices, no face (off the
//   part, inside an opening, a level below the top), a skew frame, placement, and the input unchanged.
#include "cad/ops/recess_op.hpp"
#include "cad_test.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <utility>
#include <vector>

#include "cad/ops/face_mill.hpp"
#include "cad/ops/pocket.hpp"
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

// The 8 corner points of rounded_rect_ring's ring for center (a, b), size (sa, sb), radius r, in part
// axes (ai, bi) with the third coordinate `level` on axis `axis`.
std::vector<std::array<double, 3>> rect_points(int axis, int ai, int bi, double level, double a, double b, double sa,
                                               double sb, double r) {
  const double a0 = a - sa / 2.0, a1 = a + sa / 2.0, b0 = b - sb / 2.0, b1 = b + sb / 2.0;
  const double uv[8][2] = {{a0 + r, b0}, {a1 - r, b0}, {a1, b0 + r}, {a1, b1 - r},
                           {a1 - r, b1}, {a0 + r, b1}, {a0, b1 - r}, {a0, b0 + r}};
  std::vector<std::array<double, 3>> out;
  for (const auto& q : uv) {
    std::array<double, 3> p{};
    p[static_cast<std::size_t>(axis)] = level;
    p[static_cast<std::size_t>(ai)] = q[0];
    p[static_cast<std::size_t>(bi)] = q[1];
    out.push_back(p);
  }
  return out;
}

}  // namespace

CAD_TEST(bracket) {
  const ops::FaceMillResult fm = ops::face_mill(stock(), Vec3{0.0, 0.0, 1.0}, 1.0, kTol);
  CAD_REQUIRE(fm.error == ops::FaceMillError::none && fm.floor.size() == 1u);
  const ops::RecessOpResult p =
      ops::rounded_pocket(fm.body, Vec3{0.0, 0.0, 1.0}, {50.0, 30.0}, {40.0, 12.0}, 3.0, 8.0, kTol);
  CAD_REQUIRE(p.error == E::none);
  CAD_CHECK(p.face.index == fm.floor[0]);
  CAD_CHECK(valid(p.body));
  CAD_CHECK(p.topo.walls.size() == 8u);
  const g::Plane& fl = p.body.planes[t::at(p.body, p.topo.floor).surface.index];
  CAD_CHECK(near(fl.origin.z, 11.0) && near(fl.normal.z, 1.0));
  CAD_CHECK(same_points(sorted_points(p.body, p.topo.top), rect_points(2, 0, 1, 19.0, 50.0, 30.0, 40.0, 12.0, 3.0)));
  CAD_CHECK(same_points(sorted_points(p.body, p.topo.bottom), rect_points(2, 0, 1, 11.0, 50.0, 30.0, 40.0, 12.0, 3.0)));
  // The four holes, each on the body the last one left.
  t::Body b = p.body;
  for (const std::array<double, 2> c : {std::array<double, 2>{10.0, 10.0}, std::array<double, 2>{90.0, 10.0},
                                        std::array<double, 2>{10.0, 50.0}, std::array<double, 2>{90.0, 50.0}}) {
    const ops::RecessOpResult h = ops::round_hole(b, Vec3{0.0, 0.0, 1.0}, c, 2.1, 10.0, kTol);
    CAD_REQUIRE(h.error == E::none);
    CAD_CHECK(h.face.index == fm.floor[0]);
    CAD_CHECK(h.topo.walls.size() == 1u);
    CAD_CHECK(same_points(sorted_points(h.body, h.topo.top), {{c[0] + 2.1, c[1], 19.0}}));
    CAD_CHECK(same_points(sorted_points(h.body, h.topo.bottom), {{c[0] + 2.1, c[1], 9.0}}));
    b = h.body;
  }
  CAD_CHECK(valid(b));
  // 6 stock faces, 1 more from the pocket's floor and 8 walls, 2 per hole.
  std::size_t live = 0;
  for (const t::Face& f : b.faces) live += f.alive ? 1u : 0u;
  CAD_CHECK(live == 6u + 9u + 8u);
}

CAD_TEST(every_access) {
  // (access, axis, u axis, v axis, level, center, size): D-012's (u, v) are the other two part axes in
  // x, y, z order, never mirrored, the same for + and - access.
  struct Case {
    Vec3 access;
    int axis, ai, bi;
    double level, depth_sign;
    std::array<double, 2> center, size;
  };
  const Case cases[] = {
      {Vec3{0.0, 0.0, 1.0}, 2, 0, 1, 20.0, -1.0, {30.0, 20.0}, {16.0, 10.0}},
      {Vec3{0.0, 0.0, -1.0}, 2, 0, 1, 0.0, 1.0, {30.0, 20.0}, {16.0, 10.0}},
      {Vec3{1.0, 0.0, 0.0}, 0, 1, 2, 100.0, -1.0, {25.0, 8.0}, {20.0, 8.0}},
      {Vec3{-1.0, 0.0, 0.0}, 0, 1, 2, 0.0, 1.0, {25.0, 8.0}, {20.0, 8.0}},
      {Vec3{0.0, 1.0, 0.0}, 1, 0, 2, 60.0, -1.0, {70.0, 12.0}, {30.0, 6.0}},
      {Vec3{0.0, -1.0, 0.0}, 1, 0, 2, 0.0, 1.0, {70.0, 12.0}, {30.0, 6.0}},
  };
  for (const Case& c : cases) {
    const ops::RecessOpResult r = ops::rounded_pocket(stock(), c.access, c.center, c.size, 1.5, 4.0, kTol);
    CAD_REQUIRE(r.error == E::none);
    CAD_CHECK(valid(r.body));
    CAD_CHECK(same_points(sorted_points(r.body, r.topo.top),
                          rect_points(c.axis, c.ai, c.bi, c.level, c.center[0], c.center[1], c.size[0], c.size[1], 1.5)));
    CAD_CHECK(same_points(sorted_points(r.body, r.topo.bottom),
                          rect_points(c.axis, c.ai, c.bi, c.level + 4.0 * c.depth_sign, c.center[0], c.center[1], c.size[0],
                                      c.size[1], 1.5)));
    const ops::RecessOpResult h = ops::round_hole(stock(), c.access, c.center, 2.0, 3.0, kTol);
    CAD_REQUIRE(h.error == E::none);
    CAD_CHECK(valid(h.body));
    const Point3 q = t::at(h.body, h.topo.bottom[0]).point;
    const double qc[3] = {q.x, q.y, q.z};
    CAD_CHECK(near(qc[c.axis], c.level + 3.0 * c.depth_sign));
    // The hole's seam point is 2 from the centre in the plane (where depends on the face's frame).
    const double du = qc[c.ai] - c.center[0], dv = qc[c.bi] - c.center[1];
    CAD_CHECK(near(std::sqrt(du * du + dv * dv), 2.0));
  }
}

CAD_TEST(finding_the_face) {
  // A slot right across the top (T-125's pocket) leaves two top pieces at z = 20; a hole at x = 90
  // goes into the right-hand one, which is not the first face at that level.
  const ops::PocketResult s = ops::pocket(stock(), Vec3{0.0, 0.0, 1.0}, {50.0, 30.0}, {20.0, 80.0}, 5.0, kTol);
  CAD_REQUIRE(s.error == ops::PocketError::none);
  std::vector<std::uint32_t> tops;
  for (std::uint32_t f = 0; f < s.body.faces.size(); ++f) {
    const t::Face& face = s.body.faces[f];
    if (!face.alive || face.surface.kind != t::SurfaceKind::plane) continue;
    const g::Plane& pl = s.body.planes[face.surface.index];
    if (near(pl.normal.z, 1.0) && near(pl.origin.z, 20.0)) tops.push_back(f);
  }
  CAD_REQUIRE(tops.size() == 2u);
  const ops::RecessOpResult a = ops::round_hole(s.body, Vec3{0.0, 0.0, 1.0}, {10.0, 30.0}, 2.0, 3.0, kTol);
  const ops::RecessOpResult b = ops::round_hole(s.body, Vec3{0.0, 0.0, 1.0}, {90.0, 30.0}, 2.0, 3.0, kTol);
  CAD_REQUIRE(a.error == E::none && b.error == E::none);
  CAD_CHECK(a.face.index != b.face.index);
  CAD_CHECK((a.face.index == tops[0] && b.face.index == tops[1]) || (a.face.index == tops[1] && b.face.index == tops[0]));
  CAD_CHECK(valid(a.body) && valid(b.body));
  // In the slot (x = 50): the slot floor is at z = 15, not the top level: no face.
  CAD_CHECK(ops::round_hole(s.body, Vec3{0.0, 0.0, 1.0}, {50.0, 30.0}, 2.0, 3.0, kTol).error == E::no_face);
}

CAD_TEST(face_frames) {
  // A block whose base starts along +Y: its top's x direction is (0, 1, 0), along v. The profile is
  // still 40 along x and 12 along y.
  const t::Body turned = ops::make_prism({Point3{100.0, 0.0, 0.0}, Point3{100.0, 60.0, 0.0}, Point3{0.0, 60.0, 0.0},
                                          Point3{0.0, 0.0, 0.0}},
                                         Vec3{0.0, 0.0, 20.0}, kTol)
                             .body;
  const g::Plane& top = turned.planes[turned.faces[0].surface.index];
  CAD_REQUIRE(near(std::fabs(top.x_dir.y), 1.0) && near(top.normal.z, 1.0));
  const ops::RecessOpResult r =
      ops::rounded_pocket(turned, Vec3{0.0, 0.0, 1.0}, {50.0, 30.0}, {40.0, 12.0}, 3.0, 8.0, kTol);
  CAD_REQUIRE(r.error == E::none);
  CAD_CHECK(valid(r.body));
  CAD_CHECK(same_points(sorted_points(r.body, r.topo.top), rect_points(2, 0, 1, 20.0, 50.0, 30.0, 40.0, 12.0, 3.0)));
  // A top tilted by 1e-9 rad lies within tol of the level over the whole part, but its normal is not
  // exactly +Z: it is not the face for +Z access.
  const t::Body tilted = ops::make_prism({Point3{0.0, 0.0, 0.0}, Point3{100.0, 0.0, 1e-7}, Point3{100.0, 60.0, 1e-7},
                                          Point3{0.0, 60.0, 0.0}},
                                         Vec3{0.0, 0.0, 20.0}, kTol)
                             .body;
  CAD_CHECK(ops::round_hole(tilted, Vec3{0.0, 0.0, 1.0}, {50.0, 30.0}, 2.0, 3.0, kTol).error == E::no_face);
  // Dead faces are skipped.
  t::Body dead = stock();
  dead.faces[0].alive = false;
  CAD_CHECK(ops::round_hole(dead, Vec3{0.0, 0.0, 1.0}, {50.0, 30.0}, 2.0, 3.0, kTol).error == E::no_face);
}

CAD_TEST(errors) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const Vec3 up{0.0, 0.0, 1.0};
  const t::Body b = stock();
  auto pocket_error = [&](const t::Body& body, Vec3 access, std::array<double, 2> c, std::array<double, 2> s, double r,
                          double d, double tol) { return ops::rounded_pocket(body, access, c, s, r, d, tol); };
  // Order: tolerance, depth, access, ring, vertices, face, frame, placement.
  CAD_CHECK(pocket_error(t::Body{}, Vec3{1.0, 1.0, 0.0}, {nan, 0.0}, {-1.0, 1.0}, -1.0, -1.0, 0.0).error == E::bad_tolerance);
  CAD_CHECK(pocket_error(b, up, {50.0, 30.0}, {10.0, 10.0}, 1.0, 8.0, nan).error == E::bad_tolerance);
  CAD_CHECK(pocket_error(t::Body{}, Vec3{1.0, 1.0, 0.0}, {nan, 0.0}, {-1.0, 1.0}, -1.0, 0.0, kTol).error == E::bad_depth);
  CAD_CHECK(pocket_error(b, up, {50.0, 30.0}, {10.0, 10.0}, 1.0, nan, kTol).error == E::bad_depth);
  CAD_CHECK(pocket_error(t::Body{}, Vec3{1.0, 1.0, 0.0}, {nan, 0.0}, {-1.0, 1.0}, -1.0, 1.0, kTol).error == E::bad_access);
  CAD_CHECK(pocket_error(b, Vec3{0.0, 0.0, 2.0}, {50.0, 30.0}, {10.0, 10.0}, 1.0, 8.0, kTol).error == E::bad_access);
  // The ring, checked in part axes before anything is looked up (its error carried).
  const ops::RecessOpResult rr = pocket_error(t::Body{}, up, {nan, 0.0}, {-1.0, 1.0}, -1.0, 1.0, kTol);
  CAD_CHECK(rr.error == E::ring && rr.ring == g::RingError::bad_center);
  const ops::RecessOpResult rt = pocket_error(b, up, {50.0, 30.0}, {6.0, 10.0}, 3.0, 1.0, kTol);
  CAD_CHECK(rt.error == E::ring && rt.ring == g::RingError::too_round);
  const ops::RecessOpResult hr = ops::round_hole(b, up, {50.0, 30.0}, 0.0, 1.0, kTol);
  CAD_CHECK(hr.error == E::ring && hr.ring == g::RingError::bad_radius);
  CAD_CHECK(pocket_error(t::Body{}, up, {50.0, 30.0}, {10.0, 10.0}, 1.0, 1.0, kTol).error == E::no_vertices);
  // No face: off the part; at an edge (the point is on the outer loop's boundary, not inside it).
  CAD_CHECK(ops::round_hole(b, up, {150.0, 30.0}, 2.0, 1.0, kTol).error == E::no_face);
  CAD_CHECK(ops::round_hole(b, up, {0.0, 30.0}, 2.0, 1.0, kTol).error == E::no_face);
  // Inside a rounded pocket cut earlier: the top face's hole loop (8 vertices) holds the point.
  const ops::RecessOpResult slot = ops::rounded_pocket(b, up, {50.0, 30.0}, {20.0, 10.0}, 2.0, 3.0, kTol);
  CAD_REQUIRE(slot.error == E::none);
  CAD_CHECK(ops::round_hole(slot.body, up, {50.0, 30.0}, 1.0, 1.0, kTol).error == E::no_face);
  // Inside a round hole cut earlier: a one-vertex loop's polygon is a point, so the face is found;
  // check_recess then refuses the ring (the hole's circle box): still a refusal, never a wrong cut.
  const ops::RecessOpResult first = ops::round_hole(b, up, {50.0, 30.0}, 5.0, 3.0, kTol);
  CAD_REQUIRE(first.error == E::none);
  const ops::RecessOpResult inner = ops::round_hole(first.body, up, {50.0, 30.0}, 1.0, 1.0, kTol);
  CAD_CHECK(inner.error == E::placement && inner.placement.error == ops::PlacementError::crosses_edge);
  // Placement: carried, with the face found.
  const ops::RecessOpResult near_edge = ops::round_hole(first.body, up, {50.0, 37.0}, 2.5, 1.0, kTol);
  CAD_CHECK(near_edge.error == E::placement && near_edge.placement.error == ops::PlacementError::crosses_edge &&
            near_edge.face.index == 0u && near_edge.body.faces.empty());
  const ops::RecessOpResult deep = ops::round_hole(b, up, {50.0, 30.0}, 2.0, 25.0, kTol);
  CAD_CHECK(deep.error == E::placement && deep.placement.error == ops::PlacementError::too_close);
  // A skew frame: a block turned 30 degrees about z; its top's x direction is along its first edge.
  const double c = std::cos(0.5235987755982988), s = std::sin(0.5235987755982988);
  const t::Body turned = ops::make_prism({Point3{0.0, 0.0, 0.0}, Point3{40.0 * c, 40.0 * s, 0.0},
                                          Point3{40.0 * c - 30.0 * s, 40.0 * s + 30.0 * c, 0.0}, Point3{-30.0 * s, 30.0 * c, 0.0}},
                                         Vec3{0.0, 0.0, 10.0}, kTol)
                             .body;
  const ops::RecessOpResult sk = ops::round_hole(turned, up, {10.0, 20.0}, 1.0, 1.0, kTol);
  CAD_CHECK(sk.error == E::skew_face && sk.body.faces.empty());
  // The input is never changed (it is const; the result is a copy): a failure returns no body.
  CAD_CHECK(ops::round_hole(b, up, {150.0, 30.0}, 2.0, 1.0, kTol).body.faces.empty());
}
