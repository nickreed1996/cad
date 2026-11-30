// through_exit_test.cpp — acceptance tests for T-431: find_exit_face, the face a through hole lands on
// (cad/ops/through_exit.hpp; D-065 point 2).
//
// - a block: from the top, the bottom at the block's height; from a pocket's floor, the bottom below it;
// - a round recess cut from below: a hole over it lands on its floor (the nearest); beside it, on the
//   bottom; over a smaller one (the ring outside its circle), on the bottom;
// - in_face_region: a disc's rim and a circle hole loop by distance, with tol;
// - no exit and bad input give an invalid face.
#include "cad/ops/through_exit.hpp"
#include "cad_test.hpp"

#include <array>
#include <cmath>
#include <limits>

#include "cad/geom/plane.hpp"
#include "cad/geom/ring2.hpp"
#include "cad/ops/recess_op.hpp"
#include "cad/ops/stock.hpp"
#include "cad/topo/body.hpp"

namespace o = cad::ops;
namespace t = cad::topo;
namespace g = cad::geom;
namespace m = cad::math;

namespace {

constexpr double kTol = 1e-6;

t::Body block() { return o::make_stock({100.0, 60.0, 20.0}, kTol).body; }

// A recess cut from the bottom (access -Z) at (x, y), radius r, depth d.
t::Body with_bottom_recess(double x, double y, double r, double d) {
  const o::RecessOpResult rr = o::round_hole(block(), m::Vec3{0.0, 0.0, -1.0}, {x, y}, r, d, kTol);
  return rr.error == o::RecessOpError::none ? rr.body : t::Body{};
}

t::FaceId face_at(const t::Body& b, m::Vec3 n, m::Point3 p) { return o::detail::find_access_face(b, n, p, kTol); }

// The circle of radius r about (x, y) on face f (whose plane holds the point (x, y, z)), in f's frame.
g::Ring ring_on(const t::Body& b, t::FaceId f, double x, double y, double z, double r) {
  const g::Plane P = b.planes[t::at(b, f).surface.index];
  const std::array<double, 2> c = g::project(P, m::Point3{x, y, z});
  return g::circle_ring(g::Point2{c[0], c[1]}, r).ring;
}

bool same(double a, double b) { return !(a < b) && !(a > b); }

}  // namespace

CAD_TEST(a_block) {
  const t::Body b = block();
  const t::FaceId top = face_at(b, m::Vec3{0, 0, 1}, m::Point3{50, 30, 20});
  const t::FaceId bottom = face_at(b, m::Vec3{0, 0, -1}, m::Point3{50, 30, 0});
  CAD_REQUIRE(top.valid() && bottom.valid());
  const o::ExitFace e = o::find_exit_face(b, top, ring_on(b, top, 50, 30, 20, 3), kTol);
  CAD_CHECK(e.face == bottom && same(e.depth, 20.0));
  // And back up from the bottom: the top.
  const o::ExitFace up = o::find_exit_face(b, bottom, ring_on(b, bottom, 50, 30, 0, 3), kTol);
  CAD_CHECK(up.face == top && same(up.depth, 20.0));
  // From the side -Y: the side +Y, 60 away.
  const t::FaceId front = face_at(b, m::Vec3{0, -1, 0}, m::Point3{50, 0, 10});
  const t::FaceId back = face_at(b, m::Vec3{0, 1, 0}, m::Point3{50, 60, 10});
  CAD_REQUIRE(front.valid() && back.valid());
  const o::ExitFace across = o::find_exit_face(b, front, ring_on(b, front, 50, 0, 10, 2), kTol);
  CAD_CHECK(across.face == back && same(across.depth, 60.0));
}

CAD_TEST(from_a_pocket_floor) {
  const o::RecessOpResult p = o::rounded_pocket(block(), m::Vec3{0, 0, 1}, {50.0, 30.0}, {40.0, 20.0}, 3.0, 5.0, kTol);
  CAD_REQUIRE(p.error == o::RecessOpError::none);
  const t::Body& b = p.body;
  const t::FaceId floor = p.topo.floor;
  const t::FaceId bottom = face_at(b, m::Vec3{0, 0, -1}, m::Point3{50, 30, 0});
  const o::ExitFace e = o::find_exit_face(b, floor, ring_on(b, floor, 50, 30, 15, 3), kTol);
  CAD_CHECK(e.face == bottom && same(e.depth, 15.0));
}

CAD_TEST(over_a_recess_from_below) {
  // A 10 mm radius recess 5 deep from below at (50, 30): its floor at z = 5 faces down.
  const t::Body b = with_bottom_recess(50, 30, 10, 5);
  CAD_REQUIRE(!b.faces.empty());
  const t::FaceId top = face_at(b, m::Vec3{0, 0, 1}, m::Point3{50, 30, 20});
  const t::FaceId bottom = face_at(b, m::Vec3{0, 0, -1}, m::Point3{80, 30, 0});
  CAD_REQUIRE(top.valid() && bottom.valid());
  const o::ExitFace over = o::find_exit_face(b, top, ring_on(b, top, 50, 30, 20, 3), kTol);
  CAD_REQUIRE(over.face.valid());
  CAD_CHECK(!(over.face == bottom) && same(over.depth, 15.0));
  // The floor is the recess's: a disc at z = 5.
  const g::Plane fp = b.planes[t::at(b, over.face).surface.index];
  CAD_CHECK(same(fp.origin.z, 5.0) && same(fp.normal.z, -1.0));
  // Beside it: the bottom.
  const o::ExitFace beside = o::find_exit_face(b, top, ring_on(b, top, 80, 30, 20, 3), kTol);
  CAD_CHECK(beside.face == bottom && same(beside.depth, 20.0));
  // A ring whose first point is just inside the disc's rim, by more than tol: the floor; on the rim
  // within tol: not the floor (nor the bottom: the point is not outside the bottom's hole by tol).
  // circle_ring starts at angle 0: the first point is (x + r, y).
  const o::ExitFace in = o::find_exit_face(b, top, ring_on(b, top, 50, 30, 20, 9.99), kTol);
  CAD_CHECK(in.face == over.face);
  const o::ExitFace rim = o::find_exit_face(b, top, ring_on(b, top, 50, 30, 20, 10.0), kTol);
  CAD_CHECK(!rim.face.valid());
  // Within tol of the rim on either side: neither face.
  CAD_CHECK(!o::find_exit_face(b, top, ring_on(b, top, 50, 30, 20, 10.0 - 0.5 * kTol), kTol).face.valid());
  CAD_CHECK(!o::find_exit_face(b, top, ring_on(b, top, 50, 30, 20, 10.0 + 0.5 * kTol), kTol).face.valid());
  const o::ExitFace past = o::find_exit_face(b, top, ring_on(b, top, 50, 30, 20, 10.01), kTol);
  CAD_CHECK(past.face == bottom && same(past.depth, 20.0));
}

CAD_TEST(through_a_pocket_from_the_side) {
  // A rounded pocket 40 x 20 at (50, 30), 5 deep: its walls at y = 20 (facing +Y) and y = 40 (facing
  // -Y), between z = 15 and 20, x 33 to 67 straight.
  const o::RecessOpResult p = o::rounded_pocket(block(), m::Vec3{0, 0, 1}, {50.0, 30.0}, {40.0, 20.0}, 3.0, 5.0, kTol);
  CAD_REQUIRE(p.error == o::RecessOpError::none);
  const t::Body& b = p.body;
  const t::FaceId front = face_at(b, m::Vec3{0, -1, 0}, m::Point3{50, 0, 10});
  const t::FaceId back = face_at(b, m::Vec3{0, 1, 0}, m::Point3{50, 60, 10});
  CAD_REQUIRE(front.valid() && back.valid());
  // From the front at mid-height of the pocket: the near wall (facing +Y, 20 away), not the back (60).
  const o::ExitFace e = o::find_exit_face(b, front, ring_on(b, front, 50, 0, 17.5, 1), kTol);
  CAD_REQUIRE(e.face.valid());
  CAD_CHECK(!(e.face == back) && same(e.depth, 20.0));
  const g::Plane wp = b.planes[t::at(b, e.face).surface.index];
  CAD_CHECK(same(wp.normal.y, 1.0) && same(wp.origin.y, 20.0));
  // From the far wall (facing -Y, at y = 40) into the material: the back, 20 away; the near wall faces
  // the same way as the exit would need but lies behind the access face, so it does not count.
  const t::FaceId far_wall = [&] {
    for (const t::FaceId w : p.topo.walls) {
      const t::SurfaceRef s = t::at(b, w).surface;
      if (s.kind == t::SurfaceKind::plane && same(b.planes[s.index].normal.y, -1.0)) return w;
    }
    return t::FaceId{};
  }();
  CAD_REQUIRE(far_wall.valid());
  const o::ExitFace out = o::find_exit_face(b, far_wall, ring_on(b, far_wall, 50, 40, 17.5, 1), kTol);
  CAD_CHECK(out.face == back && same(out.depth, 20.0));
}

CAD_TEST(over_a_smaller_recess) {
  // A 2 mm recess from below; the ring's first point (radius 3) is outside it: the bottom.
  const t::Body b = with_bottom_recess(50, 30, 2, 5);
  CAD_REQUIRE(!b.faces.empty());
  const t::FaceId top = face_at(b, m::Vec3{0, 0, 1}, m::Point3{50, 30, 20});
  const t::FaceId bottom = face_at(b, m::Vec3{0, 0, -1}, m::Point3{80, 30, 0});
  const o::ExitFace e = o::find_exit_face(b, top, ring_on(b, top, 50, 30, 20, 3), kTol);
  CAD_CHECK(e.face == bottom && same(e.depth, 20.0));
}

CAD_TEST(none) {
  const t::Body b = block();
  const t::FaceId top = face_at(b, m::Vec3{0, 0, 1}, m::Point3{50, 30, 20});
  const g::Ring r = ring_on(b, top, 50, 30, 20, 3);
  // Outside the block: no face below holds the point.
  CAD_CHECK(!o::find_exit_face(b, top, ring_on(b, top, 150, 30, 20, 3), kTol).face.valid());
  // Bad input.
  CAD_CHECK(!o::find_exit_face(b, t::FaceId{}, r, kTol).face.valid());
  CAD_CHECK(!o::find_exit_face(b, top, g::Ring{}, kTol).face.valid());
  for (const double bad : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN()})
    CAD_CHECK(!o::find_exit_face(b, top, r, bad).face.valid());
  // A dead face.
  t::Body d = b;
  t::at(d, top).alive = false;
  CAD_CHECK(!o::find_exit_face(d, top, r, kTol).face.valid());
  // A dead face is not an exit: with the bottom marked dead, nothing.
  t::Body e = b;
  const t::FaceId bottom = face_at(b, m::Vec3{0, 0, -1}, m::Point3{50, 30, 0});
  t::at(e, bottom).alive = false;
  CAD_CHECK(!o::find_exit_face(e, top, r, kTol).face.valid());
}
