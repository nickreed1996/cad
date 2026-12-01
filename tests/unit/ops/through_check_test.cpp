// through_check_test.cpp — acceptance tests for T-430: check_through_recess and check_recess's `through`
// box (cad/ops/through_check.hpp, cad/ops/recess_check.hpp; D-065 point 3).
//
// - check_recess with through: the box stops tol above the exit's plane, so the exit and what lies
//   under it are not in the way; without through, the same call refuses as before;
// - check_through_recess: a block; a hole onto the floor of a round recess from below; refusals on the
//   access face (as check_recess), in the way (a feature in the hole's column), on the exit (not
//   opposite, wrong depth, dead, the face itself, a rim too tight).
#include "cad/ops/through_check.hpp"
#include "cad_test.hpp"

#include <array>

#include "cad/geom/plane.hpp"
#include "cad/geom/ring2.hpp"
#include "cad/ops/recess_check.hpp"
#include "cad/ops/recess_op.hpp"
#include "cad/ops/stock.hpp"

namespace o = cad::ops;
namespace t = cad::topo;
namespace g = cad::geom;
namespace m = cad::math;

namespace {

constexpr double kTol = 1e-6;

t::Body block() { return o::make_stock({100.0, 60.0, 20.0}, kTol).body; }

t::Body with_bottom_recess(double x, double y, double r, double d) {
  const o::RecessOpResult rr = o::round_hole(block(), m::Vec3{0.0, 0.0, -1.0}, {x, y}, r, d, kTol);
  return rr.error == o::RecessOpError::none ? rr.body : t::Body{};
}

t::FaceId face_at(const t::Body& b, m::Vec3 n, m::Point3 p) { return o::detail::find_access_face(b, n, p, kTol); }

g::Ring ring_on(const t::Body& b, t::FaceId f, double x, double y, double z, double r) {
  const g::Plane P = b.planes[t::at(b, f).surface.index];
  const std::array<double, 2> c = g::project(P, m::Point3{x, y, z});
  return g::circle_ring(g::Point2{c[0], c[1]}, r).ring;
}

// The live face whose plane is z = level facing down.
t::FaceId down_face_at(const t::Body& b, double level) {
  for (std::size_t i = 0; i < b.faces.size(); ++i) {
    const t::FaceId f = t::make_handle<t::FaceTag>(i);
    const t::SurfaceRef s = t::at(b, f).surface;
    if (!t::at(b, f).alive || s.kind != t::SurfaceKind::plane) continue;
    const g::Plane& p = b.planes[s.index];
    if (!(p.normal.z > -1.0) && !(p.origin.z < level) && !(p.origin.z > level)) return f;
  }
  return t::FaceId{};
}

}  // namespace

CAD_TEST(the_through_box) {
  const t::Body b = block();
  const t::FaceId top = face_at(b, m::Vec3{0, 0, 1}, m::Point3{50, 30, 20});
  const g::Ring r = ring_on(b, top, 50, 30, 20, 3);
  // A recess 20 deep would touch the bottom; with through the box stops above it.
  CAD_CHECK(o::check_recess(b, top, r, 20.0, kTol).error == o::PlacementError::too_close);
  CAD_CHECK(o::check_recess(b, top, r, 20.0, kTol, false).error == o::PlacementError::too_close);
  CAD_CHECK(o::check_recess(b, top, r, 20.0, kTol, true).error == o::PlacementError::none);
  // A blind recess 10 deep is fine either way.
  CAD_CHECK(o::check_recess(b, top, r, 10.0, kTol, true).error == o::PlacementError::none);
  CAD_CHECK(o::check_recess(b, top, r, 10.0, kTol).error == o::PlacementError::none);
}

CAD_TEST(accepted) {
  {
    const t::Body b = block();
    const t::FaceId top = face_at(b, m::Vec3{0, 0, 1}, m::Point3{50, 30, 20});
    const t::FaceId bottom = face_at(b, m::Vec3{0, 0, -1}, m::Point3{50, 30, 0});
    const o::ThroughCheck c = o::check_through_recess(b, top, ring_on(b, top, 50, 30, 20, 3), bottom, 20.0, kTol);
    CAD_CHECK(c.error == o::ThroughCheckError::none);
    // A recess cut from below elsewhere does not matter.
    const t::Body e = with_bottom_recess(85, 30, 4, 5);
    const t::FaceId etop = face_at(e, m::Vec3{0, 0, 1}, m::Point3{50, 30, 20});
    const t::FaceId ebottom = face_at(e, m::Vec3{0, 0, -1}, m::Point3{50, 30, 0});
    CAD_CHECK(o::check_through_recess(e, etop, ring_on(e, etop, 50, 30, 20, 3), ebottom, 20.0, kTol).error ==
              o::ThroughCheckError::none);
  }
  {
    // Onto the floor of a 10 mm recess from below (z = 5): its rim holds the ring.
    const t::Body b = with_bottom_recess(50, 30, 10, 5);
    const t::FaceId top = face_at(b, m::Vec3{0, 0, 1}, m::Point3{50, 30, 20});
    const t::FaceId floor = down_face_at(b, 5.0);
    CAD_REQUIRE(floor.valid());
    CAD_CHECK(o::check_through_recess(b, top, ring_on(b, top, 50, 30, 20, 3), floor, 15.0, kTol).error ==
              o::ThroughCheckError::none);
  }
}

CAD_TEST(refused) {
  const t::Body b = block();
  const t::FaceId top = face_at(b, m::Vec3{0, 0, 1}, m::Point3{50, 30, 20});
  const t::FaceId bottom = face_at(b, m::Vec3{0, 0, -1}, m::Point3{50, 30, 0});
  const t::FaceId side = face_at(b, m::Vec3{0, -1, 0}, m::Point3{50, 0, 10});
  const g::Ring r = ring_on(b, top, 50, 30, 20, 3);
  // The access face's own conditions, as check_recess reports them: too near the side.
  {
    const o::ThroughCheck c = o::check_through_recess(b, top, ring_on(b, top, 2, 30, 20, 3), bottom, 20.0, kTol);
    CAD_CHECK(c.error == o::ThroughCheckError::face && c.face.error == o::PlacementError::crosses_edge);
  }
  // In the way: a small recess from below inside the hole's column.
  {
    const t::Body w = with_bottom_recess(50, 30, 2, 5);
    const t::FaceId wtop = face_at(w, m::Vec3{0, 0, 1}, m::Point3{50, 30, 20});
    const t::FaceId wbottom = face_at(w, m::Vec3{0, 0, -1}, m::Point3{80, 30, 0});
    const o::ThroughCheck c = o::check_through_recess(w, wtop, ring_on(w, wtop, 50, 30, 20, 3), wbottom, 20.0, kTol);
    CAD_CHECK(c.error == o::ThroughCheckError::face && c.face.error == o::PlacementError::too_close);
  }
  // The exit: not opposite, at another depth, the face itself, dead, out of range.
  CAD_CHECK(o::check_through_recess(b, top, r, side, 20.0, kTol).error == o::ThroughCheckError::bad_exit);
  CAD_CHECK(o::check_through_recess(b, top, r, bottom, 19.0, kTol).error == o::ThroughCheckError::bad_exit);
  CAD_CHECK(o::check_through_recess(b, top, r, bottom, 20.0 + 2.0 * kTol, kTol).error == o::ThroughCheckError::bad_exit);
  CAD_CHECK(o::check_through_recess(b, top, r, bottom, 20.0 + 0.5 * kTol, kTol).error == o::ThroughCheckError::none);
  CAD_CHECK(o::check_through_recess(b, top, r, top, 20.0, kTol).error == o::ThroughCheckError::bad_exit);
  CAD_CHECK(o::check_through_recess(b, top, r, t::FaceId{}, 20.0, kTol).error == o::ThroughCheckError::bad_exit);
  {
    t::Body d = b;
    t::at(d, bottom).alive = false;
    CAD_CHECK(o::check_through_recess(d, top, r, bottom, 20.0, kTol).error == o::ThroughCheckError::bad_exit);
  }
  // The wrong exit at the right depth: two rounded pockets cut from below, the ring over the second,
  // the first's floor given as the exit. No edge of that floor is near the ring, but the ring is not on
  // it.
  {
    const o::RecessOpResult p1 = o::rounded_pocket(block(), m::Vec3{0, 0, -1}, {25.0, 30.0}, {30.0, 20.0}, 3.0, 5.0, kTol);
    CAD_REQUIRE(p1.error == o::RecessOpError::none);
    const o::RecessOpResult p2 = o::rounded_pocket(p1.body, m::Vec3{0, 0, -1}, {75.0, 30.0}, {30.0, 20.0}, 3.0, 5.0, kTol);
    CAD_REQUIRE(p2.error == o::RecessOpError::none);
    const t::Body& w = p2.body;
    const t::FaceId wtop = face_at(w, m::Vec3{0, 0, 1}, m::Point3{50, 30, 20});
    const o::ThroughCheck right = o::check_through_recess(w, wtop, ring_on(w, wtop, 75, 30, 20, 3), p2.topo.floor, 15.0, kTol);
    CAD_CHECK(right.error == o::ThroughCheckError::none);
    const o::ThroughCheck wrong = o::check_through_recess(w, wtop, ring_on(w, wtop, 75, 30, 20, 3), p1.topo.floor, 15.0, kTol);
    CAD_CHECK(wrong.error == o::ThroughCheckError::exit_outside_face);
  }
  // A rim too tight: the floor of a 4 mm recess from below cannot hold a 3 mm ring's padded box
  // (its corners are 3 * sqrt 2 = 4.24 from the centre).
  {
    const t::Body n = with_bottom_recess(50, 30, 4, 5);
    const t::FaceId ntop = face_at(n, m::Vec3{0, 0, 1}, m::Point3{50, 30, 20});
    const t::FaceId nfloor = down_face_at(n, 5.0);
    CAD_REQUIRE(nfloor.valid());
    const o::ThroughCheck c = o::check_through_recess(n, ntop, ring_on(n, ntop, 50, 30, 20, 3), nfloor, 15.0, kTol);
    CAD_CHECK(c.error == o::ThroughCheckError::exit_crosses_edge);
    // index: the rim's edge, the one edge of the floor's loop.
    const t::CoedgeId c0 = t::at(n, t::at(n, nfloor).first_loop).first;
    CAD_CHECK(c.index == t::at(n, c0).edge.index);
  }
}
