// ring_clear_test.cpp — acceptance tests for T-312: ring_clear in cad/ops/ring_clear.hpp (D-027) —
// is the ring of material a chamfer on a round edge removes clear of every other face?
//
// The ring: around the line through c along n, from radius r_lo to r_hi, from the plane through c
// down to `depth` below it (against n).
//
// - a plate with two holes and a pocket: the ring around one hole's mouth is clear until it
//   reaches the other hole, the pocket, or the plate's side; faces below the ring's depth and
//   faces above the plane do not count;
// - a stepped shaft: the ring at the shoulder's outer rim is clear of the thin section that rises
//   through its middle, because a coaxial cylinder is judged by its radius, not by its box;
// - the skip list; the first face in the way, in index order; the argument errors.
#include "cad/ops/ring_clear.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

#include "cad/geom/plane.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/ops/cylinder_solid.hpp"
#include "cad/ops/recess_op.hpp"
#include "cad/ops/stock.hpp"
#include "cad/ops/turned_solid.hpp"
#include "cad/topo/body.hpp"

namespace t = cad::topo;
namespace g = cad::geom;
namespace ops = cad::ops;
using cad::math::Point3;
using cad::math::Vec3;
using E = ops::RingClearError;
using Skip = std::vector<t::FaceId>;

namespace {

const double kTol = 1e-6;
const double kInf = std::numeric_limits<double>::infinity();
const double kNan = std::numeric_limits<double>::quiet_NaN();
const Vec3 kUp{0.0, 0.0, 1.0};

// A plate 100 x 60 x 20 with hole A (radius 3, 10 deep) at (30, 30), hole B (radius 3, 10 deep) at
// (42, 30) and a pocket 20 x 10, 4 deep, with corners of radius 2, centred on (70, 30) — so its
// -X wall is at x = 60.
struct Plate {
  t::Body body;
  t::FaceId top;
  ops::RecessTopology a, b, pocket;
  bool ok = false;
};

Plate plate() {
  Plate p;
  const ops::RecessOpResult ra = ops::round_hole(ops::make_stock({100.0, 60.0, 20.0}, kTol).body, kUp, {30.0, 30.0}, 3.0, 10.0, kTol);
  if (ra.error != ops::RecessOpError::none) return p;
  const ops::RecessOpResult rb = ops::round_hole(ra.body, kUp, {42.0, 30.0}, 3.0, 10.0, kTol);
  if (rb.error != ops::RecessOpError::none) return p;
  const ops::RecessOpResult rp = ops::rounded_pocket(rb.body, kUp, {70.0, 30.0}, {20.0, 10.0}, 2.0, 4.0, kTol);
  if (rp.error != ops::RecessOpError::none) return p;
  p.body = rp.body;
  p.top = ra.face;
  p.a = ra.topo;
  p.b = rb.topo;
  p.pocket = rp.topo;
  p.ok = true;
  return p;
}

bool clear(const ops::RingClear& r) { return r.error == E::none && !r.face.valid(); }
bool blocked_by(const ops::RingClear& r, t::FaceId f) { return r.error == E::blocked && r.face == f; }
bool blocked(const ops::RingClear& r) { return r.error == E::blocked && r.face.valid(); }

}  // namespace

CAD_TEST(around_a_hole_in_a_plate) {
  const Plate p = plate();
  CAD_REQUIRE(p.ok);
  const Point3 ca{30.0, 30.0, 20.0};
  const Skip skip = {p.top, p.a.walls[0]};
  // A 1 mm chamfer on hole A's mouth: the ring from 3 to 4, 1 deep. Hole B's wall is 9 away.
  CAD_CHECK(clear(ops::ring_clear(p.body, ca, kUp, 3.0, 4.0, 1.0, skip, kTol)));
  CAD_CHECK(clear(ops::ring_clear(p.body, ca, kUp, 3.0, 8.9, 1.0, skip, kTol)));
  // Out to 9 it reaches hole B's wall (its box starts at x = 39).
  CAD_CHECK(blocked_by(ops::ring_clear(p.body, ca, kUp, 3.0, 9.0, 1.0, skip, kTol), p.b.walls[0]));
  CAD_CHECK(blocked_by(ops::ring_clear(p.body, ca, kUp, 3.0, 9.5, 1.0, skip, kTol), p.b.walls[0]));
  {  // a face that is not alive is not in the way
    t::Body dead = p.body;
    t::at(dead, p.b.walls[0]).alive = false;
    CAD_CHECK(clear(ops::ring_clear(dead, ca, kUp, 3.0, 9.5, 1.0, skip, kTol)));
  }
  // A ring that starts beyond hole B's box (its far corner is 15.3 away) and ends before the pocket
  // and the sides (30 away) is clear again; one that starts at 15.2 still meets that corner.
  CAD_CHECK(clear(ops::ring_clear(p.body, ca, kUp, 15.5, 29.0, 1.0, skip, kTol)));
  CAD_CHECK(blocked_by(ops::ring_clear(p.body, ca, kUp, 15.2, 29.0, 1.0, skip, kTol), p.b.walls[0]));
  // ... and one that reaches the plate's sides (30 away in y) or the pocket is not.
  CAD_CHECK(blocked(ops::ring_clear(p.body, ca, kUp, 15.5, 30.5, 1.0, skip, kTol)));
  // Depth: hole A's own floor is 10 down. A ring 9.9 deep is clear of it, one 10 deep is not.
  CAD_CHECK(clear(ops::ring_clear(p.body, ca, kUp, 0.0, 4.0, 9.9, skip, kTol)));
  CAD_CHECK(blocked_by(ops::ring_clear(p.body, ca, kUp, 0.0, 4.0, 10.0, skip, kTol), p.a.floor));
  // The floor is a plane face and is judged by its box, which holds the axis: it blocks a deep
  // ring even when the ring starts outside its disc. (Conservative: a refusal, never a wrong cut.)
  CAD_CHECK(blocked_by(ops::ring_clear(p.body, ca, kUp, 3.1, 4.0, 15.0, skip, kTol), p.a.floor));
  // Without the skip list the hole's own wall and the top face are in the way; the first by index wins.
  CAD_CHECK(blocked_by(ops::ring_clear(p.body, ca, kUp, 3.0, 4.0, 1.0, Skip{}, kTol), p.top));
  CAD_CHECK(blocked_by(ops::ring_clear(p.body, ca, kUp, 3.0, 4.0, 1.0, Skip{p.top}, kTol), p.a.walls[0]));
  // A coaxial cylinder is judged by its radius: hole A's wall (radius 3) does not block a ring from
  // 3.1 on, though its box reaches 4.24 from the axis at the corners.
  CAD_CHECK(clear(ops::ring_clear(p.body, ca, kUp, 3.1, 4.0, 1.0, Skip{p.top}, kTol)));
  CAD_CHECK(blocked_by(ops::ring_clear(p.body, ca, kUp, 2.5, 2.9, 1.0, Skip{p.top}, kTol), p.a.walls[0]) == false);
  CAD_CHECK(blocked_by(ops::ring_clear(p.body, ca, kUp, 2.5, 3.0, 1.0, Skip{p.top}, kTol), p.a.walls[0]));
}

CAD_TEST(the_pocket_and_the_sides) {
  const Plate p = plate();
  CAD_REQUIRE(p.ok);
  // Around hole B at (42, 30): the pocket's -X wall is at x = 60, 18 away; hole A's wall 9 away.
  const Point3 cb{42.0, 30.0, 20.0};
  const Skip skip = {p.top, p.b.walls[0]};
  CAD_CHECK(clear(ops::ring_clear(p.body, cb, kUp, 3.0, 4.0, 1.0, skip, kTol)));
  CAD_CHECK(blocked_by(ops::ring_clear(p.body, cb, kUp, 3.0, 9.5, 1.0, skip, kTol), p.a.walls[0]));
  CAD_CHECK(clear(ops::ring_clear(p.body, cb, kUp, 15.5, 17.9, 1.0, skip, kTol)));
  CAD_CHECK(blocked(ops::ring_clear(p.body, cb, kUp, 15.5, 18.5, 1.0, skip, kTol)));
  // The pocket is 4 deep: its floor is in the way of a deep ring, not of a shallow one — but its
  // walls are, at any depth.
  const ops::RingClear deep = ops::ring_clear(p.body, cb, kUp, 15.5, 22.0, 5.0, skip, kTol);
  CAD_CHECK(blocked(deep));
  // From below (n = -Z, the plane at z = 0): nothing but the bottom face and the sides is near.
  const Point3 under{42.0, 30.0, 0.0};
  CAD_CHECK(blocked(ops::ring_clear(p.body, under, Vec3{0.0, 0.0, -1.0}, 3.0, 4.0, 1.0, Skip{}, kTol)));  // the bottom face itself
  // Find the bottom face: the one that blocks with nothing skipped.
  const t::FaceId bottom = ops::ring_clear(p.body, under, Vec3{0.0, 0.0, -1.0}, 3.0, 4.0, 1.0, Skip{}, kTol).face;
  CAD_CHECK(clear(ops::ring_clear(p.body, under, Vec3{0.0, 0.0, -1.0}, 3.0, 4.0, 1.0, Skip{bottom}, kTol)));
  CAD_CHECK(clear(ops::ring_clear(p.body, under, Vec3{0.0, 0.0, -1.0}, 3.0, 4.0, 9.9, Skip{bottom}, kTol)));
  // 10 up from the bottom the holes begin (z = 10 to 20): hole B is on the axis, radius 3, and its
  // wall comes before its floor in face order.
  CAD_CHECK(blocked_by(ops::ring_clear(p.body, under, Vec3{0.0, 0.0, -1.0}, 2.0, 4.0, 10.0, Skip{bottom}, kTol), p.b.walls[0]));
  CAD_CHECK(blocked_by(ops::ring_clear(p.body, under, Vec3{0.0, 0.0, -1.0}, 3.5, 4.0, 10.0, Skip{bottom}, kTol), p.b.floor));
  CAD_CHECK(clear(ops::ring_clear(p.body, under, Vec3{0.0, 0.0, -1.0}, 3.1, 4.0, 9.9, Skip{bottom}, kTol)));
  // A plane above the ring's plane does not count: with the plane at z = 5, the top (z = 20) is
  // ignored even unskipped, and the sides are too far out.
  CAD_CHECK(clear(ops::ring_clear(p.body, Point3{50.0, 12.0, 5.0}, kUp, 1.0, 2.0, 1.0, Skip{}, kTol)));
  // Along +X from the plate's +X side (x = 100): the ring at (100, 30, 10).
  const ops::RingClear side = ops::ring_clear(p.body, Point3{100.0, 30.0, 10.0}, Vec3{1.0, 0.0, 0.0}, 1.0, 2.0, 1.0, Skip{}, kTol);
  CAD_REQUIRE(blocked(side));  // the +X side face itself
  CAD_CHECK(clear(ops::ring_clear(p.body, Point3{100.0, 30.0, 10.0}, Vec3{1.0, 0.0, 0.0}, 1.0, 2.0, 1.0, Skip{side.face}, kTol)));
  CAD_CHECK(blocked(ops::ring_clear(p.body, Point3{100.0, 30.0, 10.0}, Vec3{1.0, 0.0, 0.0}, 1.0, 10.5, 1.0, Skip{side.face}, kTol)));  // top and bottom, 10 away
  CAD_CHECK(clear(ops::ring_clear(p.body, Point3{100.0, 30.0, 10.0}, Vec3{1.0, 0.0, 0.0}, 1.0, 9.9, 1.0, Skip{side.face}, kTol)));
}

CAD_TEST(a_stepped_shaft) {
  // Radius 10 for z 0 .. 20, radius 6 for z 20 .. 50.
  const std::vector<ops::TurnSection> s = {{10.0, 10.0, 20.0}, {6.0, 6.0, 30.0}};
  const ops::TurnedSolidBuild tb = ops::make_turned_solid(g::Plane{}, 0.0, 0.0, s, kTol);
  CAD_REQUIRE(tb.error == ops::TurnedSolidError::none);
  const t::Body& b = tb.body;
  // The faces by what they are.
  t::FaceId thick{}, thin{}, shoulder{};
  for (std::size_t f = 0; f < b.faces.size(); ++f) {
    const t::FaceId id = t::make_handle<t::FaceTag>(static_cast<std::uint32_t>(f));
    const t::Face& fa = b.faces[f];
    if (fa.surface.kind == t::SurfaceKind::cylinder) (b.cylinders[fa.surface.index].radius > 8.0 ? thick : thin) = id;
    if (fa.surface.kind == t::SurfaceKind::plane && b.planes[fa.surface.index].origin.z > 19.0 && b.planes[fa.surface.index].origin.z < 21.0)
      shoulder = id;
  }
  CAD_REQUIRE(thick.valid() && thin.valid() && shoulder.valid());
  const Point3 c{0.0, 0.0, 20.0};
  const Skip skip = {shoulder, thick};
  // A chamfer on the shoulder's outer rim: the ring from 9 to 10. The thin section rises through
  // the middle of it — radius 6, well inside — and is not in the way; nor with a ring from 6.1.
  CAD_CHECK(clear(ops::ring_clear(b, c, kUp, 9.0, 10.0, 1.0, skip, kTol)));
  CAD_CHECK(clear(ops::ring_clear(b, c, kUp, 6.1, 10.0, 3.0, skip, kTol)));
  // A ring that reaches radius 6 is at the thin section's foot.
  CAD_CHECK(blocked_by(ops::ring_clear(b, c, kUp, 6.0, 10.0, 1.0, skip, kTol), thin));
  CAD_CHECK(blocked_by(ops::ring_clear(b, c, kUp, 5.0, 10.0, 1.0, skip, kTol), thin));
  // The ring at the shaft's end (z = 50), radius 5 to 6, is clear of everything but its own faces.
  const ops::RingClear end = ops::ring_clear(b, Point3{0.0, 0.0, 50.0}, kUp, 5.0, 6.0, 1.0, Skip{thin}, kTol);
  CAD_REQUIRE(blocked(end) && !(end.face == thin) && !(end.face == shoulder));  // the end face
  CAD_CHECK(clear(ops::ring_clear(b, Point3{0.0, 0.0, 50.0}, kUp, 5.0, 6.0, 1.0, Skip{thin, end.face}, kTol)));
  // 30 down from the end is the shoulder.
  CAD_CHECK(clear(ops::ring_clear(b, Point3{0.0, 0.0, 50.0}, kUp, 5.0, 6.0, 29.9, Skip{thin, end.face}, kTol)));
  CAD_CHECK(blocked_by(ops::ring_clear(b, Point3{0.0, 0.0, 50.0}, kUp, 5.0, 6.0, 30.0, Skip{thin, end.face}, kTol), shoulder));
  // An axis beside the shaft's: the thin wall is no longer coaxial and is judged by its box
  // (x, y from -6 to 6). From (8, 0) the box is 2 away and its far corner 15.2.
  const Point3 off{8.0, 0.0, 30.0};
  CAD_CHECK(clear(ops::ring_clear(b, off, kUp, 0.5, 1.9, 1.0, Skip{}, kTol)));
  CAD_CHECK(blocked_by(ops::ring_clear(b, off, kUp, 0.5, 2.1, 1.0, Skip{}, kTol), thin));
  CAD_CHECK(blocked_by(ops::ring_clear(b, off, kUp, 14.0, 15.0, 1.0, Skip{}, kTol), thin));
  CAD_CHECK(clear(ops::ring_clear(b, off, kUp, 15.5, 16.0, 1.0, Skip{}, kTol)));
}

CAD_TEST(the_arguments) {
  const Plate p = plate();
  CAD_REQUIRE(p.ok);
  const Point3 c{30.0, 30.0, 20.0};
  const Skip skip = {p.top, p.a.walls[0]};
  auto err = [&](Vec3 n, double lo, double hi, double depth, double tol) {
    const ops::RingClear r = ops::ring_clear(p.body, c, n, lo, hi, depth, skip, tol);
    return r.face.valid() ? E::blocked : r.error;
  };
  // The axis first: one of the six exact axis directions.
  for (const Vec3 n : {Vec3{0.0, 0.0, 0.0}, Vec3{0.0, 0.0, 2.0}, Vec3{0.6, 0.0, 0.8}, Vec3{1.0, 1.0, 0.0}, Vec3{0.0, kNan, 1.0}})
    CAD_CHECK(err(n, kNan, kNan, kNan, kNan) == E::bad_axis);
  // Then the numbers: tol and depth finite and above 0, 0 <= r_lo < r_hi, r_hi finite.
  for (const double tol : {0.0, -1.0, kInf, kNan}) CAD_CHECK(err(kUp, 3.0, 4.0, 1.0, tol) == E::bad_ring);
  for (const double lo : {-0.1, 4.0, 5.0, kNan, kInf}) CAD_CHECK(err(kUp, lo, 4.0, 1.0, kTol) == E::bad_ring);
  for (const double hi : {0.0, 3.0, kInf, kNan}) CAD_CHECK(err(kUp, 3.0, hi, 1.0, kTol) == E::bad_ring);
  for (const double depth : {0.0, -1.0, kInf, kNan}) CAD_CHECK(err(kUp, 3.0, 4.0, depth, kTol) == E::bad_ring);
  CAD_CHECK(err(kUp, 0.0, 4.0, 1.0, kTol) == E::none && err(kUp, 3.0, 4.0, 1.0, kTol) == E::none);
  // The tolerance widens the ring: a face exactly at its edge is in the way.
  CAD_CHECK(err(kUp, 3.0, 8.9, 1.0, kTol) == E::none && err(kUp, 3.0, 8.9, 1.0, 0.2) == E::blocked);
  // An empty body has nothing in the way.
  CAD_CHECK(clear(ops::ring_clear(t::Body{}, c, kUp, 3.0, 4.0, 1.0, Skip{}, kTol)));
}
