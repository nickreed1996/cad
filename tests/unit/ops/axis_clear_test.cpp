// axis_clear_test.cpp — acceptance tests for T-296: clears_axis and frame_on_axis
// (cad/ops/axis_clear.hpp): is a face of a body clear of everything within `reach` of an axis?
//
// The body: a turned solid about the Z axis (or about another line, on a tilted base) —
//   section 0  cone      radius 9 -> 10, z 0..1    (a chamfer; its narrow radius is 9)
//   section 1  cylinder  radius 10,      z 1..21
//   shoulder             radii 10 and 6, z = 21
//   section 2  cylinder  radius 6,       z 21..51
//   section 3  cone      radius 6 -> 4,  z 51..56  (its narrow radius is 4)
// with a start disc (radius 9) and an end disc (radius 4).
//
// - an unreversed cylinder on the axis is clear when its radius > reach, strictly;
// - an unreversed cone on the axis is clear when its NARROW radius > reach, strictly;
// - a shoulder is clear when every one of its circles has radius > reach; a disc never is;
// - a reversed cylinder or cone, a dead face and a face that does not exist are not clear;
// - an axis beside the body's, or tilted against it, clears nothing; exactly tol away still does;
// - the axis may point either way, and the body may stand on any plane.
#include "cad/ops/axis_clear.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "cad/geom/plane.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/ops/turned_solid.hpp"
#include "cad/topo/body.hpp"

namespace g = cad::geom;
namespace o = cad::ops;
namespace t = cad::topo;
using cad::math::Point3;
using cad::math::Vec3;
using K = o::TurnFaceKind;

namespace {

const double kTol = 1e-6;

struct Shaft {
  t::Body body;
  t::FaceId chamfer, big, shoulder, small, taper, start, end;
  bool ok = false;
};

t::FaceId find(const o::TurnedSolidBuild& r, K kind, std::uint32_t section) {
  for (std::size_t f = 0; f < r.faces.size(); ++f)
    if (r.faces[f].kind == kind && r.faces[f].section == section) return t::make_handle<t::FaceTag>(f);
  return t::FaceId{};
}

Shaft shaft(const g::Plane& base, double cu, double cv) {
  const std::vector<o::TurnSection> s = {{9, 10, 1}, {10, 10, 20}, {6, 6, 30}, {6, 4, 5}};
  o::TurnedSolidBuild r = o::make_turned_solid(base, cu, cv, s, kTol);
  Shaft out;
  out.ok = r.error == o::TurnedSolidError::none && r.faces.size() == 7u;
  if (!out.ok) return out;
  out.chamfer = find(r, K::wall, 0);
  out.big = find(r, K::wall, 1);
  out.shoulder = find(r, K::shoulder, 1);
  out.small = find(r, K::wall, 2);
  out.taper = find(r, K::wall, 3);
  out.start = find(r, K::start, 0);
  out.end = find(r, K::end, 3);
  out.ok = out.chamfer.valid() && out.big.valid() && out.shoulder.valid() && out.small.valid() && out.taper.valid() &&
           out.start.valid() && out.end.valid();
  out.body = std::move(r.body);
  return out;
}

const Point3 kO{0, 0, 0};
const Vec3 kZ{0, 0, 1};

}  // namespace

CAD_TEST(a_cylinder) {
  const Shaft s = shaft(g::Plane{}, 0, 0);
  CAD_REQUIRE(s.ok);
  CAD_CHECK(o::clears_axis(s.body, s.big, kO, kZ, 9.9, kTol));
  CAD_CHECK(o::clears_axis(s.body, s.big, kO, kZ, 0.0, kTol));
  CAD_CHECK(!o::clears_axis(s.body, s.big, kO, kZ, 10.0, kTol));  // strict
  CAD_CHECK(!o::clears_axis(s.body, s.big, kO, kZ, 10.1, kTol));
  CAD_CHECK(o::clears_axis(s.body, s.small, kO, kZ, 5.9, kTol));
  CAD_CHECK(!o::clears_axis(s.body, s.small, kO, kZ, 6.0, kTol));
  CAD_CHECK(!o::clears_axis(s.body, s.small, kO, kZ, 9.0, kTol));
}

CAD_TEST(a_cone_by_its_narrow_radius) {
  const Shaft s = shaft(g::Plane{}, 0, 0);
  CAD_REQUIRE(s.ok);
  // widening 9 -> 10
  CAD_CHECK(o::clears_axis(s.body, s.chamfer, kO, kZ, 8.9, kTol));
  CAD_CHECK(!o::clears_axis(s.body, s.chamfer, kO, kZ, 9.0, kTol));
  CAD_CHECK(!o::clears_axis(s.body, s.chamfer, kO, kZ, 9.5, kTol));  // inside the wide end only
  // narrowing 6 -> 4
  CAD_CHECK(o::clears_axis(s.body, s.taper, kO, kZ, 3.9, kTol));
  CAD_CHECK(!o::clears_axis(s.body, s.taper, kO, kZ, 4.0, kTol));
  CAD_CHECK(!o::clears_axis(s.body, s.taper, kO, kZ, 5.0, kTol));
}

CAD_TEST(a_shoulder_and_a_disc) {
  Shaft s = shaft(g::Plane{}, 0, 0);
  CAD_REQUIRE(s.ok);
  CAD_CHECK(o::clears_axis(s.body, s.shoulder, kO, kZ, 5.9, kTol));
  CAD_CHECK(!o::clears_axis(s.body, s.shoulder, kO, kZ, 6.0, kTol));
  CAD_CHECK(!o::clears_axis(s.body, s.shoulder, kO, kZ, 7.0, kTol));  // between its two circles
  CAD_CHECK(!o::clears_axis(s.body, s.shoulder, kO, kZ, 11.0, kTol));
  // a disc has one circle: whatever goes along the axis goes through it
  CAD_CHECK(!o::clears_axis(s.body, s.start, kO, kZ, 1.0, kTol));
  CAD_CHECK(!o::clears_axis(s.body, s.end, kO, kZ, 1.0, kTol));
  CAD_CHECK(!o::clears_axis(s.body, s.end, kO, kZ, 0.0, kTol));
  // a plane face is judged by its circles alone, whichever way it faces
  t::at(s.body, s.shoulder).reversed = !t::at(s.body, s.shoulder).reversed;
  CAD_CHECK(o::clears_axis(s.body, s.shoulder, kO, kZ, 5.9, kTol));
  CAD_CHECK(!o::clears_axis(s.body, s.shoulder, kO, kZ, 6.0, kTol));
}

CAD_TEST(faces_that_are_never_clear) {
  Shaft s = shaft(g::Plane{}, 0, 0);
  CAD_REQUIRE(s.ok);
  CAD_CHECK(!o::clears_axis(s.body, t::FaceId{}, kO, kZ, 1.0, kTol));
  CAD_CHECK(!o::clears_axis(s.body, t::make_handle<t::FaceTag>(7), kO, kZ, 1.0, kTol));
  // reversed: the wall of a hole — material is outside it
  t::at(s.body, s.big).reversed = true;
  t::at(s.body, s.taper).reversed = true;
  CAD_CHECK(!o::clears_axis(s.body, s.big, kO, kZ, 1.0, kTol));
  CAD_CHECK(!o::clears_axis(s.body, s.taper, kO, kZ, 1.0, kTol));
  CAD_CHECK(o::clears_axis(s.body, s.small, kO, kZ, 1.0, kTol));
  // dead
  t::at(s.body, s.small).alive = false;
  t::at(s.body, s.shoulder).alive = false;
  CAD_CHECK(!o::clears_axis(s.body, s.small, kO, kZ, 1.0, kTol));
  CAD_CHECK(!o::clears_axis(s.body, s.shoulder, kO, kZ, 1.0, kTol));
}

CAD_TEST(the_axis_must_be_the_faces_own) {
  const Shaft s = shaft(g::Plane{}, 0, 0);
  CAD_REQUIRE(s.ok);
  const t::FaceId all[5] = {s.chamfer, s.big, s.shoulder, s.small, s.taper};
  // any point of the axis will do, and either direction
  for (const t::FaceId f : all) {
    CAD_CHECK(o::clears_axis(s.body, f, Point3{0, 0, 56}, kZ, 1.0, kTol));
    CAD_CHECK(o::clears_axis(s.body, f, Point3{0, 0, -3}, Vec3{0, 0, -1}, 1.0, kTol));
  }
  // beside the axis
  for (const t::FaceId f : all) {
    CAD_CHECK(!o::clears_axis(s.body, f, Point3{1, 0, 0}, kZ, 1.0, kTol));
    CAD_CHECK(!o::clears_axis(s.body, f, Point3{0, -0.001, 30}, kZ, 1.0, kTol));
  }
  // exactly tol beside it still counts; just past it does not
  for (const t::FaceId f : all) {
    CAD_CHECK(o::clears_axis(s.body, f, Point3{0.5, 0, 0}, kZ, 1.0, 0.5));
    CAD_CHECK(!o::clears_axis(s.body, f, Point3{0.625, 0, 0}, kZ, 1.0, 0.5));
  }
  // tilted by 0.01 rad about a point of the axis
  const Vec3 tilt{std::sin(0.01), 0.0, std::cos(0.01)};
  for (const t::FaceId f : all) CAD_CHECK(!o::clears_axis(s.body, f, Point3{0, 0, 30}, tilt, 1.0, 1e-3));
  // ... also when the tilted line passes through the face's own frame origin (the big cylinder's
  // is at z = 1), and when it passes one unit along its axis from there instead
  CAD_CHECK(!o::clears_axis(s.body, s.big, Point3{0, 0, 1}, tilt, 1.0, 1e-3));
  CAD_CHECK(!o::clears_axis(s.body, s.big, Point3{0, 0, 2}, tilt, 1.0, 1e-3));
  CAD_CHECK(o::clears_axis(s.body, s.big, Point3{0, 0, 2}, tilt, 1.0, 0.05));
}

CAD_TEST(frame_on_axis_itself) {
  const g::Plane f{Point3{1, 2, 3}, Vec3{1, 0, 0}, Vec3{0, 1, 0}, Vec3{0, 0, 1}};
  CAD_CHECK(o::frame_on_axis(f, Point3{1, 2, 3}, kZ, kTol));
  CAD_CHECK(o::frame_on_axis(f, Point3{1, 2, -40}, Vec3{0, 0, -1}, kTol));
  CAD_CHECK(!o::frame_on_axis(f, Point3{1, 2.5, 3}, kZ, kTol));
  CAD_CHECK(o::frame_on_axis(f, Point3{1, 2.5, 3}, kZ, 0.5));
  CAD_CHECK(!o::frame_on_axis(f, Point3{1, 2.5, 3}, kZ, 0.25));
  // through the frame's origin but across its normal: the point one unit along is 1 away
  CAD_CHECK(!o::frame_on_axis(f, Point3{1, 2, 3}, Vec3{1, 0, 0}, 0.5));
  CAD_CHECK(o::frame_on_axis(f, Point3{1, 2, 3}, Vec3{1, 0, 0}, 1.0));
  // through the point one unit along but not through the origin
  CAD_CHECK(!o::frame_on_axis(f, Point3{1, 2, 4}, Vec3{1, 0, 0}, 0.5));
}

CAD_TEST(on_another_plane) {
  // A base through (5, -2, 7) whose normal is (0, 0.6, 0.8); the shaft's axis is at (3, -4) in it.
  const g::Plane base{Point3{5, -2, 7}, Vec3{1, 0, 0}, Vec3{0, 0.8, -0.6}, Vec3{0, 0.6, 0.8}};
  const Shaft s = shaft(base, 3, -4);
  CAD_REQUIRE(s.ok);
  const Point3 c = g::point_at(base, 3, -4) + base.normal * 12.5;
  const Vec3 n = base.normal;
  const double tol = 1e-9;  // the frames are computed, so not exactly on the line
  CAD_CHECK(o::clears_axis(s.body, s.big, c, n, 9.9, tol) && !o::clears_axis(s.body, s.big, c, n, 10.1, tol));
  CAD_CHECK(o::clears_axis(s.body, s.chamfer, c, n, 8.9, tol) && !o::clears_axis(s.body, s.chamfer, c, n, 9.1, tol));
  CAD_CHECK(o::clears_axis(s.body, s.taper, c, -n, 3.9, tol) && !o::clears_axis(s.body, s.taper, c, -n, 4.1, tol));
  CAD_CHECK(o::clears_axis(s.body, s.shoulder, c, n, 5.9, tol) && !o::clears_axis(s.body, s.shoulder, c, n, 6.1, tol));
  CAD_CHECK(!o::clears_axis(s.body, s.end, c, n, 1.0, tol));
  // the Z axis is not this body's
  CAD_CHECK(!o::clears_axis(s.body, s.big, kO, kZ, 1.0, tol));
}
