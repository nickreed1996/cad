// coincident_faces_test.cpp — acceptance tests for T-336: faces_coincident in
// cad/ops/coincident_faces.hpp (D-034: a mate is checked against the written positions).
//
// - two placed plane faces lie in one plane and look at each other: a plate on a plate, shifted
//   sideways, turned, flipped over; a shaft standing on a plate; two shaft ends;
// - they do not: lifted (the gap is the lift), tilted (the gap is what the tilt moves the far
//   corner, of whichever face is larger), square to each other; a round face's own rim counts;
// - in one plane but looking the same way: same_way, not a pass;
// - the tolerance is the caller's and is a length; the boundary;
// - what is refused, and in which order.
#include "cad/ops/coincident_faces.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/math/mat3.hpp"
#include "cad/math/transform.hpp"
#include "cad/math/vec3.hpp"
#include "cad/model/build.hpp"
#include "cad/ops/concentric_faces.hpp"
#include "cad/topo/body.hpp"

namespace l = cad::lang;
namespace m = cad::model;
namespace t = cad::topo;
namespace o = cad::ops;
using cad::math::Transform;
using cad::math::Vec3;
using E = o::FaceMateError;

namespace {

struct Part {
  l::SyntaxTree tree;
  m::BuildResult r;
  bool ok = false;
};

Part build(const std::string& src) {
  Part p;
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(src), p.tree, d)) return p;
  p.r = m::build_part(p.tree, p.tree.root, 1e-6);
  p.ok = p.r.error == m::BuildError::none;
  return p;
}

// A block x by y by z with its corner at the origin: faces stock.top (z = its height, looking +Z),
// stock.bottom (z = 0, looking -Z), stock.side[-Y] and so on.
Part block(int x, int y, int z) {
  return build("part \"p\" {\n  units mm\n  process mill_3axis { stock block(" + std::to_string(x) + ", " + std::to_string(y) +
               ", " + std::to_string(z) + ") }\n}\n");
}

// A shaft about Z through the origin: "shaft.start" (a disc of radius 10 at z = 0, looking -Z),
// "shaft.end" (a disc of radius 6 at z = 50, looking +Z), "shaft.side[1]" (a cylinder).
Part shaft() {
  return build("part \"s\" {\n  units mm\n  op revolve \"shaft\" {\n    axis Z\n"
               "    profile polygon((0, 0), (10, 0), (10, 20), (6, 20), (6, 50), (0, 50))\n  }\n}\n");
}

t::FaceId face(const Part& p, std::string_view name) {
  for (std::size_t i = 0; i < p.r.state.names.size(); ++i) {
    if (p.r.state.names[i] == name) return t::make_handle<t::FaceTag>(static_cast<std::uint32_t>(i));
  }
  return t::FaceId{};
}

Transform move(double x, double y, double z) { return cad::math::translation(Vec3{x, y, z}); }

Transform turn(const double (&lin)[9], double x, double y, double z) {
  Transform r{};
  for (std::size_t i = 0; i < 9; ++i) r.linear.m[i / 3][i % 3] = lin[i];
  r.translation = Vec3{x, y, z};
  return r;
}

bool near(double a, double b) { return std::fabs(a - b) < 1e-9; }

const Transform kI{};

}  // namespace

CAD_TEST(the_enum) {
  CAD_CHECK(static_cast<int>(E::none) == 0 && static_cast<int>(E::bad_tol) == 1 && static_cast<int>(E::bad_face) == 2 &&
            static_cast<int>(E::wrong_surface) == 3 && static_cast<int>(E::bad_transform) == 4 &&
            static_cast<int>(E::apart) == 5 && static_cast<int>(E::same_way) == 6);
}

CAD_TEST(faces_that_meet) {
  const Part p = block(100, 60, 20);
  const Part s = shaft();
  CAD_REQUIRE(p.ok && s.ok);
  const t::Body& pb = p.r.state.body;
  const t::Body& sb = s.r.state.body;
  const t::FaceId top = face(p, "stock.top");
  const t::FaceId bottom = face(p, "stock.bottom");
  const t::FaceId front = face(p, "stock.side[-Y]");
  const t::FaceId back = face(p, "stock.side[+Y]");
  const t::FaceId start = face(s, "shaft.start");
  const t::FaceId end = face(s, "shaft.end");
  CAD_REQUIRE(top.valid() && bottom.valid() && front.valid() && back.valid() && start.valid() && end.valid());
  {  // a plate on a plate: the lower one's top, the upper one's bottom; either order; shifted sideways
    const o::FaceMate a = o::faces_coincident(pb, top, kI, pb, bottom, move(0, 0, 20), 1e-6);
    CAD_CHECK(a.error == E::none && near(a.gap, 0.0));
    const o::FaceMate b = o::faces_coincident(pb, bottom, move(0, 0, 20), pb, top, kI, 1e-6);
    CAD_CHECK(b.error == E::none && near(b.gap, 0.0));
    const o::FaceMate c = o::faces_coincident(pb, top, move(3, 4, 5), pb, bottom, move(500, -70, 25), 1e-6);
    CAD_CHECK(c.error == E::none && near(c.gap, 0.0));
  }
  {  // side by side: one's back (y = 60, looking +Y) against the other's front (y = 0, looking -Y)
    const o::FaceMate a = o::faces_coincident(pb, back, kI, pb, front, move(0, 60, 0), 1e-6);
    CAD_CHECK(a.error == E::none && near(a.gap, 0.0));
  }
  {  // turned a quarter turn about Z on top of the other
    const double z90[9] = {0, -1, 0, 1, 0, 0, 0, 0, 1};
    const o::FaceMate a = o::faces_coincident(pb, top, kI, pb, bottom, turn(z90, 80, 0, 20), 1e-6);
    CAD_CHECK(a.error == E::none && near(a.gap, 0.0));
  }
  {  // flipped over about X (y -> -y, z -> -z): its top now looks down and meets the other's top
    const double x180[9] = {1, 0, 0, 0, -1, 0, 0, 0, -1};
    const o::FaceMate a = o::faces_coincident(pb, top, kI, pb, top, turn(x180, 0, 60, 40), 1e-6);
    CAD_CHECK(a.error == E::none && near(a.gap, 0.0));
  }
  {  // a shaft standing on the plate, and two shafts end to end
    const o::FaceMate a = o::faces_coincident(pb, top, kI, sb, start, move(50, 30, 20), 1e-6);
    CAD_CHECK(a.error == E::none && near(a.gap, 0.0));
    const o::FaceMate b = o::faces_coincident(sb, end, kI, sb, start, move(0, 0, 50), 1e-6);
    CAD_CHECK(b.error == E::none && near(b.gap, 0.0));
  }
}

CAD_TEST(faces_that_do_not) {
  const Part p = block(100, 60, 20);
  const Part q = block(10, 10, 5);
  const Part s = shaft();
  CAD_REQUIRE(p.ok && q.ok && s.ok);
  const t::Body& pb = p.r.state.body;
  const t::Body& qb = q.r.state.body;
  const t::Body& sb = s.r.state.body;
  const t::FaceId top = face(p, "stock.top");
  const t::FaceId bottom = face(p, "stock.bottom");
  const t::FaceId front = face(p, "stock.side[-Y]");
  const t::FaceId qbottom = face(q, "stock.bottom");
  const t::FaceId start = face(s, "shaft.start");
  const t::FaceId end = face(s, "shaft.end");
  {  // lifted, or sunk in: the gap is the distance between the planes
    const o::FaceMate a = o::faces_coincident(pb, top, kI, pb, bottom, move(0, 0, 20.3), 1e-6);
    CAD_CHECK(a.error == E::apart && near(a.gap, 0.3));
    const o::FaceMate b = o::faces_coincident(pb, top, kI, pb, bottom, move(9, 9, 18), 1e-6);
    CAD_CHECK(b.error == E::apart && near(b.gap, 2.0));
  }
  {  // square to each other
    const o::FaceMate a = o::faces_coincident(pb, top, kI, pb, front, kI, 1e-6);
    CAD_CHECK(a.error == E::apart && near(a.gap, 60.0));
  }
  const double sn = 0.01;
  const double cs = std::sqrt(1.0 - sn * sn);
  const double lin[9] = {1, 0, 0, 0, cs, -sn, 0, sn, cs};
  {  // a small block on the big plate's top, tilted about the line y = 0, z = 20: the small block's
    // own far corners are 10 * sn off, but the plate's far corners (y = 60) are 60 * sn off the
    // small block's plane — whichever side the plate is written on
    const Transform tilt = turn(lin, 0, 0, 20);
    const o::FaceMate a = o::faces_coincident(pb, top, kI, qb, qbottom, tilt, 1e-6);
    CAD_CHECK(a.error == E::apart && near(a.gap, 60.0 * sn));
    const o::FaceMate b = o::faces_coincident(qb, qbottom, tilt, pb, top, kI, 1e-6);
    CAD_CHECK(b.error == E::apart && near(b.gap, 60.0 * sn));
    // with a tolerance above that it passes and reports the same gap
    const o::FaceMate c = o::faces_coincident(pb, top, kI, qb, qbottom, tilt, 1.0);
    CAD_CHECK(c.error == E::none && near(c.gap, 60.0 * sn));
  }
  {  // two discs, the upper tilted about its own X diameter: its only vertex is ON that diameter,
    // so it is the rim itself (radius 10) that shows the tilt
    const Transform tilt = turn(lin, 0, 0, 50);
    const o::FaceMate a = o::faces_coincident(sb, end, kI, sb, start, tilt, 1e-6);
    CAD_CHECK(a.error == E::apart && near(a.gap, 10.0 * sn));
    const o::FaceMate b = o::faces_coincident(sb, start, tilt, sb, end, kI, 1e-6);
    CAD_CHECK(b.error == E::apart && near(b.gap, 10.0 * sn));
    // tilted about its Y diameter instead
    const double liny[9] = {cs, 0, sn, 0, 1, 0, -sn, 0, cs};
    const o::FaceMate c = o::faces_coincident(sb, end, kI, sb, start, turn(liny, 0, 0, 50), 1e-6);
    CAD_CHECK(c.error == E::apart && near(c.gap, 10.0 * sn));
  }
}

CAD_TEST(in_one_plane_but_looking_the_same_way) {
  const Part p = block(100, 60, 20);
  CAD_REQUIRE(p.ok);
  const t::Body& pb = p.r.state.body;
  const t::FaceId top = face(p, "stock.top");
  const t::FaceId bottom = face(p, "stock.bottom");
  // two tops level with each other: flush, not face to face
  const o::FaceMate a = o::faces_coincident(pb, top, kI, pb, top, move(100, 0, 0), 1e-6);
  CAD_CHECK(a.error == E::same_way && near(a.gap, 0.0));
  const o::FaceMate b = o::faces_coincident(pb, bottom, kI, pb, bottom, kI, 1e-6);
  CAD_CHECK(b.error == E::same_way);
  {  // which way a face looks is its plane's normal, turned round when the face is `reversed`
    t::Body flipped = pb;
    t::at(flipped, top).reversed = true;
    CAD_CHECK(o::faces_coincident(flipped, top, kI, pb, top, move(100, 0, 0), 1e-6).error == E::none);
    CAD_CHECK(o::faces_coincident(pb, top, move(100, 0, 0), flipped, top, kI, 1e-6).error == E::none);
    CAD_CHECK(o::faces_coincident(flipped, top, kI, pb, bottom, move(0, 0, 20), 1e-6).error == E::same_way);
  }
  // not level: apart is the answer, whichever way they look
  const o::FaceMate c = o::faces_coincident(pb, top, kI, pb, top, move(100, 0, 1), 1e-6);
  CAD_CHECK(c.error == E::apart && near(c.gap, 1.0));
  // within the tolerance of level, and looking the same way
  const o::FaceMate d = o::faces_coincident(pb, top, kI, pb, top, move(100, 0, 0.25), 0.5);
  CAD_CHECK(d.error == E::same_way && near(d.gap, 0.0));
}

CAD_TEST(the_tolerance_is_a_length) {
  const Part p = block(100, 60, 20);
  CAD_REQUIRE(p.ok);
  const t::Body& pb = p.r.state.body;
  const t::FaceId top = face(p, "stock.top");
  const t::FaceId bottom = face(p, "stock.bottom");
  const auto lifted = [&](double dz, double tol) { return o::faces_coincident(pb, top, kI, pb, bottom, move(0, 0, 20.0 + dz), tol); };
  CAD_CHECK(lifted(0.25, 0.5).error == E::none && near(lifted(0.25, 0.5).gap, 0.25));
  CAD_CHECK(lifted(0.25, 0.25).error == E::none);   // a gap equal to tol passes
  CAD_CHECK(lifted(0.25, 0.2499).error == E::apart);
  CAD_CHECK(lifted(-0.25, 0.5).error == E::none && near(lifted(-0.25, 0.5).gap, 0.25));
}

CAD_TEST(what_is_refused) {
  const Part p = block(100, 60, 20);
  const Part s = shaft();
  CAD_REQUIRE(p.ok && s.ok);
  const t::Body& pb = p.r.state.body;
  const t::Body& sb = s.r.state.body;
  const t::FaceId top = face(p, "stock.top");
  const t::FaceId start = face(s, "shaft.start");
  const t::FaceId side = face(s, "shaft.side[1]");
  const t::FaceId none{};
  const t::FaceId far = t::make_handle<t::FaceTag>(static_cast<std::uint32_t>(pb.faces.size()));
  CAD_REQUIRE(side.valid());
  const Transform on = move(50, 30, 20);
  for (const double tol : {0.0, -1.0, std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()})
    CAD_CHECK(o::faces_coincident(pb, none, kI, sb, side, on, tol).error == E::bad_tol);
  CAD_CHECK(o::faces_coincident(pb, none, kI, sb, start, on, 1e-6).error == E::bad_face);
  CAD_CHECK(o::faces_coincident(pb, far, kI, sb, start, on, 1e-6).error == E::bad_face);
  CAD_CHECK(o::faces_coincident(pb, top, kI, sb, none, on, 1e-6).error == E::bad_face);
  {
    t::Body dead = pb;
    t::at(dead, top).alive = false;
    CAD_CHECK(o::faces_coincident(dead, top, kI, sb, start, on, 1e-6).error == E::bad_face);
    CAD_CHECK(o::faces_coincident(sb, start, on, dead, top, kI, 1e-6).error == E::bad_face);
  }
  // a cylinder is not a plane
  CAD_CHECK(o::faces_coincident(sb, side, kI, pb, top, kI, 1e-6).error == E::wrong_surface);
  CAD_CHECK(o::faces_coincident(pb, top, kI, sb, side, kI, 1e-6).error == E::wrong_surface);
  // side A is judged completely before side B
  CAD_CHECK(o::faces_coincident(sb, side, kI, pb, none, kI, 1e-6).error == E::wrong_surface);
  CAD_CHECK(o::faces_coincident(pb, none, kI, sb, side, kI, 1e-6).error == E::bad_face);
  // a transform that is no placement
  Transform flat{};
  flat.linear = cad::math::Mat3{};
  CAD_CHECK(o::faces_coincident(pb, top, flat, sb, start, on, 1e-6).error == E::bad_transform);
  CAD_CHECK(o::faces_coincident(pb, top, kI, sb, start, flat, 1e-6).error == E::bad_transform);
  CAD_CHECK(o::faces_coincident(sb, side, kI, sb, start, flat, 1e-6).error == E::wrong_surface);
  const Transform nan = move(0, 0, std::numeric_limits<double>::quiet_NaN());
  CAD_CHECK(o::faces_coincident(pb, top, kI, sb, start, nan, 1e-6).error == E::bad_transform);
  CAD_CHECK(o::faces_coincident(pb, top, nan, sb, start, on, 1e-6).error == E::bad_transform);
  CAD_CHECK(near(o::faces_coincident(pb, top, kI, sb, side, kI, 1e-6).gap, 0.0));
}
