// concentric_faces_test.cpp — acceptance tests for T-334: faces_concentric in
// cad/ops/concentric_faces.hpp (D-034: a mate is checked against the written positions).
//
// - two placed round faces share an axis: the same part twice, stacked, turned a quarter turn and
//   moved back, flipped over; a shaft in a hole; a cone (a chamfered mouth) counts as round;
// - they do not: shifted sideways (the gap is the shift), tilted (the gap is what the tilt moves
//   the far end of the face), crossed;
// - the tolerance is the caller's and is a length; the boundary;
// - what is refused, and in which order: tol, face A, face B; a plane; a transform that is no
//   placement.
#include "cad/ops/concentric_faces.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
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

// A plate 100 x 60 x 20 with a hole 10 across, 12 deep at (50, 30), its mouth chamfered 0.5:
// faces "m.bore" (a cylinder from z = 8 to z = 19.5) and "lead.chamfer" (a cone).
Part plate() {
  return build("part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n  setup top { access +Z }\n"
               "  op hole \"m\" {\n    setup top\n    type drilled\n    diameter 10\n    depth 12\n"
               "    pattern grid(origin: (50, 30), pitch: (1, 1), count: (1, 1))\n  }\n"
               "  op chamfer \"lead\" {\n    edge m.bore & stock.top\n    size 0.5\n  }\n}\n");
}

// A shaft about Z through the origin: "shaft.side[1]" (radius 10, z 0 to 20), "shaft.side[2]" (radius 6).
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
            static_cast<int>(E::apart) == 5);
}

CAD_TEST(faces_that_share_an_axis) {
  const Part p = plate();
  const Part s = shaft();
  CAD_REQUIRE(p.ok && s.ok);
  const t::FaceId bore = face(p, "m.bore");
  const t::FaceId cone = face(p, "lead.chamfer");
  const t::FaceId s1 = face(s, "shaft.side[1]");
  const t::FaceId s2 = face(s, "shaft.side[2]");
  CAD_REQUIRE(bore.valid() && cone.valid() && s1.valid() && s2.valid());
  {  // the same part in the same place, and one stacked on the other
    const o::FaceMate a = o::faces_concentric(p.r.state.body, bore, kI, p.r.state.body, bore, kI, 1e-6);
    CAD_CHECK(a.error == E::none && near(a.gap, 0.0));
    const o::FaceMate b = o::faces_concentric(p.r.state.body, bore, kI, p.r.state.body, bore, move(0, 0, 40), 1e-6);
    CAD_CHECK(b.error == E::none && near(b.gap, 0.0));
    const o::FaceMate c = o::faces_concentric(p.r.state.body, bore, move(7, -3, 1), p.r.state.body, bore, move(7, -3, -90), 1e-6);
    CAD_CHECK(c.error == E::none && near(c.gap, 0.0));
  }
  {  // a quarter turn about Z takes the hole from (50, 30) to (-30, 50); moved back by (80, -20)
    const double z90[9] = {0, -1, 0, 1, 0, 0, 0, 0, 1};
    const o::FaceMate a = o::faces_concentric(p.r.state.body, bore, kI, p.r.state.body, bore, turn(z90, 80, -20, 5), 1e-6);
    CAD_CHECK(a.error == E::none && near(a.gap, 0.0));
    // without moving it back the two axes are parallel and far apart
    const o::FaceMate b = o::faces_concentric(p.r.state.body, bore, kI, p.r.state.body, bore, turn(z90, 0, 0, 0), 1e-6);
    CAD_CHECK(b.error == E::apart && near(b.gap, std::sqrt(80.0 * 80.0 + 20.0 * 20.0)));
  }
  {  // flipped over about X (y -> -y, z -> -z) and moved back by (0, 60): the axes point opposite ways
    const double x180[9] = {1, 0, 0, 0, -1, 0, 0, 0, -1};
    const o::FaceMate a = o::faces_concentric(p.r.state.body, bore, kI, p.r.state.body, bore, turn(x180, 0, 60, 20), 1e-6);
    CAD_CHECK(a.error == E::none && near(a.gap, 0.0));
  }
  {  // a shaft standing in the hole; either order; the shaft's two diameters with each other
    const o::FaceMate a = o::faces_concentric(p.r.state.body, bore, kI, s.r.state.body, s1, move(50, 30, 25), 1e-6);
    CAD_CHECK(a.error == E::none && near(a.gap, 0.0));
    const o::FaceMate b = o::faces_concentric(s.r.state.body, s2, move(50, 30, 25), p.r.state.body, bore, kI, 1e-6);
    CAD_CHECK(b.error == E::none && near(b.gap, 0.0));
    const o::FaceMate c = o::faces_concentric(s.r.state.body, s1, kI, s.r.state.body, s2, kI, 1e-6);
    CAD_CHECK(c.error == E::none && near(c.gap, 0.0));
  }
  {  // a cone is round too
    const o::FaceMate a = o::faces_concentric(p.r.state.body, cone, kI, s.r.state.body, s1, move(50, 30, 0), 1e-6);
    CAD_CHECK(a.error == E::none && near(a.gap, 0.0));
    const o::FaceMate b = o::faces_concentric(p.r.state.body, cone, kI, p.r.state.body, bore, kI, 1e-6);
    CAD_CHECK(b.error == E::none && near(b.gap, 0.0));
  }
}

CAD_TEST(faces_that_do_not) {
  const Part p = plate();
  const Part s = shaft();
  CAD_REQUIRE(p.ok && s.ok);
  const t::FaceId bore = face(p, "m.bore");
  const t::FaceId s1 = face(s, "shaft.side[1]");
  {  // shifted sideways: the gap is the shift, whichever side moved and whichever way
    const o::FaceMate a = o::faces_concentric(p.r.state.body, bore, kI, s.r.state.body, s1, move(50.5, 30, 0), 1e-6);
    CAD_CHECK(a.error == E::apart && near(a.gap, 0.5));
    const o::FaceMate b = o::faces_concentric(s.r.state.body, s1, move(50, 30, 0), p.r.state.body, bore, move(-3, 4, 9), 1e-6);
    CAD_CHECK(b.error == E::apart && near(b.gap, 5.0));
  }
  {  // tilted about the X direction through the hole's top centre (50, 30, 20): sin = 0.01
    const double sn = 0.01;
    const double cs = std::sqrt(1.0 - sn * sn);
    const double lin[9] = {1, 0, 0, 0, cs, -sn, 0, sn, cs};
    // the point (50, 30, 20) must stay: translation = c - R c
    const double ty = 30.0 - (cs * 30.0 - sn * 20.0);
    const double tz = 20.0 - (sn * 30.0 + cs * 20.0);
    const o::FaceMate a = o::faces_concentric(p.r.state.body, bore, kI, p.r.state.body, bore, turn(lin, 0, ty, tz), 1e-6);
    // the bore runs from z = 19.5 down to z = 8: its far end is 12 from the pivot
    CAD_CHECK(a.error == E::apart && near(a.gap, 12.0 * sn));
    // with a tolerance above that it passes, and reports the same gap
    const o::FaceMate b = o::faces_concentric(p.r.state.body, bore, kI, p.r.state.body, bore, turn(lin, 0, ty, tz), 0.2);
    CAD_CHECK(b.error == E::none && near(b.gap, 12.0 * sn));
  }
  {  // a long shaft tilted in a short hole: the shaft's far end (20 from the pivot) is what is farthest
    // off, whichever side the shaft is written on
    const double sn = 0.01;
    const double cs = std::sqrt(1.0 - sn * sn);
    const double lin[9] = {1, 0, 0, 0, cs, -sn, 0, sn, cs};
    // the shaft's own point (0, 0, 20) goes to the hole's top centre (50, 30, 20)
    const Transform tilt = turn(lin, 50.0, 30.0 + sn * 20.0, 20.0 - cs * 20.0);
    const o::FaceMate a = o::faces_concentric(p.r.state.body, bore, kI, s.r.state.body, s1, tilt, 1e-6);
    CAD_CHECK(a.error == E::apart && near(a.gap, 20.0 * sn));
    const o::FaceMate b = o::faces_concentric(s.r.state.body, s1, tilt, p.r.state.body, bore, kI, 1e-6);
    CAD_CHECK(b.error == E::apart && near(b.gap, 20.0 * sn));
  }
  {  // crossed: the shaft lying along X through the hole's axis
    const double y90[9] = {0, 0, 1, 0, 1, 0, -1, 0, 0};
    const o::FaceMate a = o::faces_concentric(p.r.state.body, bore, kI, s.r.state.body, s1, turn(y90, 50, 30, 10), 1e-6);
    CAD_CHECK(a.error == E::apart && a.gap > 1.0);
  }
}

CAD_TEST(the_tolerance_is_a_length) {
  const Part p = plate();
  const Part s = shaft();
  CAD_REQUIRE(p.ok && s.ok);
  const t::FaceId bore = face(p, "m.bore");
  const t::FaceId s1 = face(s, "shaft.side[1]");
  const auto at = [&](double dx, double tol) {
    return o::faces_concentric(p.r.state.body, bore, kI, s.r.state.body, s1, move(50.0 + dx, 30, 0), tol);
  };
  CAD_CHECK(at(0.25, 0.5).error == E::none && near(at(0.25, 0.5).gap, 0.25));
  CAD_CHECK(at(0.25, 0.25).error == E::none);   // a gap equal to tol passes
  CAD_CHECK(at(0.25, 0.2499).error == E::apart);
  CAD_CHECK(at(0.0, 1e-9).error == E::none);
}

CAD_TEST(what_is_refused) {
  const Part p = plate();
  const Part s = shaft();
  CAD_REQUIRE(p.ok && s.ok);
  const t::Body& pb = p.r.state.body;
  const t::Body& sb = s.r.state.body;
  const t::FaceId bore = face(p, "m.bore");
  const t::FaceId top = face(p, "stock.top");
  const t::FaceId s1 = face(s, "shaft.side[1]");
  const t::FaceId end = face(s, "shaft.end");
  const t::FaceId none{};
  const t::FaceId far = t::make_handle<t::FaceTag>(static_cast<std::uint32_t>(pb.faces.size()));
  CAD_REQUIRE(top.valid() && end.valid());
  // the tolerance, before anything else
  for (const double tol : {0.0, -1.0, std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()})
    CAD_CHECK(o::faces_concentric(pb, none, kI, sb, end, kI, tol).error == E::bad_tol);
  // a face that is not there
  CAD_CHECK(o::faces_concentric(pb, none, kI, sb, s1, kI, 1e-6).error == E::bad_face);
  CAD_CHECK(o::faces_concentric(pb, far, kI, sb, s1, kI, 1e-6).error == E::bad_face);
  CAD_CHECK(o::faces_concentric(pb, bore, kI, sb, none, kI, 1e-6).error == E::bad_face);
  {  // a face that is no longer alive
    t::Body dead = pb;
    t::at(dead, bore).alive = false;
    CAD_CHECK(o::faces_concentric(dead, bore, kI, sb, s1, kI, 1e-6).error == E::bad_face);
    CAD_CHECK(o::faces_concentric(sb, s1, kI, dead, bore, kI, 1e-6).error == E::bad_face);
  }
  // a plane has no axis
  CAD_CHECK(o::faces_concentric(pb, top, kI, sb, s1, kI, 1e-6).error == E::wrong_surface);
  CAD_CHECK(o::faces_concentric(pb, bore, kI, sb, end, kI, 1e-6).error == E::wrong_surface);
  // side A is judged completely before side B
  CAD_CHECK(o::faces_concentric(pb, top, kI, sb, none, kI, 1e-6).error == E::wrong_surface);
  CAD_CHECK(o::faces_concentric(pb, none, kI, sb, end, kI, 1e-6).error == E::bad_face);
  // a transform that is no placement: it flattens the axis, or is not finite
  Transform flat{};
  flat.linear = cad::math::Mat3{};
  CAD_CHECK(o::faces_concentric(pb, bore, flat, sb, s1, kI, 1e-6).error == E::bad_transform);
  CAD_CHECK(o::faces_concentric(pb, bore, kI, sb, s1, flat, 1e-6).error == E::bad_transform);
  CAD_CHECK(o::faces_concentric(pb, top, kI, sb, s1, flat, 1e-6).error == E::wrong_surface);
  Transform nan = move(std::numeric_limits<double>::quiet_NaN(), 0, 0);
  CAD_CHECK(o::faces_concentric(pb, bore, kI, sb, s1, nan, 1e-6).error == E::bad_transform);
  Transform nanlin{};
  nanlin.linear.m[2][2] = std::numeric_limits<double>::quiet_NaN();
  CAD_CHECK(o::faces_concentric(pb, bore, nanlin, sb, s1, kI, 1e-6).error == E::bad_transform);
  // a refusal reports no gap
  CAD_CHECK(near(o::faces_concentric(pb, bore, kI, sb, end, kI, 1e-6).gap, 0.0) && near(o::faces_concentric(pb, bore, kI, sb, s1, nan, 1e-6).gap, 0.0));
}
