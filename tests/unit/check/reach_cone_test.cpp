// reach_cone_test.cpp — acceptance tests for T-308: reach_results judges cone faces
// (cad/check/reach.hpp) — a countersink, a chamfer or a taper is reachable when its axis is along
// the access direction and it faces the tool.
//
// The body: a turned solid about the z axis — a cylinder of radius 10 (z 0..5), a taper narrowing
// from 10 to 6 (z 5..9) and a taper widening from 6 to 9 (z 9..12).
//
// - the narrowing taper faces up: reachable from +Z, an undercut from -Z; the widening one the
//   other way round; the measured value is the sine of the half angle, signed;
// - the same faces with the reversed flag set (the wall of a hole: a countersink) swap;
// - a cone whose axis is not along the access direction fails with note "axis";
// - planes and cylinders are judged as before; a zero direction still skips the face.
#include "cad/check/reach.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

#include "cad/check/result.hpp"
#include "cad/geom/cone.hpp"
#include "cad/geom/plane.hpp"
#include "cad/math/vec3.hpp"
#include "cad/ops/turned_solid.hpp"
#include "cad/topo/body.hpp"

namespace ck = cad::check;
namespace t = cad::topo;
namespace ops = cad::ops;
using cad::math::Vec3;
using Names = std::vector<std::string>;
using Access = std::vector<Vec3>;

namespace {

const Vec3 kUp{0.0, 0.0, 1.0};
const Vec3 kDown{0.0, 0.0, -1.0};
const Vec3 kSide{1.0, 0.0, 0.0};

bool near(double a, double b) { return std::fabs(a - b) < 1e-12; }

t::Body solid() {
  const std::vector<ops::TurnSection> s = {{10.0, 10.0, 5.0}, {10.0, 6.0, 4.0}, {6.0, 9.0, 3.0}};
  ops::TurnedSolidBuild b = ops::make_turned_solid(cad::geom::Plane{}, 0.0, 0.0, s, 1e-6);
  return b.error == ops::TurnedSolidError::none ? b.body : t::Body{};
}

// The cone face whose frame normal has this z: -1 the narrowing taper, +1 the widening one.
std::size_t cone_face(const t::Body& b, double nz) {
  for (std::size_t f = 0; f < b.faces.size(); ++f)
    if (b.faces[f].surface.kind == t::SurfaceKind::cone && b.cones[b.faces[f].surface.index].frame.normal.z == nz) return f;
  return b.faces.size();
}

Names names_of(const t::Body& b) {
  Names n;
  for (std::size_t f = 0; f < b.faces.size(); ++f) n.push_back("f" + std::to_string(f));
  return n;
}

// The one result about face f; a default result (empty rule) when there is none or more than one.
ck::CheckResult about(const std::vector<ck::CheckResult>& r, std::size_t f) {
  ck::CheckResult out;
  int n = 0;
  for (const ck::CheckResult& x : r)
    if (x.entities.size() == 1 && x.entities[0] == "f" + std::to_string(f)) {
      out = x;
      ++n;
    }
  return n == 1 ? out : ck::CheckResult{};
}

bool is(const ck::CheckResult& r, double measured, double required, bool ok, const char* note) {
  return r.rule == "reach" && near(r.measured, measured) && near(r.required, required) && r.ok == ok && r.note == note;
}

}  // namespace

CAD_TEST(tapers_of_a_turned_part) {
  const t::Body b = solid();
  CAD_REQUIRE(!b.faces.empty());
  const std::size_t narrowing = cone_face(b, -1.0), widening = cone_face(b, 1.0);
  CAD_REQUIRE(narrowing < b.faces.size() && widening < b.faces.size());
  const Names names = names_of(b);
  const double sn = std::sin(std::atan2(4.0, 4.0));  // 10 -> 6 over 4: 45 degrees
  const double sw = std::sin(std::atan2(3.0, 3.0));  // 6 -> 9 over 3: 45 degrees
  {
    const std::vector<ck::CheckResult> r = ck::reach_results(b, names, Access(b.faces.size(), kUp));
    CAD_REQUIRE(r.size() == b.faces.size());
    CAD_CHECK(is(about(r, narrowing), sn, 0.0, true, "access"));
    CAD_CHECK(is(about(r, widening), -sw, 0.0, false, "undercut"));
  }
  {
    const std::vector<ck::CheckResult> r = ck::reach_results(b, names, Access(b.faces.size(), kDown));
    CAD_CHECK(is(about(r, narrowing), -sn, 0.0, false, "undercut"));
    CAD_CHECK(is(about(r, widening), sw, 0.0, true, "access"));
  }
  {  // from the side: neither cone's axis is along the direction
    const std::vector<ck::CheckResult> r = ck::reach_results(b, names, Access(b.faces.size(), kSide));
    CAD_CHECK(is(about(r, narrowing), 0.0, 1.0, false, "axis"));
    CAD_CHECK(is(about(r, widening), 0.0, 1.0, false, "axis"));
  }
  {  // a direction a little off the axis: the measured value is how far along it the axis is
    const Vec3 tilted{0.6, 0.0, 0.8};
    const std::vector<ck::CheckResult> r = ck::reach_results(b, names, Access(b.faces.size(), tilted));
    CAD_CHECK(is(about(r, narrowing), 0.8, 1.0, false, "axis"));
    CAD_CHECK(is(about(r, widening), 0.8, 1.0, false, "axis"));
  }
}

CAD_TEST(other_half_angles) {
  // 10 -> 9 over 5: a slow taper; the measured value is its sine, 1 / sqrt(26).
  const std::vector<ops::TurnSection> s = {{10.0, 9.0, 5.0}};
  const ops::TurnedSolidBuild tb = ops::make_turned_solid(cad::geom::Plane{}, 0.0, 0.0, s, 1e-6);
  CAD_REQUIRE(tb.error == ops::TurnedSolidError::none);
  const std::size_t f = cone_face(tb.body, -1.0);
  CAD_REQUIRE(f < tb.body.faces.size());
  const Names names = names_of(tb.body);
  const double sine = 1.0 / std::sqrt(26.0);
  CAD_CHECK(is(about(ck::reach_results(tb.body, names, Access(tb.body.faces.size(), kUp)), f), sine, 0.0, true, "access"));
  CAD_CHECK(is(about(ck::reach_results(tb.body, names, Access(tb.body.faces.size(), kDown)), f), -sine, 0.0, false, "undercut"));
}

CAD_TEST(the_wall_of_a_hole) {
  // The same cones as the walls of holes: the reversed flag set. A cone that opens upward (frame
  // normal +z) and is reversed is a countersink cut from above.
  t::Body b = solid();
  CAD_REQUIRE(!b.faces.empty());
  const std::size_t narrowing = cone_face(b, -1.0), widening = cone_face(b, 1.0);
  b.faces[narrowing].reversed = true;
  b.faces[widening].reversed = true;
  const Names names = names_of(b);
  const double s45 = std::sin(std::atan2(1.0, 1.0));
  {
    const std::vector<ck::CheckResult> r = ck::reach_results(b, names, Access(b.faces.size(), kUp));
    CAD_CHECK(is(about(r, widening), s45, 0.0, true, "access"));
    CAD_CHECK(is(about(r, narrowing), -s45, 0.0, false, "undercut"));
  }
  {
    const std::vector<ck::CheckResult> r = ck::reach_results(b, names, Access(b.faces.size(), kDown));
    CAD_CHECK(is(about(r, widening), -s45, 0.0, false, "undercut"));
    CAD_CHECK(is(about(r, narrowing), s45, 0.0, true, "access"));
  }
  {  // the axis rule does not read the flag
    const std::vector<ck::CheckResult> r = ck::reach_results(b, names, Access(b.faces.size(), kSide));
    CAD_CHECK(is(about(r, widening), 0.0, 1.0, false, "axis") && is(about(r, narrowing), 0.0, 1.0, false, "axis"));
  }
}

CAD_TEST(the_other_faces_are_as_before) {
  const t::Body b = solid();
  CAD_REQUIRE(!b.faces.empty());
  const Names names = names_of(b);
  const std::vector<ck::CheckResult> up = ck::reach_results(b, names, Access(b.faces.size(), kUp));
  const std::vector<ck::CheckResult> side = ck::reach_results(b, names, Access(b.faces.size(), kSide));
  CAD_REQUIRE(up.size() == b.faces.size() && side.size() == b.faces.size());
  int cylinders = 0, planes = 0;
  for (std::size_t f = 0; f < b.faces.size(); ++f) {
    if (b.faces[f].surface.kind == t::SurfaceKind::cylinder) {
      ++cylinders;
      CAD_CHECK(is(up[f], 1.0, 1.0, true, "access") && is(side[f], 0.0, 1.0, false, "axis"));
    } else if (b.faces[f].surface.kind == t::SurfaceKind::plane) {
      ++planes;
      CAD_CHECK(up[f].rule == "reach" && near(up[f].required, 0.0) && near(std::fabs(up[f].measured), 1.0) &&
                (up[f].note == "access" || up[f].note == "undercut"));
      CAD_CHECK(is(side[f], 0.0, 0.0, true, "access"));
    }
  }
  CAD_CHECK(cylinders == 1 && planes == 2);
  // A zero direction skips a cone face like any other, and the results stay in face order.
  Access some(b.faces.size(), kUp);
  const std::size_t narrowing = cone_face(b, -1.0);
  some[narrowing] = Vec3{0.0, 0.0, 0.0};
  const std::vector<ck::CheckResult> r = ck::reach_results(b, names, some);
  CAD_CHECK(r.size() == b.faces.size() - 1u && about(r, narrowing).rule.empty());
  for (std::size_t i = 1; i < r.size(); ++i) CAD_CHECK(std::stoul(r[i - 1].entities[0].substr(1)) < std::stoul(r[i].entities[0].substr(1)));
}
