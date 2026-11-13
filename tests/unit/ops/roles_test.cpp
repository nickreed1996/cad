// roles_test.cpp — acceptance tests for T-135: side_of, face_mill_tool_names, pocket_tool_names and
// recess_roles in cad/ops/roles.hpp.
//
// - side_of on axis and slanted vectors, ties;
// - face_mill: the slab faces in the result are "floor";
// - pocket (T-125): floor, and each wall named by the side of the profile it bounds, for a slot across
//   the part (two walls) and a closed pocket (four), from +Z and -Z;
// - recess ops (T-133): the bracket's rounded slot (floor, 4 walls, 4 corners) and holes (bore,
//   floor), the slot on a face whose frame is turned, and on a side face (corners in y and z).
#include "cad/ops/roles.hpp"
#include "cad_test.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include "cad/ops/face_mill.hpp"
#include "cad/ops/pocket.hpp"
#include "cad/ops/prism.hpp"
#include "cad/ops/recess_op.hpp"
#include "cad/ops/stock.hpp"

namespace t = cad::topo;
namespace ops = cad::ops;
using cad::math::Point3;
using cad::math::Vec3;
using Names = std::vector<std::string>;

namespace {

const double kTol = 1e-6;
t::Body stock() { return ops::make_stock({100.0, 60.0, 20.0}, kTol).body; }

// The roles recess_roles gave, without the empty ones, sorted.
Names given(const Names& roles) {
  Names out;
  for (const std::string& r : roles)
    if (!r.empty()) out.push_back(r);
  std::sort(out.begin(), out.end());
  return out;
}

Names sorted(Names v) {
  std::sort(v.begin(), v.end());
  return v;
}

// A point of face f: the start point of its first loop's first coedge.
Point3 a_point(const t::Body& b, std::uint32_t f) {
  const t::LoopId l = b.faces[f].first_loop;
  return t::at(b, t::start(b, t::at(b, l).first)).point;
}

}  // namespace

CAD_TEST(side_of) {
  CAD_CHECK(ops::side_of(Vec3{0.0, 0.0, -1.0}) == "-Z");
  CAD_CHECK(ops::side_of(Vec3{0.0, 1.0, 0.0}) == "+Y");
  CAD_CHECK(ops::side_of(Vec3{-1.0, 0.0, 0.0}) == "-X");
  CAD_CHECK(ops::side_of(Vec3{0.2, -0.9, 0.3}) == "-Y");
  CAD_CHECK(ops::side_of(Vec3{0.5, 0.2, 0.7}) == "+Z");
  // Ties go to the first axis; a zero vector reads as -X (no component is > 0).
  CAD_CHECK(ops::side_of(Vec3{0.6, -0.6, 0.0}) == "+X");
  CAD_CHECK(ops::side_of(Vec3{0.0, -0.6, 0.6}) == "-Y");
  CAD_CHECK(ops::side_of(Vec3{0.0, 0.0, 0.0}) == "-X");
}

CAD_TEST(outward_normal) {
  // The plane's normal, negated when the face is reversed.
  t::Body b = stock();
  const t::FaceId f = t::make_handle<t::FaceTag>(0);
  const Vec3 n = b.planes[b.faces[0].surface.index].normal;
  const Vec3 a = ops::outward_normal(b, f);
  CAD_CHECK(!(a.x < n.x) && !(n.x < a.x) && !(a.y < n.y) && !(n.y < a.y) && !(a.z < n.z) && !(n.z < a.z));
  b.faces[0].reversed = true;
  const Vec3 r = ops::outward_normal(b, f);
  CAD_CHECK(!(r.x < -n.x) && !(-n.x < r.x) && !(r.y < -n.y) && !(-n.y < r.y) && !(r.z < -n.z) && !(-n.z < r.z));
  CAD_CHECK(ops::side_of(ops::outward_normal(b, f)) == ops::side_of(-n));
}

CAD_TEST(face_mill) {
  const ops::FaceMillResult r = ops::face_mill(stock(), Vec3{0.0, 0.0, 1.0}, 1.0, kTol);
  CAD_REQUIRE(r.error == ops::FaceMillError::none && !r.floor.empty());
  const Names n = ops::face_mill_tool_names(r);
  for (const std::uint32_t f : r.floor) {
    CAD_REQUIRE(r.source[f].face.index < n.size());
    CAD_CHECK(n[r.source[f].face.index] == "floor");
  }
  // Only the slab faces in the result are named; the list ends at the last of them.
  std::size_t named = 0;
  for (const std::string& s : n) named += s.empty() ? 0u : 1u;
  CAD_CHECK(named == r.floor.size() && !n.empty() && !n.back().empty());
}

CAD_TEST(pocket) {
  // A slot right across y: two walls, at x = 40 (-X) and x = 60 (+X).
  const ops::PocketResult s = ops::pocket(stock(), Vec3{0.0, 0.0, 1.0}, {50.0, 30.0}, {20.0, 80.0}, 5.0, kTol);
  CAD_REQUIRE(s.error == ops::PocketError::none && s.walls.size() == 2u);
  const Names sn = ops::pocket_tool_names(s);
  CAD_CHECK(sn.size() >= 2u && sn[1] == "floor");
  for (const std::uint32_t f : s.walls) {
    const std::string want = a_point(s.body, f).x < 50.0 ? "wall[-X]" : "wall[+X]";
    CAD_CHECK(sn[s.source[f].face.index] == want);
  }
  // A closed pocket: four walls, one per side; from +Z and from -Z (the corner order swaps there).
  for (const double z : {1.0, -1.0}) {
    const ops::PocketResult p = ops::pocket(stock(), Vec3{0.0, 0.0, z}, {50.0, 30.0}, {20.0, 10.0}, 5.0, kTol);
    CAD_REQUIRE(p.error == ops::PocketError::none && p.walls.size() == 4u);
    const Names pn = ops::pocket_tool_names(p);
    CAD_CHECK(pn.size() == 6u && pn[0].empty() && pn[1] == "floor");
    CAD_CHECK(sorted(Names(pn.begin() + 2, pn.end())) == sorted({"wall[+X]", "wall[+Y]", "wall[-X]", "wall[-Y]"}));
    for (const std::uint32_t f : p.walls) {
      const Point3 q = a_point(p.body, f);
      std::string want;
      if (std::fabs(q.x - 40.0) < 1e-9) want = "wall[-X]";
      if (std::fabs(q.x - 60.0) < 1e-9) want = "wall[+X]";
      if (std::fabs(q.y - 25.0) < 1e-9) want = "wall[-Y]";
      if (std::fabs(q.y - 35.0) < 1e-9) want = "wall[+Y]";
      // A wall's first point can sit on a corner (both x and y match): accept either side there.
      const std::string got = pn[p.source[f].face.index];
      const bool corner = (std::fabs(q.x - 40.0) < 1e-9 || std::fabs(q.x - 60.0) < 1e-9) &&
                          (std::fabs(q.y - 25.0) < 1e-9 || std::fabs(q.y - 35.0) < 1e-9);
      CAD_CHECK(got == want || corner);
      // The wall's outward normal points into the pocket, away from the side it is named for.
      const Vec3 n = ops::outward_normal(p.body, t::make_handle<t::FaceTag>(f));
      CAD_CHECK("wall[" + ops::side_of(-n) + "]" == got);
    }
  }
}

CAD_TEST(recess) {
  const ops::FaceMillResult fm = ops::face_mill(stock(), Vec3{0.0, 0.0, 1.0}, 1.0, kTol);
  CAD_REQUIRE(fm.error == ops::FaceMillError::none);
  const ops::RecessOpResult p = ops::rounded_pocket(fm.body, Vec3{0.0, 0.0, 1.0}, {50.0, 30.0}, {40.0, 12.0}, 3.0, 8.0, kTol);
  CAD_REQUIRE(p.error == ops::RecessOpError::none);
  const Names r = ops::recess_roles(p.body, p.topo, 2, false);
  CAD_CHECK(r.size() == p.body.faces.size());
  CAD_CHECK(r[p.topo.floor.index] == "floor");
  const char* want[8] = {"wall[-Y]", "corner[+X-Y]", "wall[+X]", "corner[+X+Y]", "wall[+Y]", "corner[-X+Y]", "wall[-X]", "corner[-X-Y]"};
  for (std::size_t k = 0; k < 8; ++k) CAD_CHECK(r[p.topo.walls[k].index] == want[k]);
  for (std::size_t f = 0; f < fm.body.faces.size(); ++f) CAD_CHECK(r[f].empty());
  // A hole: bore and floor.
  const ops::RecessOpResult h = ops::round_hole(p.body, Vec3{0.0, 0.0, 1.0}, {10.0, 10.0}, 2.1, 10.0, kTol);
  CAD_REQUIRE(h.error == ops::RecessOpError::none);
  const Names hr = ops::recess_roles(h.body, h.topo, 2, true);
  CAD_CHECK(given(hr) == sorted({"bore", "floor"}));
  CAD_CHECK(hr[h.topo.walls[0].index] == "bore" && hr[h.topo.floor.index] == "floor");
}

CAD_TEST(recess_frames) {
  // The top's x direction along +Y: the ring's edges come in another order, the roles stay true to the
  // part's axes.
  const t::Body turned = ops::make_prism({Point3{100.0, 0.0, 0.0}, Point3{100.0, 60.0, 0.0}, Point3{0.0, 60.0, 0.0},
                                          Point3{0.0, 0.0, 0.0}},
                                         Vec3{0.0, 0.0, 20.0}, kTol)
                             .body;
  const ops::RecessOpResult p = ops::rounded_pocket(turned, Vec3{0.0, 0.0, 1.0}, {50.0, 30.0}, {40.0, 12.0}, 3.0, 8.0, kTol);
  CAD_REQUIRE(p.error == ops::RecessOpError::none);
  const Names r = ops::recess_roles(p.body, p.topo, 2, false);
  CAD_CHECK(given(r) == sorted({"floor", "wall[-Y]", "corner[+X-Y]", "wall[+X]", "corner[+X+Y]", "wall[+Y]", "corner[-X+Y]",
                                "wall[-X]", "corner[-X-Y]"}));
  for (std::size_t k = 0; k < 8; ++k) {
    const std::string& role = r[p.topo.walls[k].index];
    const Point3 q = t::at(p.body, p.topo.top[k]).point;  // the wall's first top corner
    const Point3 z = t::at(p.body, p.topo.top[(k + 1) % 8]).point;
    const double mx = 0.5 * (q.x + z.x) - 50.0, my = 0.5 * (q.y + z.y) - 30.0;
    std::string want = role.substr(0, 4) == "wall" ? "wall[" : "corner[";
    if (role.substr(0, 4) == "wall") {
      want += std::fabs(mx) > std::fabs(my) * 3.0 ? (mx > 0.0 ? "+X" : "-X") : (my > 0.0 ? "+Y" : "-Y");
    } else {
      want += mx > 0.0 ? "+X" : "-X";
      want += my > 0.0 ? "+Y" : "-Y";
    }
    CAD_CHECK(role == want + "]");
  }
  // From +X into the side: the profile axes are y and z, so corners are named in y and z.
  const t::Body b = stock();
  const ops::RecessOpResult s = ops::rounded_pocket(b, Vec3{1.0, 0.0, 0.0}, {30.0, 10.0}, {20.0, 8.0}, 2.0, 5.0, kTol);
  CAD_REQUIRE(s.error == ops::RecessOpError::none);
  CAD_CHECK(given(ops::recess_roles(s.body, s.topo, 0, false)) ==
            sorted({"floor", "wall[-Y]", "corner[+Y-Z]", "wall[+Z]", "corner[+Y+Z]", "wall[+Y]", "corner[-Y+Z]", "wall[-Z]",
                    "corner[-Y-Z]"}));
}
