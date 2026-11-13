// split_names_test.cpp — acceptance tests for T-128: split_names in cad/naming/split_names.hpp.
//
// Real builds with boolean_op, names carried with carry_names (T-127):
// - the bracket's top face, then a slot right across it: `top_face.floor` splits into
//   `top_face.floor{slot.wall[+X]}` and `top_face.floor{slot.wall[-X]}`; unsplit faces keep their names;
// - a second slot splitting one of those pieces again (the braces nest);
// - a U-shaped body whose top splits into three: two pieces gain the same neighbour and are told apart
//   by #1, #2 in the order of detail::face_key (u, then v); tool faces in several pieces list all their
//   neighbours (nothing was adjacent "before");
// - synthetic: nothing gained gives `{}`; no duplicates means no change; face_key itself.
#include "cad/naming/split_names.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include "cad/naming/face_names.hpp"
#include "cad/ops/boolean.hpp"
#include "cad/ops/prism.hpp"

namespace n = cad::naming;
namespace o = cad::ops;
using cad::math::Point3;
using cad::math::Vec3;

namespace {

using Names = std::vector<std::string>;

cad::topo::Body box(double x0, double y0, double z0, double x1, double y1, double z1) {
  return o::make_prism({Point3{x0, y0, z0}, Point3{x1, y0, z0}, Point3{x1, y1, z0}, Point3{x0, y1, z0}},
                       Vec3{0.0, 0.0, z1 - z0}, 1e-6)
      .body;
}

// body - tool, with the names of the result: carry_names, then split_names.
struct Step {
  cad::topo::Body body;
  Names names;
  bool ok = false;
};
Step subtract(const cad::topo::Body& a, const Names& names, const cad::topo::Body& tool, const Names& tool_names) {
  Step s;
  const o::BooleanResult r = o::boolean_op(a, tool, o::BooleanOp::subtract, 1e-6);
  if (r.error != o::BooleanError::none) return s;
  std::vector<n::FaceOrigin> origins;
  for (const o::FaceSource& src : r.source) origins.push_back(n::FaceOrigin{src.which, src.face.index});
  const n::CarryResult c = n::carry_names(names, origins, tool_names);
  if (c.error != n::CarryError::none) return s;
  s.names = n::split_names(names, n::face_neighbours(a), origins, r.body, c.names, n::face_neighbours(r.body));
  s.body = r.body;
  s.ok = true;
  return s;
}

const Names kStock = {"stock.top",      "stock.bottom",   "stock.side[-Y]",
                      "stock.side[+X]", "stock.side[+Y]", "stock.side[-X]"};
const Names kSlab(6, "top_face.floor");
const Names kSlot = {"", "slot.floor", "slot.wall[-Y]", "slot.wall[+X]", "slot.wall[+Y]", "slot.wall[-X]"};
const Names kS2 = {"", "s2.floor", "s2.wall[-Y]", "s2.wall[+X]", "s2.wall[+Y]", "s2.wall[-X]"};

}  // namespace

CAD_TEST(bracket_slot_across) {
  const Step a = subtract(box(0.0, 0.0, 0.0, 100.0, 60.0, 20.0), kStock, box(-100.0, -100.0, 19.0, 200.0, 160.0, 120.0),
                          kSlab);
  CAD_REQUIRE(a.ok);
  // No face of the face-milled block shares a name: nothing changes.
  CAD_CHECK((a.names == Names{"stock.bottom", "stock.side[-Y]", "stock.side[+X]", "stock.side[+Y]", "stock.side[-X]",
                              "top_face.floor"}));
  const Step b = subtract(a.body, a.names, box(30.0, -10.0, 11.0, 70.0, 70.0, 120.0), kSlot);
  CAD_REQUIRE(b.ok);
  CAD_CHECK((b.names == Names{"stock.bottom", "stock.side[-Y]", "stock.side[+X]", "stock.side[+Y]", "stock.side[-X]",
                              "top_face.floor{slot.wall[+X]}", "top_face.floor{slot.wall[-X]}", "slot.floor",
                              "slot.wall[+X]", "slot.wall[-X]"}));
  // A second slot splits the right-hand piece again: the parent's name is already canonical.
  const Step c = subtract(b.body, b.names, box(80.0, -10.0, 15.0, 90.0, 70.0, 120.0), kS2);
  CAD_REQUIRE(c.ok);
  CAD_CHECK((c.names == Names{"stock.bottom", "stock.side[-Y]", "stock.side[+X]", "stock.side[+Y]", "stock.side[-X]",
                              "top_face.floor{slot.wall[+X]}{s2.wall[+X]}",
                              "top_face.floor{slot.wall[+X]}{s2.wall[-X]}", "top_face.floor{slot.wall[-X]}",
                              "slot.floor", "slot.wall[+X]", "slot.wall[-X]", "s2.floor", "s2.wall[+X]",
                              "s2.wall[-X]"}));
}

CAD_TEST(u_shape_collisions) {
  const o::PrismBuild u = o::make_prism({Point3{0.0, 0.0, 0.0}, Point3{100.0, 0.0, 0.0}, Point3{100.0, 60.0, 0.0},
                                         Point3{80.0, 60.0, 0.0}, Point3{80.0, 20.0, 0.0}, Point3{20.0, 20.0, 0.0},
                                         Point3{20.0, 60.0, 0.0}, Point3{0.0, 60.0, 0.0}},
                                        Vec3{0.0, 0.0, 10.0}, 1e-6);
  CAD_REQUIRE(u.error == o::PrismError::none);
  Names names = {"u.top", "u.bottom"};
  for (int k = 0; k < 8; ++k) names.push_back("u.side[" + std::to_string(k) + "]");
  const Step s = subtract(u.body, names, box(-10.0, 40.0, 5.0, 110.0, 50.0, 100.0), kSlot);
  CAD_REQUIRE(s.ok);
  const Names want = {
      "u.top{slot.wall[+Y]}#1",  // the left arm's end, u = 10
      "u.top{slot.wall[-Y]}",
      "u.top{slot.wall[+Y]}#2",  // the right arm's end, u = 90
      "u.bottom",
      "u.side[0]",
      "u.side[1]",
      "u.side[2]",
      "u.side[3]",
      "u.side[4]",
      "u.side[5]",
      "u.side[6]",
      "u.side[7]",
      "slot.floor{slot.wall[+Y], slot.wall[-Y], u.side[5], u.side[7]}",
      "slot.floor{slot.wall[+Y], slot.wall[-Y], u.side[1], u.side[3]}",
      "slot.wall[-Y]{slot.floor, u.side[5], u.side[7], u.top}",
      "slot.wall[-Y]{slot.floor, u.side[1], u.side[3], u.top}",
      "slot.wall[+Y]{slot.floor, u.side[1], u.side[3], u.top}",
      "slot.wall[+Y]{slot.floor, u.side[5], u.side[7], u.top}",
  };
  CAD_CHECK(s.names == want);
  // face_key: the average of the outer loop's vertices in the plane frame of the face.
  const std::pair<double, double> k0 = n::detail::face_key(s.body, 0);
  const std::pair<double, double> k2 = n::detail::face_key(s.body, 2);
  CAD_CHECK(k0.first < k2.first);
  CAD_CHECK(std::fabs(k0.first - 10.0) < 1e-12 && std::fabs(k0.second - 55.0) < 1e-12);
  CAD_CHECK(std::fabs(k2.first - 90.0) < 1e-12 && std::fabs(k2.second - 55.0) < 1e-12);
}

CAD_TEST(synthetic) {
  // The U-shaped result again, with made-up names: faces 0 and 2 are pieces of "a" whose parent already
  // had every neighbour they have, so nothing is gained: "a{}", then #1 and #2 by face_key.
  const o::PrismBuild u = o::make_prism({Point3{0.0, 0.0, 0.0}, Point3{100.0, 0.0, 0.0}, Point3{100.0, 60.0, 0.0},
                                         Point3{80.0, 60.0, 0.0}, Point3{80.0, 20.0, 0.0}, Point3{20.0, 20.0, 0.0},
                                         Point3{20.0, 60.0, 0.0}, Point3{0.0, 60.0, 0.0}},
                                        Vec3{0.0, 0.0, 10.0}, 1e-6);
  const o::BooleanResult r = o::boolean_op(u.body, box(-10.0, 40.0, 5.0, 110.0, 50.0, 100.0), o::BooleanOp::subtract, 1e-6);
  CAD_REQUIRE(r.error == o::BooleanError::none && r.body.faces.size() == 18u);
  const std::size_t nf = r.body.faces.size();
  Names base;
  for (std::size_t f = 0; f < nf; ++f) base.push_back("f" + std::to_string(f));
  base[0] = "a";
  base[2] = "a";
  // The old body: the same names, and face 0 ("a") adjacent to every face.
  const Names old_names = base;
  std::vector<std::vector<std::uint32_t>> old_adj(nf);
  for (std::uint32_t f = 0; f < nf; ++f) old_adj[0].push_back(f);
  std::vector<n::FaceOrigin> origins(nf);
  for (std::uint32_t f = 0; f < nf; ++f) origins[f] = n::FaceOrigin{0, f};
  origins[2] = n::FaceOrigin{0, 0};
  const Names got = n::split_names(old_names, old_adj, origins, r.body, base, n::face_neighbours(r.body));
  Names want = base;
  want[0] = "a{}#1";
  want[2] = "a{}#2";
  CAD_CHECK(got == want);
  // No duplicates: the names are returned unchanged, whatever the adjacency says.
  base[2] = "b";
  const Names same = n::split_names(old_names, old_adj, origins, r.body, base, n::face_neighbours(r.body));
  CAD_CHECK(same == base);
  // Nothing at all.
  const Names none = n::split_names(Names{}, {}, std::vector<n::FaceOrigin>{}, cad::topo::Body{}, Names{}, {});
  CAD_CHECK(none.empty());
}
