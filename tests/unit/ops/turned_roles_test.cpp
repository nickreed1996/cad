// turned_roles_test.cpp — acceptance tests for T-292: turned_roles (cad/ops/turned_roles.hpp), the
// role of each face of a turned solid, from the face list make_turned_solid returns (D-023).
//
// - a wall is side[k], a shoulder shoulder[k], k the section counted from 1; start and end;
// - a stair gets exactly the roles shaft_roles gives a stepped shaft;
// - cones and joins with no shoulder: the numbering follows the sections, not the faces;
// - the roles follow the list as given, entry by entry; an empty list gives no roles.
#include "cad/ops/turned_roles.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "cad/geom/plane.hpp"
#include "cad/ops/shaft_roles.hpp"
#include "cad/ops/turned_solid.hpp"

namespace o = cad::ops;
using K = o::TurnFaceKind;
using Names = std::vector<std::string>;
using Faces = std::vector<o::TurnFace>;
using Sections = std::vector<o::TurnSection>;

namespace {

Names roles_of(const Sections& s) {
  const o::TurnedSolidBuild b = o::make_turned_solid(cad::geom::Plane{}, 0, 0, s, 1e-6);
  if (b.error != o::TurnedSolidError::none) return {"<error>"};
  return o::turned_roles(b.faces);
}

}  // namespace

CAD_TEST(a_stair_gets_the_shaft_roles) {
  CAD_CHECK(roles_of({{5, 5, 20}}) == Names({"side[1]", "start", "end"}));
  CAD_CHECK(roles_of({{10, 10, 20}, {6, 6, 30}}) == Names({"side[1]", "start", "shoulder[1]", "side[2]", "end"}));
  Sections s;
  for (std::size_t n = 1; n <= 12; ++n) {
    s.push_back({n % 2 == 1 ? 10.0 : 6.0, n % 2 == 1 ? 10.0 : 6.0, 5.0});
    CAD_CHECK(roles_of(s) == o::shaft_roles(n));
  }
  CAD_CHECK(roles_of(s)[22] == "shoulder[11]" && roles_of(s)[23] == "side[12]");
}

CAD_TEST(cones_and_joins_without_a_shoulder) {
  // A chamfer at each end: three walls in a row.
  CAD_CHECK(roles_of({{9, 10, 1}, {10, 10, 20}, {10, 9, 1}}) == Names({"side[1]", "start", "side[2]", "side[3]", "end"}));
  // A shoulder takes the number of the section it closes, whatever came before it.
  CAD_CHECK(roles_of({{10, 10, 20}, {6, 8, 10}, {8, 8, 5}, {12, 4, 10}}) ==
            Names({"side[1]", "start", "shoulder[1]", "side[2]", "side[3]", "shoulder[3]", "side[4]", "end"}));
  CAD_CHECK(roles_of({{4, 10, 8}}) == Names({"side[1]", "start", "end"}));
}

CAD_TEST(the_list_as_given) {
  CAD_CHECK(o::turned_roles(Faces{}).empty());
  // Entry by entry: the function does not look at the order or at what is missing.
  const Faces f = {{K::end, 7}, {K::shoulder, 0}, {K::wall, 9}, {K::start, 3}, {K::wall, 0}, {K::shoulder, 41}, {K::wall, 99}};
  CAD_CHECK(o::turned_roles(f) == Names({"end", "shoulder[1]", "side[10]", "start", "side[1]", "shoulder[42]", "side[100]"}));
  // The number is the section plus one, in decimal; the sum does not wrap at the top of the range.
  const Faces g = {{K::wall, 4294967295u}, {K::shoulder, 4294967295u}, {K::shoulder, 999999}};
  CAD_CHECK(o::turned_roles(g) == Names({"side[4294967296]", "shoulder[4294967296]", "shoulder[1000000]"}));
}
