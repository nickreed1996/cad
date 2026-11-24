// contour_roles_test.cpp — acceptance tests for T-272: the roles of a contour's faces from the roles
// of the extruded solid it is built as (cad/ops/contour_roles.hpp, D-019).
//
// - side → wall, side[x] → wall[x], round[x] → end[x], corner[x] stays;
// - end and start give "": those two faces keep the names the block's faces had;
// - anything else gives "" too: exact spelling, a closing bracket, something inside the brackets;
// - contour_roles maps a whole list, entry by entry, on the real role lists of the extrudes.
#include "cad/ops/contour_roles.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <string>
#include <vector>

#include "cad/ops/extrude_circle.hpp"
#include "cad/ops/extrude_rect.hpp"
#include "cad/ops/extrude_roles.hpp"
#include "cad/ops/extrude_slot.hpp"

namespace o = cad::ops;
using Names = std::vector<std::string>;

CAD_TEST(one_role) {
  CAD_CHECK(o::contour_role("side") == "wall");
  CAD_CHECK(o::contour_role("side[+X]") == "wall[+X]" && o::contour_role("side[-Y]") == "wall[-Y]");
  CAD_CHECK(o::contour_role("side[3]") == "wall[3]" && o::contour_role("side[12]") == "wall[12]");
  CAD_CHECK(o::contour_role("round[+X]") == "end[+X]" && o::contour_role("round[-Z]") == "end[-Z]");
  CAD_CHECK(o::contour_role("corner[+X-Y]") == "corner[+X-Y]" && o::contour_role("corner[4]") == "corner[4]");
  // The two faces across the cut: no role, they keep their names.
  CAD_CHECK(o::contour_role("end").empty() && o::contour_role("start").empty());
}

CAD_TEST(anything_else_has_no_role) {
  for (const char* r : {"", "Side", "sides", "side ", " side", "wall", "wall[+X]", "floor", "round", "corner",
                        "end[+X]", "start[1]", "side[", "side[]", "side[+X", "side+X]", "side]", "round[]",
                        "round[+X", "corner[]", "corner[+X-Y", "xside[+X]", "side[+X]x", "ROUND[+X]", "top"}) {
    CAD_CHECK(o::contour_role(r).empty());
  }
  // One character inside the brackets is enough.
  CAD_CHECK(o::contour_role("side[a]") == "wall[a]" && o::contour_role("round[a]") == "end[a]" &&
            o::contour_role("corner[a]") == "corner[a]");
  // The text between the brackets is copied as it is.
  CAD_CHECK(o::contour_role("side[[x]]") == "wall[[x]]" && o::contour_role("side[ ]") == "wall[ ]");
}

CAD_TEST(a_list) {
  CAD_CHECK(o::contour_roles(Names{}).empty());
  CAD_CHECK(o::contour_roles(Names{"end", "start", "side[1]", "corner[1]", "side[2]", "bogus", "side"}) ==
            Names({"", "", "wall[1]", "corner[1]", "wall[2]", "", "wall"}));
  {  // a rounded rectangle
    const o::ExtrudeRectResult e = o::extrude_rounded_rect({50, 30}, {90, 50}, 5.0, 2, 0.0, 20.0, 1e-6);
    CAD_REQUIRE(e.error == o::ExtrudeError::none);
    const Names roles = o::extrude_ring_roles(e.body, 2);
    const Names got = o::contour_roles(roles);
    CAD_REQUIRE(got.size() == roles.size() && got.size() == 10u);
    CAD_CHECK(got[0].empty() && got[1].empty());
    std::size_t walls = 0, corners = 0;
    for (std::size_t i = 2; i < got.size(); ++i) {
      if (got[i].rfind("wall[", 0) == 0) ++walls;
      if (got[i].rfind("corner[", 0) == 0 && got[i] == roles[i]) ++corners;
    }
    CAD_CHECK(walls == 4u && corners == 4u);
  }
  {  // a slot along X
    const o::ExtrudeSlotResult e = o::extrude_slot({50, 30}, {40, 12}, 2, 0.0, 5.0, 1e-6);
    CAD_REQUIRE(e.error == o::ExtrudeError::none);
    CAD_CHECK(o::contour_roles(e.roles) == Names({"", "", "wall[-Y]", "end[+X]", "wall[+Y]", "end[-X]"}));
  }
  {  // a circle: side, start, end — the cylinder's own face order
    const o::ExtrudeCircleResult e = o::extrude_circle({50, 30}, 10.0, 2, 0.0, 20.0, 1e-6);
    CAD_REQUIRE(e.error == o::ExtrudeError::none);
    CAD_CHECK(o::contour_roles(e.roles) == Names({"wall", "", ""}));
  }
}
