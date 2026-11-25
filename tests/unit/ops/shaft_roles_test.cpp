// shaft_roles_test.cpp — acceptance tests for T-282: shaft_roles (cad/ops/shaft_roles.hpp), the role
// of each face of a stepped shaft in make_shaft_solid's face order (D-021).
//
// - one step: side[1], start, end; more steps: a shoulder[k] and side[k + 1] per further step, the
//   end last; numbers from 1, in decimal, also past 9;
// - no steps: no roles; the count is always 2 n + 1 and no role repeats.
#include "cad/ops/shaft_roles.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <set>
#include <string>
#include <vector>

namespace o = cad::ops;
using Names = std::vector<std::string>;

CAD_TEST(the_roles) {
  CAD_CHECK(o::shaft_roles(0).empty());
  CAD_CHECK(o::shaft_roles(1) == Names({"side[1]", "start", "end"}));
  CAD_CHECK(o::shaft_roles(2) == Names({"side[1]", "start", "shoulder[1]", "side[2]", "end"}));
  CAD_CHECK(o::shaft_roles(4) ==
            Names({"side[1]", "start", "shoulder[1]", "side[2]", "shoulder[2]", "side[3]", "shoulder[3]", "side[4]", "end"}));
}

CAD_TEST(many_steps) {
  const Names r = o::shaft_roles(12);
  CAD_REQUIRE(r.size() == 25u);
  CAD_CHECK(r[0] == "side[1]" && r[1] == "start" && r[24] == "end");
  CAD_CHECK(r[18] == "shoulder[9]" && r[19] == "side[10]" && r[20] == "shoulder[10]" && r[21] == "side[11]" &&
            r[22] == "shoulder[11]" && r[23] == "side[12]");
  for (std::size_t n = 1; n < 40; ++n) {
    const Names x = o::shaft_roles(n);
    CAD_CHECK(x.size() == 2 * n + 1);
    CAD_CHECK(std::set<std::string>(x.begin(), x.end()).size() == x.size());
    CAD_CHECK(x.back() == "end" && x[1] == "start");
    // Face 2 i is shoulder[i] and face 2 i + 1 is side[i + 1].
    for (std::size_t i = 1; i < n; ++i) {
      CAD_CHECK(x[2 * i] == "shoulder[" + std::to_string(i) + "]" && x[2 * i + 1] == "side[" + std::to_string(i + 1) + "]");
    }
  }
}
