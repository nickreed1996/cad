// envelope_test.cpp — acceptance tests for T-318: envelope_check (cad/check/envelope.hpp, D-029), the
// machine_envelope result of one setup.
//
// - the rule, the entity and the three pairs: the stock along the access axis against the Z travel,
//   the longer of the other two against the longer of X and Y, the shorter against the shorter;
// - every access axis, either sign, picks its own extent; the X and Y travels in either order;
// - the reported pair is the worst one, the earliest on a tie;
// - a size equal to the travel fits; a pair that does not fit fails the result even when the
//   comparison is exact to the last bit.
#include "cad/check/envelope.hpp"
#include "cad_test.hpp"

#include <array>
#include <cmath>
#include <string>
#include <vector>

#include "cad/check/result.hpp"
#include "cad/math/vec3.hpp"

namespace c = cad::check;
using A3 = std::array<double, 3>;
using V = cad::math::Vec3;

namespace {

bool is(const c::CheckResult& r, double measured, double required, const char* note, bool ok) {
  return r.rule == "machine_envelope" && r.measured == measured && r.required == required && r.note == note && r.ok == ok;
}

}  // namespace

CAD_TEST(the_examples) {
  {
    const c::CheckResult r = c::envelope_check("top", V{0, 0, 1}, A3{100, 60, 20}, A3{400, 300, 250});
    CAD_CHECK(is(r, 20, 250, "Z travel", true));
    CAD_CHECK(r.entities == std::vector<std::string>{"top"});
  }
  {
    const c::CheckResult r = c::envelope_check("side", V{1, 0, 0}, A3{100, 60, 20}, A3{50, 150, 250});
    CAD_CHECK(is(r, 20, 50, "short side", true));
    CAD_CHECK(r.entities == std::vector<std::string>{"side"});
  }
  CAD_CHECK(is(c::envelope_check("front", V{0, -1, 0}, A3{100, 60, 300}, A3{400, 80, 250}), 100, 80, "short side", false));
}

CAD_TEST(every_access_axis) {
  const A3 stock{100, 60, 20};
  const A3 env{1000, 1000, 10};  // Z travel is always the worst pair: measured is the extent along the access axis
  CAD_CHECK(is(c::envelope_check("s", V{1, 0, 0}, stock, env), 100, 10, "Z travel", false));
  CAD_CHECK(is(c::envelope_check("s", V{-1, 0, 0}, stock, env), 100, 10, "Z travel", false));
  CAD_CHECK(is(c::envelope_check("s", V{0, 1, 0}, stock, env), 60, 10, "Z travel", false));
  CAD_CHECK(is(c::envelope_check("s", V{0, -1, 0}, stock, env), 60, 10, "Z travel", false));
  CAD_CHECK(is(c::envelope_check("s", V{0, 0, 1}, stock, env), 20, 10, "Z travel", false));
  CAD_CHECK(is(c::envelope_check("s", V{0, 0, -1}, stock, env), 20, 10, "Z travel", false));
  // The other two extents for each axis: a huge Z travel leaves the sides, the long one the worst.
  const A3 flat{90, 50, 1e6};
  CAD_CHECK(is(c::envelope_check("s", V{1, 0, 0}, stock, flat), 60, 90, "long side", true));   // 60, 20
  CAD_CHECK(is(c::envelope_check("s", V{0, -1, 0}, stock, flat), 100, 90, "long side", false));  // 100, 20
  CAD_CHECK(is(c::envelope_check("s", V{0, 0, 1}, stock, flat), 100, 90, "long side", false));   // 100, 60
  // ... and the short one: 20 against 15, 20 against 15, 60 against 15.
  const A3 narrow{1e6, 15, 1e6};
  CAD_CHECK(is(c::envelope_check("s", V{1, 0, 0}, stock, narrow), 20, 15, "short side", false));
  CAD_CHECK(is(c::envelope_check("s", V{0, 1, 0}, stock, narrow), 20, 15, "short side", false));
  CAD_CHECK(is(c::envelope_check("s", V{0, 0, -1}, stock, narrow), 60, 15, "short side", false));
}

CAD_TEST(x_and_y_in_either_order) {
  // The stock's two sides and the machine's two travels are each sorted before they are compared.
  for (const A3& stock : {A3{100, 60, 20}, A3{60, 100, 20}})
    for (const A3& env : {A3{120, 70, 500}, A3{70, 120, 500}}) {
      const c::CheckResult r = c::envelope_check("top", V{0, 0, 1}, stock, env);
      CAD_CHECK(is(r, 60, 70, "short side", true));
    }
  // Fits one way round only by sorting: 100 x 60 on a 60 x 100 table.
  CAD_CHECK(c::envelope_check("top", V{0, 0, 1}, A3{100, 60, 20}, A3{60, 100, 500}).ok);
  // Does not fit either way: the long side is too long for both travels.
  CAD_CHECK(is(c::envelope_check("top", V{0, 0, 1}, A3{130, 60, 20}, A3{70, 120, 500}), 130, 120, "long side", false));
  // The Z travel is never swapped with X or Y: a tall part does not fit a wide, low machine.
  CAD_CHECK(is(c::envelope_check("top", V{0, 0, 1}, A3{10, 10, 300}, A3{400, 400, 250}), 300, 250, "Z travel", false));
  CAD_CHECK(c::envelope_check("side", V{1, 0, 0}, A3{10, 10, 300}, A3{400, 400, 250}).ok);
}

CAD_TEST(the_worst_pair_and_ties) {
  // All three differences equal (-10): the first pair, Z travel.
  CAD_CHECK(is(c::envelope_check("s", V{0, 0, 1}, A3{50, 30, 20}, A3{60, 40, 30}), 20, 30, "Z travel", true));
  // The two sides tie and beat Z: the long side comes first.
  CAD_CHECK(is(c::envelope_check("s", V{0, 0, 1}, A3{50, 30, 20}, A3{60, 40, 100}), 50, 60, "long side", true));
  // Z and the short side tie and beat the long side: Z.
  CAD_CHECK(is(c::envelope_check("s", V{0, 0, 1}, A3{50, 30, 20}, A3{90, 35, 25}), 20, 25, "Z travel", true));
  // The worst is by difference, not by ratio: 2 against 1 (twice, +1) loses to 500 against 495 (+5).
  CAD_CHECK(is(c::envelope_check("s", V{0, 0, 1}, A3{500, 30, 2}, A3{495, 40, 1}), 500, 495, "long side", false));
  // Two pairs fail: still one result, not ok, the worse one reported.
  CAD_CHECK(is(c::envelope_check("s", V{0, 0, 1}, A3{50, 45, 20}, A3{48, 40, 100}), 45, 40, "short side", false));
}

CAD_TEST(equal_fits) {
  CAD_CHECK(is(c::envelope_check("s", V{0, 0, 1}, A3{100, 60, 20}, A3{100, 60, 20}), 20, 20, "Z travel", true));
  CAD_CHECK(is(c::envelope_check("s", V{0, 0, 1}, A3{60, 100, 20}, A3{100, 60, 20}), 20, 20, "Z travel", true));
  // One representable step over is over: no tolerance is added.
  const double over = std::nextafter(20.0, 21.0);
  CAD_CHECK(is(c::envelope_check("s", V{0, 0, 1}, A3{100, 60, over}, A3{100, 60, 20}), over, 20, "Z travel", false));
  const double over60 = std::nextafter(60.0, 61.0);
  CAD_CHECK(is(c::envelope_check("s", V{0, 0, 1}, A3{100, over60, 20}, A3{100, 60, 20}), over60, 60, "short side", false));
  const double over100 = std::nextafter(100.0, 101.0);
  CAD_CHECK(is(c::envelope_check("s", V{0, 0, 1}, A3{over100, 60, 20}, A3{100, 60, 20}), over100, 100, "long side", false));
  // The name is copied as given, an empty one too.
  CAD_CHECK(c::envelope_check("", V{0, 0, 1}, A3{1, 1, 1}, A3{2, 2, 2}).entities == std::vector<std::string>{""});
  CAD_CHECK(c::envelope_check("op 2", V{0, 0, 1}, A3{1, 1, 1}, A3{2, 2, 2}).entities == std::vector<std::string>{"op 2"});
}
