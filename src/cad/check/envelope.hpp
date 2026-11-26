// envelope.hpp — envelope_check: the machine_envelope result of one setup, the check D-029 decides
// for `cad check` from the machine envelope a process may give (SPEC §5.2). It says whether the stock
// fits the machine's travel when the part stands with that setup's access direction along the spindle.
// A later task reads the `envelope` statement and calls this from `cad check`.
//
// The three pairs, for access direction a (with s the stock sizes along the part's x, y, z and e the
// travel along the machine's X, Y, Z):
// 1. "Z travel": s[k] against e[2], k being the axis a is longest along. In a setup the part stands
//    with the access direction along the spindle, so the stock's extent along the access axis is what
//    has to fit the Z travel. The sign of a does not matter, so only |a| decides k.
// 2. "long side": the longer of the other two stock sizes against max(e[0], e[1]).
// 3. "short side": the shorter of them against min(e[0], e[1]). Those two extents may go along the
//    machine's X and Y either way round — the vice can be turned a quarter turn — so the longer is
//    compared with the longer travel and the shorter with the shorter: if that pairing does not fit,
//    the other does not either.
//
// The stock is measured, not the finished part: the stock is what goes on the table. One result per
// setup reporting the worst pair keeps the report to one line per setup; when everything fits it shows
// the tightest margin.
//
// What is not counted: fixtures, tool length and overtravel. The check is a necessary test only — a
// stock it rejects does not fit, and one it accepts might still not.
//
// Examples (access, stock, envelope, then the three pairs measured/required and the differences):
// - +Z {0, 0, 1}, stock (100, 60, 20), envelope (400, 300, 250): 20/250, 100/400, 60/300; differences
//   -230, -300, -240, so the result is measured 20, required 250, note "Z travel", ok.
// - +X {1, 0, 0}, stock (100, 60, 20), envelope (50, 150, 250): k = 0 so up = 100, hi = 60, lo = 20,
//   ehi = 150, elo = 50; differences -150, -90, -30, so measured 20, required 50, note "short side",
//   ok.
// - -Y {0, -1, 0}, stock (100, 60, 300), envelope (400, 80, 250): up = 60, hi = 300, lo = 100,
//   ehi = 400, elo = 80; differences -190, -100, 20, so measured 100, required 80, note "short side",
//   not ok.
//
// Cost: O(1) arithmetic plus the setup name and note the result copies.
//
// Thread safety: a pure function of its arguments. It reads nothing outside them and holds no state,
// so concurrent calls on shared arguments are safe.
//
// No tolerance is added anywhere and none is taken as a parameter: a size equal to the travel fits,
// because only a size strictly greater than it fails. The reported pair is the largest
// measured - required, earliest when two are equal, so the result depends on nothing but its inputs.
//
// Only <algorithm>, <array>, <cmath>, <string>, <string_view>, cad/check/result.hpp and
// cad/math/vec3.hpp.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <string>
#include <string_view>

#include "cad/check/result.hpp"
#include "cad/math/vec3.hpp"

namespace cad::check {

// The machine_envelope result of one setup: rule "machine_envelope", entities { setup }, and measured,
// required and note from the reported pair (see the file header for the three pairs and which one is
// reported).
// In: setup, the setup's name; access, the setup's access direction, a unit vector along one axis
// (e.g. {0, 0, 1} or {-1, 0, 0}) — the sign is not read, and the comparisons are strict, so k is the
// earliest axis whose |component| is the largest and {0, 0, 0} leaves k = 0; stock, the stock's size
// along the part's x, y, z in mm; envelope, the machine's travel along its X, Y, Z in mm. All read
// only.
// Out: ok is true exactly when no pair has measured > required.
inline CheckResult envelope_check(std::string_view setup, cad::math::Vec3 access,
                                  const std::array<double, 3>& stock,
                                  const std::array<double, 3>& envelope) {
  const double a[3] = {access.x, access.y, access.z};
  const double s[3] = {stock[0], stock[1], stock[2]};
  int k = 0;
  if (std::fabs(a[1]) > std::fabs(a[k])) k = 1;
  if (std::fabs(a[2]) > std::fabs(a[k])) k = 2;
  const double up = s[k];
  const double p = (k == 0) ? s[1] : s[0];  // the two sizes the stock does not stand on
  const double q = (k == 2) ? s[1] : s[2];
  struct Pair {
    double measured;
    double required;
    const char* note;
  };
  const Pair pairs[3] = {{up, envelope[2], "Z travel"},
                         {std::max(p, q), std::max(envelope[0], envelope[1]), "long side"},
                         {std::min(p, q), std::min(envelope[0], envelope[1]), "short side"}};
  int worst = 0;
  bool ok = true;
  for (int i = 0; i < 3; ++i) {
    if (pairs[i].measured - pairs[i].required > pairs[worst].measured - pairs[worst].required) {
      worst = i;
    }
    if (pairs[i].measured > pairs[i].required) ok = false;
  }
  CheckResult out;
  out.rule = "machine_envelope";
  out.entities = {std::string(setup)};
  out.measured = pairs[worst].measured;
  out.required = pairs[worst].required;
  out.ok = ok;
  out.note = pairs[worst].note;
  return out;
}

}  // namespace cad::check
