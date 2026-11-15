// identity_text.hpp — the identity diff as text (docs/algorithms/diff.md, "Identity level"): one line
// per identity change, which `cad diff --faces` prints. The prefixes line up with the source diff's:
// "- " removed, "+ " added, "~ " changed, "> " moved. A shift along one axis reads like "-2 Z"
// (SPEC §7.1's example "cable_slot.floor moved −2.0 Z") because most moves in a 3-axis part are
// along an axis; any other shift reads as the triple "(x, y, z)". Numbers are three decimals of a
// mm — a micron — trimmed so 2 reads "2", printed with C's std::snprintf "%.3f", a fixed format
// that is identical in every build (D-004). The number formatter is a local copy rather than
// cad/check's because diff and check have the same rank and a module may only include lower ranks.
// The tolerance decides which components of a shift count as beyond it. Cost: linear in the number
// of changes, with formatting work per line. Thread safe: these functions only read their
// arguments.

#pragma once

#include <cmath>
#include <cstddef>
#include <cstdio>
#include <span>
#include <string>

#include "cad/diff/identity_diff.hpp"
#include "cad/math/vec3.hpp"

namespace cad::diff {

// v written with std::snprintf "%.3f" into a char buffer of 64, then trailing '0's removed, then a
// trailing '.' removed; "-0" becomes "0". 2 gives "2", 3.175 "3.175", 1/3 "0.333", -0.0001 "0".
inline std::string length_text(double v) {
  char buf[64];
  std::snprintf(buf, sizeof(buf), "%.3f", v);
  std::string s(buf);
  while (!s.empty() && s.back() == '0') {
    s.pop_back();
  }
  if (!s.empty() && s.back() == '.') {
    s.pop_back();
  }
  if (s == "-0") {
    s = "0";
  }
  return s;
}

// A shift in model units. beyond(c) is std::fabs(c) > tol. When exactly one of v.x, v.y, v.z is
// beyond tol: length_text of that component + " X", " Y" or " Z" (e.g. "-2 Z"). Otherwise (none,
// two or three beyond): "(" + length_text(v.x) + ", " + length_text(v.y) + ", " +
// length_text(v.z) + ")".
inline std::string shift_text(math::Vec3 v, double tol) {
  const std::size_t count = (std::fabs(v.x) > tol ? 1u : 0u) +
                            (std::fabs(v.y) > tol ? 1u : 0u) +
                            (std::fabs(v.z) > tol ? 1u : 0u);
  if (count == 1u) {
    if (std::fabs(v.x) > tol) {
      return length_text(v.x) + " X";
    }
    if (std::fabs(v.y) > tol) {
      return length_text(v.y) + " Y";
    }
    return length_text(v.z) + " Z";
  }
  return "(" + length_text(v.x) + ", " + length_text(v.y) + ", " + length_text(v.z) + ")";
}

// The identity diff as text. For each change in order, one line ending in "\n": disappeared
// "- " + name; appeared "+ " + name; changed "~ " + name; moved "> " + name + " moved " +
// shift_text(shift, tol). Empty for no changes. tol goes to shift_text.
inline std::string identity_text(std::span<const FaceChange> changes, double tol) {
  std::string out;
  for (const FaceChange& c : changes) {
    switch (c.kind) {
    case FaceChangeKind::disappeared:
      out += "- " + c.name;
      break;
    case FaceChangeKind::appeared:
      out += "+ " + c.name;
      break;
    case FaceChangeKind::changed:
      out += "~ " + c.name;
      break;
    case FaceChangeKind::moved:
      out += "> " + c.name + " moved " + shift_text(c.shift, tol);
      break;
    }
    out += '\n';
  }
  return out;
}

}  // namespace cad::diff
