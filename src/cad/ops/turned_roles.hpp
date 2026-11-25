// turned_roles.hpp — the role of each face of a turned solid, the solid make_turned_solid builds
// (T-289, D-023). A role is the part of a generated face's name that says what the face is
// (SPEC §3.1.1); the revolve op names its faces op name + "." + role. Nothing here runs the op: a
// caller takes the roles from the face list make_turned_solid returns and indexes them by face.
//
// The face list {wall 0, start, wall 1, wall 2, end} gives the roles
// {"side[1]", "start", "side[2]", "side[3]", "end"}.
// For a stair this gives exactly what shaft_roles gives: walls and shoulders counted from 1, a
// shoulder with the number of the section it closes.
//
// A wall carries "side[<k>]" whether it is a cylinder or a cone: a face's name must not change when
// a radius is edited from equal to unequal, because names are what `was` records and merges hang on
// (D-023).
//
// A shoulder takes the number of the section it closes: shoulder[<k>] is where section k ends, so
// reading a section's own faces — its wall side[k] and the shoulder that closes it — shares one
// number.
//
// The roles come from the builder's face list rather than from a count: whether a join has a
// shoulder depends on the radii the solid is built with, so the number of faces is not a function of
// the number of sections. Every entry is looked at alone — the order of the list and what is present
// in it are not checked.
//
// Cost: O(faces), one string per face. Thread safety: pure — the function holds no state, reads
// `faces` and returns a new vector, so calls may run concurrently.
#pragma once

#include <cstdint>
#include <span>
#include <string>
#include <vector>

#include "cad/ops/turned_solid.hpp"

namespace cad::ops {

// The role of every face of a turned solid, indexed like `faces`: "side[<section + 1>]" for a wall,
// "start", "shoulder[<section + 1>]" for a shoulder, "end". Sections are numbered from 1, in decimal;
// section + 1 is computed in 64 bits so the largest section does not wrap to 0. An entry is looked at
// alone: the order of `faces` and that anything is present in it are not checked. An empty list gives
// an empty vector. Not noexcept: the result allocates.
inline std::vector<std::string> turned_roles(std::span<const TurnFace> faces) {
  std::vector<std::string> out;
  out.reserve(faces.size());
  for (const TurnFace& f : faces) {
    switch (f.kind) {
    case TurnFaceKind::wall:
      out.push_back("side[" + std::to_string(static_cast<std::uint64_t>(f.section) + 1) + "]");
      break;
    case TurnFaceKind::start:
      out.push_back("start");
      break;
    case TurnFaceKind::shoulder:
      out.push_back("shoulder[" + std::to_string(static_cast<std::uint64_t>(f.section) + 1) + "]");
      break;
    case TurnFaceKind::end:
      out.push_back("end");
      break;
    }
  }
  return out;
}

}  // namespace cad::ops
