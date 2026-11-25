// shaft_roles.hpp — the role of each face of a stepped shaft, the solid make_shaft_solid builds
// (T-281, T-282, D-021). A role is the part of a generated face's name that says what the face is
// (SPEC §3.1.1); the revolve op names its faces op name + "." + role, e.g. shaft.shoulder[2].
// Nothing here runs the op: a caller takes the roles from this one function and indexes them by face.
//
// For a shaft of n steps (n >= 1) there are 2 n + 1 faces, in this order:
//
//   face 0        the wall of step 1 (the first step, at the start)
//   face 1        the start: the flat end the shaft begins at
//   face 2 i      the shoulder between step i and step i + 1     (i = 1 .. n - 1)
//   face 2 i + 1  the wall of step i + 1                         (i = 1 .. n - 1)
//   face 2 n      the end
//
// so the roles of a two-step shaft are {"side[1]", "start", "shoulder[1]", "side[2]", "end"}.
//
// The walls carry "side[<k>]", the role an extrude's sides have: no tool cut them, so the checks
// that look at cut faces leave them alone. A step's wall is numbered by the step, counted from 1 at
// the start, because a shaft's steps have no direction to be named by — every wall is a surface of
// revolution about the same axis — only an order along that axis, and a number follows that order
// whichever way the axis points.
//
// A shoulder takes the number of the step below it: shoulder[<k>] is where step k ends, so reading a
// step's own faces — its wall side[k] and the shoulder that closes it — shares one number.
//
// The wall of the first step comes before the start in face order, so face 0 is not an end: the first
// face is the one the Euler operators carve the others out of. A caller must take the roles from
// here rather than assume face 0 is an end.
//
// Cost: O(steps), one string per face. Thread safety: pure — the function holds no state and returns
// a new vector, so calls may run concurrently.
#pragma once

#include <cstddef>
#include <string>
#include <vector>

namespace cad::ops {

// The role of every face of a shaft of `steps` steps, indexed by face: "side[<k>]" for the wall of
// step k, "start", "shoulder[<k>]" for the shoulder between steps k and k + 1, "end". Steps and
// shoulders are numbered from 1, in decimal. The result has 2 steps + 1 entries for steps >= 1:
// "side[1]", "start", then "shoulder[<i>]" and "side[<i + 1>]" for i = 1 .. steps - 1, then "end".
// steps == 0 gives no roles. Not noexcept: the result allocates.
inline std::vector<std::string> shaft_roles(std::size_t steps) {
  std::vector<std::string> out;
  if (steps == 0)
    return out;
  out.reserve(2 * steps + 1);
  out.push_back("side[1]");
  out.push_back("start");
  for (std::size_t i = 1; i < steps; ++i) {
    out.push_back("shoulder[" + std::to_string(i) + "]");
    out.push_back("side[" + std::to_string(i + 1) + "]");
  }
  out.push_back("end");
  return out;
}

}  // namespace cad::ops
