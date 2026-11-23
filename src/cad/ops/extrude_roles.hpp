// extrude_roles.hpp — the role of each face of a body made by extrude_polygon (T-239, D-015). A
// role is the part of a generated face's name that says what the face is (SPEC §3.1.1); a later op
// task joins it to the op's name as op name + "." + role, e.g. bracket.end, bracket.side[-Y].
//
// The two caps are "end" (face kExtrudeEnd, at offset + height) and "start" (face kExtrudeStart, in
// the profile plane) — never "top" and "bottom": an extrude may run along X or Y as well as Z, so
// only the profile plane and its far counterpart name a cap whichever axis it runs along. The sides
// get "side", the role the stock's own faces have: no tool cut them, so the checks that look at cut
// faces leave them alone.
//
// A polygon's sides are numbered by the file's edge they were built over, "side[<k>]", counted from
// 1: they may face any way and two may face the same way, so only the file's edge order tells them
// apart, and a number follows that order without depending on which way round the points are listed
// — the same file read from the other side of the part gives the same names. A rectangle's sides are
// named by the direction each faces, "side[<side>]" (as a rect pocket's walls are), because its four
// sides face four different directions and the direction is what the user reads off the sketch.
//
// Cost: one pass over the faces, one normal lookup per side for a rectangle. Thread safety: the
// functions hold no state, read their input and return a new vector, so calls may run concurrently.
#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

#include "cad/ops/extrude.hpp"
#include "cad/ops/roles.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/handle.hpp"

namespace cad::ops {

// The roles of a polygon extrude's faces, indexed by face: side_edge is ExtrudeResult::side_edge on
// success. The result has side_edge.size() + kExtrudeFirstSide entries: "end", "start", then
// "side[<e + 1>]" for face kExtrudeFirstSide + k, e being the file's edge under that face, counted
// from 1. An empty side_edge gives just {"end", "start"}; side_edge's contents are not checked.
// Not noexcept: the result allocates.
inline std::vector<std::string> extrude_polygon_roles(std::span<const std::uint32_t> side_edge) {
  std::vector<std::string> out;
  out.reserve(side_edge.size() + kExtrudeFirstSide);
  out.push_back("end");
  out.push_back("start");
  for (const std::uint32_t e : side_edge)
    out.push_back("side[" + std::to_string(e + 1U) + "]");
  return out;
}

// The roles of a rectangle extrude's faces, indexed by face: b is ExtrudeResult::body on success.
// The result has b.faces.size() entries: "end" for face kExtrudeEnd, "start" for face kExtrudeStart,
// "side[<side>]" for every other face, <side> read from its outward normal by side_of. An empty body
// gives an empty vector. Precondition: b came from extrude_polygon given the four corners of an
// axis-aligned rectangle, so every face is a plane and the four sides face four different
// directions. Not noexcept: the result allocates.
inline std::vector<std::string> extrude_rect_roles(const cad::topo::Body& b) {
  std::vector<std::string> out;
  out.reserve(b.faces.size());
  const std::uint32_t n = static_cast<std::uint32_t>(b.faces.size());
  for (std::uint32_t f = 0; f < n; ++f) {
    if (f == kExtrudeEnd)
      out.push_back("end");
    else if (f == kExtrudeStart)
      out.push_back("start");
    else
      out.push_back("side[" +
                    side_of(outward_normal(b, cad::topo::make_handle<cad::topo::FaceTag>(f))) + "]");
  }
  return out;
}

}  // namespace cad::ops
