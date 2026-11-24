// contour_roles.hpp — the role a contour gives each face of the solid it builds (T-272, D-019).
// op contour cuts around the outside of a block and builds its result as the solid of the profile —
// the same body op extrude builds — so its faces arrive named like an extrude's ("end", "start",
// "side[-Y]", "round[+X]"). A contour is a process-native op, and its faces are named like a
// pocket's: walls. This translates one role at a time; the runner that calls it is a later task.
//
//   contour_roles({"end", "start", "side[-Y]", "round[+X]", "side[+Y]", "round[-X]"})
//   // {"", "", "wall[-Y]", "end[+X]", "wall[+Y]", "end[-X]"}
//
// The first rule that applies wins. The match is exact bytes and case-sensitive.
//
//   role                        result
//   side                        wall
//   side[<X>], X not empty      wall[<X>]
//   round[<X>], X not empty     end[<X>]
//   corner[<X>], X not empty    the role unchanged
//   anything else               ""
//
// "<X>" means the role starts with the prefix, its last character is ']', and at least one character
// lies between them; X is everything between, copied as it is, so side[[x]] gives wall[[x]]. side[],
// side[+X, sides, Side and xside[+X] match no rule and give "".
//
// A contour's walls are walls and not sides because the role names belong to the op type, not to the
// shape of the face: a rule that asks for the walls a cutter left finds them under one name whether
// the cutter sunk into a pocket or ran around the outside.
//
// A slot's round ends become end[...] because a slot pocket's round ends are end[...]. There is no
// clash with a cap: in a contour the plain end role is not used.
//
// end and start give "" because those two are the faces across the cut: they were faces of the block
// and keep the names they had. An empty role tells the runner "do not rename this face".
//
// Cost: O(total length) — one pass over the roles, each one scanned and copied once. Thread safety:
// both functions are pure, holding no state and returning a new value, so calls may run concurrently.
#pragma once

#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace cad::ops {

namespace detail {

// The characters of role that lie between prefix and the role's last character, for the bracketed
// rules of the table above: "" unless role starts with prefix, ends with ']' and has at least one
// character between them.
inline std::string_view contour_bracket_body(std::string_view role, std::string_view prefix) {
  if (role.size() < prefix.size() + 2 || role.compare(0, prefix.size(), prefix) != 0 ||
      role.back() != ']')
    return {};
  return role.substr(prefix.size(), role.size() - prefix.size() - 1);
}

}  // namespace detail

// The contour role for one role of an extruded solid: the result of the first rule of the table
// above that role matches, "" when it matches none — which includes the block's two caps end and
// start, the faces across the cut, which keep the names they had. Not noexcept: the result
// allocates.
inline std::string contour_role(std::string_view role) {
  if (role == "side")
    return "wall";
  const std::string_view side = detail::contour_bracket_body(role, "side[");
  if (!side.empty())
    return "wall[" + std::string(side) + "]";
  const std::string_view round = detail::contour_bracket_body(role, "round[");
  if (!round.empty())
    return "end[" + std::string(round) + "]";
  if (!detail::contour_bracket_body(role, "corner[").empty())
    return std::string(role);
  return {};
}

// contour_role of every entry of roles, in order: the result has roles.size() entries, and an empty
// input gives an empty vector. Not noexcept: the result allocates.
inline std::vector<std::string> contour_roles(std::span<const std::string> roles) {
  std::vector<std::string> out;
  out.reserve(roles.size());
  for (const std::string& role : roles)
    out.push_back(contour_role(role));
  return out;
}

}  // namespace cad::ops
