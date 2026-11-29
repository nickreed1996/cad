// roles.hpp — the role of each face an op makes (T-135): floor, wall[<side>], corner[<side><side>],
// end[<side>], bore. A role is the part of a generated face's name that says what the face is
// (SPEC §3.1.1, the role table of docs/algorithms/naming.md); a later model task joins it to the
// op's name as op name + "." + role, e.g. top_face.floor, cable_slot.wall[-Y],
// cable_slot.corner[+X-Y], mount[k].bore. This file only produces the roles.
//
// How each op's roles are found:
// - face_mill (T-123): every slab face in the result is the floor, so every tool face the floor
//   came from is "floor".
// - pocket (T-125, square corners): the tool faces the floor came from are "floor"; each wall is
//   "wall[<side>]", the side of the profile it bounds, read from the wall's outward normal.
// - the recess ops (T-133): the floor; plane walls "wall[<side>]" the same way; cylinder walls
//   "corner[<s><s>]", the two profile-axis signs of the corner arc's midpoint seen from its centre;
//   a hole's wall is the "bore".
// - a slot pocket (the slot_ring outline of T-210, the roles of T-213): the floor and the plane
//   walls as for the recess ops; a cylinder wall is "end[<side>]", the one side of the half
//   circle's centre that its midpoint lies on.
// - a polygon pocket (the file's profile polygon, the roles of T-221): the floor and plane walls
//   named not by a side but by the file's edge number, "wall[<k>]", counted from 1 so that the wall
//   under the file's first edge is wall[1].
// - a rounded polygon pocket (the same polygon with its convex corners rounded, the roles of
//   T-238): those walls, plus "corner[<k>]" for a cylinder wall, <k> the number of the file's point
//   it rounds.
//
// A wall's side comes from its normal, never from a fixed tool face order: the tool's corner order
// depends on the access direction (T-125) and a recess ring's edge order on the face's frame
// (T-133), while the normal is the same answer either way. A corner's sides come from the arc's
// midpoint because both signs are nonzero there: the arc is a quarter turn about its centre.
//
// A slot's round end gets "end", not "corner" and not "wall": it is not where two walls meet, so it
// is not a corner, and it is not a side wall either — a rule about the tool that fits an end (its
// radius) and a rule about wall thickness want to tell the two apart. Its side comes from the arc's
// midpoint rather than from the ring's edge order for the same reason a wall's side comes from its
// normal: the edge order depends on the face's frame and on the slot's direction, the midpoint does
// not.
//
// A polygon's walls get a number, not a side: they may face any way and two may face the same way,
// so only the order of the file's edges tells them apart — and that order is what the user sees in
// the file. The number counts from 1, like pattern instances (SPEC §3.4.1), and follows the file's
// edge order, not the ring's, so the names do not change when the same file is cut from the other
// side of the part and its ring runs backwards.
//
// The boolean ops get lists indexed by tool face because those lists go to carry_names (T-127) as
// tool names; a recess gets one indexed by result face because it keeps every old face's index and
// appends its own.
//
// side_of breaks ties by keeping the first (lower) axis, and a zero vector gives "-X" because a
// component of 0.0 is not greater than 0.0; no tolerance is taken.
//
// Cost: one pass over the op's floor and wall lists, plus one curve point per cylindrical wall for
// recess_roles and slot_roles. Thread safety: the functions hold no state, read their body and
// return a new vector, so calls may run concurrently.
#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "cad/geom/circle.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/ops/face_mill.hpp"
#include "cad/ops/pocket.hpp"
#include "cad/ops/recess_topology.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/geometry.hpp"

namespace cad::ops {

// The side a direction points to: k = the axis (0 x, 1 y, 2 z) of the component with the largest
// absolute value (k starts at 0 and moves to i = 1, 2 only when |c[i]| > |c[k]|, so ties keep the
// first); the result is '+' if that component > 0.0, else '-', followed by "XYZ"[k]. So "+X" or
// "-Z"; a zero vector gives "-X". The only comparison is against 0.0, so no tolerance is taken.
inline std::string side_of(cad::math::Vec3 d) {
  const double c[3] = {d.x, d.y, d.z};
  std::size_t k = 0;
  for (std::size_t i = 1; i < 3; ++i) {
    if (std::fabs(c[i]) > std::fabs(c[k]))
      k = i;
  }
  std::string s;
  s += (c[k] > 0.0) ? '+' : '-';
  s += "XYZ"[k];
  return s;
}

// The outward normal of planar face f: its plane's normal, negated when the face is reversed.
// Precondition: f is a planar face of b with its surface in range.
inline cad::math::Vec3 outward_normal(const cad::topo::Body& b, cad::topo::FaceId f) {
  const cad::topo::Face& fa = cad::topo::at(b, f);
  const cad::math::Vec3 n = b.planes[fa.surface.index].normal;
  return fa.reversed ? -n : n;
}

namespace detail {

// out[k] = role, growing out with "" entries as needed.
inline void set_role(std::vector<std::string>& out, std::uint32_t k, std::string role) {
  if (out.size() <= static_cast<std::size_t>(k))
    out.resize(static_cast<std::size_t>(k) + 1);
  out[static_cast<std::size_t>(k)] = std::move(role);
}

}  // namespace detail

// Tool names for face_mill: for each f in r.floor, out[r.source[f].face.index] = "floor". The list
// is indexed by tool face and grows with "" entries as needed, so its size is the largest such
// index + 1; it is empty if r.floor is.
inline std::vector<std::string> face_mill_tool_names(const FaceMillResult& r) {
  std::vector<std::string> out;
  for (const std::uint32_t f : r.floor)
    detail::set_role(out, r.source[static_cast<std::size_t>(f)].face.index, "floor");
  return out;
}

// Tool names for pocket, indexed by tool face and grown with "" entries as needed: for each f in
// r.floor (in order), out[k] = "floor"; then for each f in r.walls (in order),
// out[k] = "wall[" + side_of(-outward_normal(r.body, f)) + "]". A wall bounds the profile side its
// negated outward normal points to, because the wall's outward normal points into the pocket, away
// from that side. k = r.source[f].face.index; entries for tool faces that made no face stay "".
inline std::vector<std::string> pocket_tool_names(const PocketResult& r) {
  std::vector<std::string> out;
  for (const std::uint32_t f : r.floor)
    detail::set_role(out, r.source[static_cast<std::size_t>(f)].face.index, "floor");
  for (const std::uint32_t f : r.walls) {
    const cad::topo::FaceId face = cad::topo::make_handle<cad::topo::FaceTag>(f);
    detail::set_role(out, r.source[static_cast<std::size_t>(f)].face.index,
                     "wall[" + side_of(-outward_normal(r.body, face)) + "]");
  }
  return out;
}

// Roles of a recess's faces, indexed by result face: out has b.faces.size() entries, "" for every
// face the op did not make, except out[t.floor] = "floor" and, for each k, out[t.walls[k]] =
// "bore" when hole; otherwise a planar wall gives "wall[" + side_of(-outward_normal(b, wall)) + "]"
// and a cylinder wall gives "corner[" with, for each axis i = 0, 1, 2 in order except `axis`, the
// sign of component i of d = m - c, where m = curve_point(b, e.curve, 0.5 * (e.t0 + e.t1)) for the
// edge e = t.top_edges[k] and c = b.circles[e.curve.index].frame.origin.
// Precondition: t came from add_recess on b (walls planar or cylindrical, top edges lines or
// circles).
inline std::vector<std::string> recess_roles(const cad::topo::Body& b, const RecessTopology& t,
                                             std::uint8_t axis, bool hole) {
  std::vector<std::string> out(b.faces.size());
  out[t.floor.index] = "floor";
  const std::size_t ax = static_cast<std::size_t>(axis);
  for (std::size_t k = 0; k < t.walls.size(); ++k) {
    const cad::topo::FaceId wall = t.walls[k];
    if (hole) {
      out[wall.index] = "bore";
      continue;
    }
    if (cad::topo::at(b, wall).surface.kind == cad::topo::SurfaceKind::plane) {
      out[wall.index] = "wall[" + side_of(-outward_normal(b, wall)) + "]";
      continue;
    }
    const cad::topo::Edge& e = cad::topo::at(b, t.top_edges[k]);
    const cad::math::Point3 m = cad::topo::curve_point(b, e.curve, 0.5 * (e.t0 + e.t1));
    const cad::geom::Circle& c = b.circles[e.curve.index];
    const cad::math::Vec3 d = m - c.frame.origin;
    const double dc[3] = {d.x, d.y, d.z};
    std::string s = "corner[";
    for (std::size_t i = 0; i < 3; ++i) {
      if (i == ax)
        continue;
      s += (dc[i] > 0.0) ? '+' : '-';
      s += "XYZ"[i];
    }
    s += ']';
    out[wall.index] = std::move(s);
  }
  return out;
}

// Roles of a slot pocket's faces, indexed by result face. out has b.faces.size() entries, "" for
// every face the op did not make, except out[t.floor.index] = "floor" and, for each k with
// wall = t.walls[k]: a planar wall gives "wall[" + side_of(-outward_normal(b, wall)) + "]" as
// recess_roles does, and a cylinder wall gives "end[" + side_of(d) + "]" where d = m - c,
// e = cad::topo::at(b, t.top_edges[k]), m = cad::topo::curve_point(b, e.curve, 0.5 * (e.t0 + e.t1))
// and c = b.circles[e.curve.index].frame.origin. A slot's half-cylinder end has one side, not the
// two a corner arc has, so one sign replaces recess_roles' pair.
// Precondition: t came from add_recess on b with a slot_ring ring (walls planar or cylindrical, top
// edges lines or circles).
// No axis argument is needed: side_of takes the component of d with the largest absolute value, and
// at the middle of an end that component is the slot's own direction, by a full radius, against
// rounding noise in the other two.
inline std::vector<std::string> slot_roles(const cad::topo::Body& b, const RecessTopology& t) {
  std::vector<std::string> out(b.faces.size());
  out[t.floor.index] = "floor";
  for (std::size_t k = 0; k < t.walls.size(); ++k) {
    const cad::topo::FaceId wall = t.walls[k];
    if (cad::topo::at(b, wall).surface.kind == cad::topo::SurfaceKind::plane) {
      out[wall.index] = "wall[" + side_of(-outward_normal(b, wall)) + "]";
      continue;
    }
    const cad::topo::Edge& e = cad::topo::at(b, t.top_edges[k]);
    const cad::math::Point3 m = cad::topo::curve_point(b, e.curve, 0.5 * (e.t0 + e.t1));
    const cad::geom::Circle& c = b.circles[e.curve.index];
    out[wall.index] = "end[" + side_of(m - c.frame.origin) + "]";
  }
  return out;
}

// Roles of a polygon pocket's faces, indexed by result face. out has b.faces.size() entries, "" for
// every face the op did not make, except out[t.floor.index] = "floor" and, with n = t.walls.size(),
// out[t.walls[k].index] = "wall[" + std::to_string(e + 1) + "]" where e = reversed ? n - 1 - k : k.
// A wall is named by the number of the file's edge it lies under, counted from 1, not by a side, and
// no geometry is read. The recess makes wall k under ring edge k. The ring keeps the file's first
// point first; when the face's own frame sees the file's points clockwise the ring runs through the
// others backwards, so ring edge k is then the file's edge n - 1 - k (ring edge 0 runs from the first
// point to the last one, which is the file's closing edge, number n). `reversed` is reported by the
// op that cuts the polygon; nothing is computed from the body here.
// Precondition: t came from add_recess on b with a polygon ring or an outline ring (polygon_pocket or
// outline_pocket). The walls may be planes or cylinders: no geometry is read here, so wall k is named
// by the outline's edge it stands on, whatever its kind (D-056).
inline std::vector<std::string> polygon_roles(const cad::topo::Body& b, const RecessTopology& t,
                                              bool reversed) {
  std::vector<std::string> out(b.faces.size());
  out[t.floor.index] = "floor";
  const std::size_t n = t.walls.size();
  for (std::size_t k = 0; k < n; ++k) {
    const std::size_t e = reversed ? n - 1 - k : k;
    out[t.walls[k].index] = "wall[" + std::to_string(e + 1) + "]";
  }
  return out;
}

// Roles of a rounded polygon pocket's faces (T-238), indexed by result face. out has
// b.faces.size() entries, "" for every face the op did not make, except out[t.floor.index] =
// "floor" and, for each wall of t.walls in order and with i = the number of planar walls before it:
// a planar wall gives "wall[" + std::to_string(reversed ? n - i : i + 1) + "]" and a cylinder wall
// gives "corner[" + std::to_string((reversed && i != 0) ? n - i + 1 : i + 1) + "]", where n is the
// number of planar walls in t.walls — the number of the file's points.
// A wall is named by the number of the file's edge it leaves, a corner by the number of the file's
// point it rounds, both counted from 1 and both following the file rather than the ring, so the
// names do not change when the same file is cut from the other side of the part and its ring runs
// backwards. A reflex corner is not rounded, so the recess makes no cylinder wall there and that
// point number has no face. `reversed` is reported by the op that cuts the polygon; nothing is
// computed from the body here.
// Precondition: t came from rounded_polygon_pocket on b, whose walls are, for each ring corner in
// the ring's order, the corner's cylinder wall when the corner is rounded and then the planar wall
// that leaves the corner. With no cylinder wall the result is polygon_roles(b, t, reversed).
// Reads no geometry except each wall's surface kind. Cost: O(t.walls.size()).
inline std::vector<std::string> rounded_polygon_roles(const cad::topo::Body& b,
                                                      const RecessTopology& t, bool reversed) {
  std::vector<std::string> out(b.faces.size());
  out[t.floor.index] = "floor";
  std::size_t n = 0;
  for (const cad::topo::FaceId w : t.walls) {
    if (cad::topo::at(b, w).surface.kind == cad::topo::SurfaceKind::plane)
      ++n;
  }
  std::size_t i = 0;
  for (const cad::topo::FaceId w : t.walls) {
    if (cad::topo::at(b, w).surface.kind == cad::topo::SurfaceKind::plane) {
      out[w.index] = "wall[" + std::to_string(reversed ? n - i : i + 1) + "]";
      ++i;
      continue;
    }
    out[w.index] = "corner[" + std::to_string((reversed && i != 0) ? n - i + 1 : i + 1) + "]";
  }
  return out;
}

}  // namespace cad::ops
