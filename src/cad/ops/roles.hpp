// roles.hpp — the role of each face an op makes (T-135): floor, wall[<side>], corner[<side><side>],
// bore.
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

// The side a direction points to: "+X", "-Z"; a zero vector gives "-X".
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

// Tool names for face_mill: "floor" at every tool face the floor came from.
inline std::vector<std::string> face_mill_tool_names(const FaceMillResult& r) {
  std::vector<std::string> out;
  for (const std::uint32_t f : r.floor)
    detail::set_role(out, r.source[static_cast<std::size_t>(f)].face.index, "floor");
  return out;
}

// Tool names for pocket: "floor" and "wall[<side>]" by tool face.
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

// Roles of a recess's faces, by result face.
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

}  // namespace cad::ops
