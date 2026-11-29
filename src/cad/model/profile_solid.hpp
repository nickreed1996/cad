// profile_solid.hpp — profile_solid(): the solid of a profile shape between two levels of a
// coordinate axis and the role of each of its faces. D-019: the ops that build a profile
// (op extrude, op contour) share one profile solid, so `op contour` builds its result with this
// and gets exactly the body and roles `op extrude` builds for the same profile, plane, offset
// and height.
//
//     profile_solid(shape{rounded_rect, center (50, 30), size (40, 12), radius 3}, 2, 0, 20, 1e-6)
//     // the rounded plate from z = 0 to z = 20; roles end, start, side[-Y], corner[+X-Y], ...
//
// The body and roles per kind (axis, offset, height and tol pass through unchanged and each
// builder validates them itself):
//
//   kind            body from                                                   roles from
//   rect            extrude_polygon(pts, ...) with the four corners             extrude_rect_roles(body)
//   rounded_rect    extrude_rounded_rect(center, size, radius, ...)             extrude_ring_roles(body, axis)
//   polygon         extrude_polygon(points, ...)                                extrude_polygon_roles(side_edge)
//   rounded_polygon extrude_rounded_polygon(points, radius, ...)                the result's roles
//   slot            extrude_slot(center, size, ...)                             the result's roles
//   circle          extrude_circle(center, diameter, ...)                       the result's roles
//   outline         extrude_outline(edges, ...)                                 the result's roles
//
// The kind alone picks the builder and only that kind's fields are read: a record whose `radius`
// decided would let a stale field change the shape, so a rect with a leftover radius is a rect.
// The roles differ per builder because the faces are named differently: a rect's sides by
// direction, a polygon's by the file's edge number, a circle has one `side` and its face order
// is side, start, end. Cost is the builder's. Thread safe: it builds and returns new values.
//
// See cad/model/profile_shape.hpp for the record and cad/ops/extrude*.hpp for the builders.
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include "cad/model/profile_shape.hpp"
#include "cad/ops/extrude.hpp"
#include "cad/ops/extrude_circle.hpp"
#include "cad/ops/extrude_outline.hpp"
#include "cad/ops/extrude_rect.hpp"
#include "cad/ops/extrude_roles.hpp"
#include "cad/ops/extrude_rounded_polygon.hpp"
#include "cad/ops/extrude_slot.hpp"
#include "cad/topo/body.hpp"

namespace cad::model {

// The result of profile_solid: on success error == none, body is the solid and roles[f] is the
// role of face f, with roles.size() == body.faces.size(). Otherwise error is the builder's and
// body and roles are empty.
struct ProfileSolid {
  cad::ops::ExtrudeError error = cad::ops::ExtrudeError::none;
  cad::topo::Body body;
  std::vector<std::string> roles;
};

// Builds the solid of s's profile between the two levels of a coordinate axis, by calling the one
// extrude builder that matches s.kind. s.run is not looked at; the caller checks it first.
// axis, offset, height and tol go to the builder unchanged and it validates them. Cost is the
// builder's. Builds and returns new values, so it is thread safe.
inline ProfileSolid profile_solid(const ProfileShape& s, std::uint8_t axis, double offset,
                                  double height, double tol) {
  using cad::ops::ExtrudeError;
  switch (s.kind) {
  case ProfileKind::rect: {
    const double u0 = s.center[0] - s.size[0] / 2.0;
    const double u1 = s.center[0] + s.size[0] / 2.0;
    const double v0 = s.center[1] - s.size[1] / 2.0;
    const double v1 = s.center[1] + s.size[1] / 2.0;
    const std::array<std::array<double, 2>, 4> pts = {
        std::array<double, 2>{u0, v0}, std::array<double, 2>{u1, v0},
        std::array<double, 2>{u1, v1}, std::array<double, 2>{u0, v1}};
    auto res = cad::ops::extrude_polygon(pts, axis, offset, height, tol);
    if (res.error != ExtrudeError::none)
      return ProfileSolid{res.error, cad::topo::Body{}, {}};
    std::vector<std::string> roles = cad::ops::extrude_rect_roles(res.body);
    return ProfileSolid{ExtrudeError::none, std::move(res.body), std::move(roles)};
  }
  case ProfileKind::rounded_rect: {
    auto res = cad::ops::extrude_rounded_rect(s.center, s.size, s.radius, axis, offset, height,
                                              tol);
    if (res.error != ExtrudeError::none)
      return ProfileSolid{res.error, cad::topo::Body{}, {}};
    std::vector<std::string> roles = cad::ops::extrude_ring_roles(res.body, axis);
    return ProfileSolid{ExtrudeError::none, std::move(res.body), std::move(roles)};
  }
  case ProfileKind::polygon: {
    auto res = cad::ops::extrude_polygon(s.points, axis, offset, height, tol);
    if (res.error != ExtrudeError::none)
      return ProfileSolid{res.error, cad::topo::Body{}, {}};
    std::vector<std::string> roles = cad::ops::extrude_polygon_roles(res.side_edge);
    return ProfileSolid{ExtrudeError::none, std::move(res.body), std::move(roles)};
  }
  case ProfileKind::rounded_polygon: {
    auto res = cad::ops::extrude_rounded_polygon(s.points, s.radius, axis, offset, height, tol);
    if (res.error != ExtrudeError::none)
      return ProfileSolid{res.error, cad::topo::Body{}, {}};
    return ProfileSolid{ExtrudeError::none, std::move(res.body), std::move(res.roles)};
  }
  case ProfileKind::slot: {
    auto res = cad::ops::extrude_slot(s.center, s.size, axis, offset, height, tol);
    if (res.error != ExtrudeError::none)
      return ProfileSolid{res.error, cad::topo::Body{}, {}};
    return ProfileSolid{ExtrudeError::none, std::move(res.body), std::move(res.roles)};
  }
  case ProfileKind::circle: {
    auto res = cad::ops::extrude_circle(s.center, s.diameter, axis, offset, height, tol);
    if (res.error != ExtrudeError::none)
      return ProfileSolid{res.error, cad::topo::Body{}, {}};
    return ProfileSolid{ExtrudeError::none, std::move(res.body), std::move(res.roles)};
  }
  case ProfileKind::outline: {
    auto res = cad::ops::extrude_outline(s.edges, axis, offset, height, tol);
    if (res.error != ExtrudeError::none)
      return ProfileSolid{res.error, cad::topo::Body{}, {}};
    return ProfileSolid{ExtrudeError::none, std::move(res.body), std::move(res.roles)};
  }
  }
  return ProfileSolid{ExtrudeError::ring, cad::topo::Body{}, {}};
}

}  // namespace cad::model
