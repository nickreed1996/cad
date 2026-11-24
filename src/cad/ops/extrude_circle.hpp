// cad/ops/extrude_circle.hpp — the body of `op extrude` when the profile is a circle (SPEC §4.2.4).
//
// A circle drawn in a coordinate plane extrudes to a solid cylinder. The solid comes from
// make_cylinder_solid (T-261); this file places it on the XY, XZ or YZ plane with the same meaning
// of profile coordinates, offset and height as extrude_polygon, and names the three faces.
//
//   extrude_circle({50, 30}, 10.0, 2, 0.0, 20.0, 1e-6)
//   // the cylinder of diameter 10 about the axis through (50, 30), z from 0 to 20;
//   // roles: side, start, end
//
// A profile point (u, v) is the part point {offset, u, v} for axis 0 (the YZ plane), {u, offset, v}
// for axis 1 (XZ) and {u, v, offset} for axis 2 (XY); the solid grows by height along +axis from the
// plane at offset. The frame handed to make_cylinder_solid is right-handed, so on XZ — normal +Y —
// it runs Z then X: the plane's u is the profile's v (Z) and the plane's v is the profile's u (X),
// swapped. On YZ and XY the profile's u and v are the plane's u and v unchanged.
//
// The body has three faces and roles has one entry per face, in face order: face 0 the wall is
// "side", face 1 the start in the profile plane is "start", face 2 the end at offset + height is
// "end". The order is side, start, end — NOT end, start, side as for the other extrudes — because
// make_cylinder_solid's first face is the wall; a caller must take the roles from here and not
// assume face 0 is the end. The wall is plain "side": there is only one, so it needs no direction to
// tell it from another.
//
// Cost: O(1) — one solid build, no loop over a profile. Thread safety: builds and returns new
// values, shares no state.

#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include "cad/geom/plane.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/ops/cylinder_solid.hpp"
#include "cad/ops/extrude.hpp"
#include "cad/topo/body.hpp"

namespace cad::ops {

// The result of extrude_circle. On success error == none, body is the cylinder and roles has its
// three entries; otherwise body and roles are empty. solid carries make_cylinder_solid's reason
// when error == prism, and is none otherwise.
struct ExtrudeCircleResult {
  ExtrudeError error = ExtrudeError::none;
  CylinderSolidError solid = CylinderSolidError::none;
  cad::topo::Body body;
  std::vector<std::string> roles;
};

// Builds the solid cylinder that `op extrude` makes from a circle profile.
// Inputs: center is the profile point (u, v) in mm, read as described at the top of this file;
// diameter the circle's diameter in mm; axis the plane's normal (0 the YZ plane, 1 XZ, 2 XY);
// offset the plane's position along that axis in mm; height the length of the extrusion along
// +axis in mm; tol the working tolerance in mm, finite and > 0.
// Returns an ExtrudeCircleResult; the first failing check ends the call, so the checks run in this
// order: tol finite and > 0 (bad_tolerance), axis <= 2 (bad_axis), offset finite (bad_offset),
// height finite and > 0 (bad_height), then make_cylinder_solid with the base plane and the center in
// it (any reason it gives is reported as error == prism with that reason in solid).
// On success error == none, body is the cylinder and roles == {"side", "start", "end"}.
inline ExtrudeCircleResult extrude_circle(std::array<double, 2> center, double diameter,
                                          std::uint8_t axis, double offset, double height,
                                          double tol) {
  ExtrudeCircleResult result;
  if (!(std::isfinite(tol) && tol > 0.0)) {
    result.error = ExtrudeError::bad_tolerance;
    return result;
  }
  if (axis > 2) {
    result.error = ExtrudeError::bad_axis;
    return result;
  }
  if (!std::isfinite(offset)) {
    result.error = ExtrudeError::bad_offset;
    return result;
  }
  if (!(std::isfinite(height) && height > 0.0)) {
    result.error = ExtrudeError::bad_height;
    return result;
  }

  cad::geom::Plane base;
  double cu = 0.0;
  double cv = 0.0;
  if (axis == 0) {
    base = cad::geom::Plane{{offset, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}, {1.0, 0.0, 0.0}};
    cu = center[0];
    cv = center[1];
  } else if (axis == 1) {
    base = cad::geom::Plane{{0.0, offset, 0.0}, {0.0, 0.0, 1.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}};
    cu = center[1];
    cv = center[0];
  } else {
    base = cad::geom::Plane{{0.0, 0.0, offset}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};
    cu = center[0];
    cv = center[1];
  }

  cad::ops::CylinderSolidBuild cb =
      cad::ops::make_cylinder_solid(base, cu, cv, diameter / 2.0, height, tol);
  if (cb.error != cad::ops::CylinderSolidError::none) {
    result.error = ExtrudeError::prism;
    result.solid = cb.error;
    return result;
  }
  result.body = std::move(cb.body);
  result.roles = {"side", "start", "end"};
  return result;
}

}  // namespace cad::ops
