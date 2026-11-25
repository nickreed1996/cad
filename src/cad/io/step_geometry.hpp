// step_geometry.hpp — the STEP instances of the kernel's geometry: one function per kernel geometry
// type, writing CARTESIAN_POINT, DIRECTION, AXIS2_PLACEMENT_3D, PLANE, CYLINDRICAL_SURFACE,
// CONICAL_SURFACE, LINE and CIRCLE (docs/algorithms/step.md, "The entity subset").
//
// Bottom-up order. Each function adds the instances it refers to before the entity that refers to
// them, so every step_ref names an instance already in the file and the file reads top to bottom. The
// number a function returns is the number of the last instance it added — the one the caller refers to.
//
// The frame. A kernel Plane becomes the placement (origin, normal, x_dir): the STEP axis is the plane's
// normal and the STEP reference direction is the plane's x_dir, so the parametrization STEP gives a
// PLANE, a CYLINDRICAL_SURFACE or a CIRCLE is the kernel's own, and a circle's angle t is the STEP
// circle's parameter. The plane's y_dir is not written: STEP derives it from the axis and the reference
// direction.
//
// The line. STEP's line is point + t * vector, so the LINE gets the kernel line's origin and a VECTOR
// whose direction is the kernel line's dir and whose magnitude is written 1.; t then stays the kernel's
// line parameter and no scale factor enters.
//
// The cone. STEP's CONICAL_SURFACE holds the radius at the placement's origin and the semi angle
// between the axis and a generator — the same two numbers the kernel's Cone holds — and the plane angle
// unit this writer declares is the radian, so both are written unchanged.
//
// No deduplication. Each call writes its own instances even when the same point or frame is given
// twice; the B-rep task writes each geometry record once.
//
// The values. Nothing is normalized or rounded: every coordinate, direction component and radius is
// written exactly as given, through step_real.
//
// Cost: each call appends a fixed number of instances, and an instance costs what step_real costs for
// its numbers.
//
// Thread safety: the geometry argument is read only, so it can be shared. Each call appends to the
// StepFile it is given, so one StepFile must be written by one thread at a time.
#pragma once

#include <string>

#include "cad/geom/circle.hpp"
#include "cad/geom/cone.hpp"
#include "cad/geom/cylinder.hpp"
#include "cad/geom/line.hpp"
#include "cad/geom/plane.hpp"
#include "cad/io/step_file.hpp"
#include "cad/io/step_text.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"

namespace cad::io {

// The text of a triple of reals: "(" + step_real(x) + "," + step_real(y) + "," + step_real(z) + ")",
// e.g. (0.,0.,20.) for (0.0, 0.0, 20.0). In: x, y, z, the three values as they stand. Writes only the
// three step_real texts; the caller adds the entity around them.
inline std::string step_triple(double x, double y, double z);

// The point p as one instance: CARTESIAN_POINT('',(x,y,z)). In: p, the point, written as given. Out:
// the number of the instance added — the one to refer to when a point is needed.
inline int step_point(StepFile& file, math::Point3 p);

// The direction v as one instance: DIRECTION('',(x,y,z)). In: v, the direction, written as given — not
// normalized, its length not checked. Out: the number of the instance added.
inline int step_direction(StepFile& file, math::Vec3 v);

// The plane frame as an axis2_placement_3d plus the three instances it refers to, in this order: the
// CARTESIAN_POINT #o of frame.origin, the DIRECTION #n of frame.normal (the STEP axis), the DIRECTION
// #x of frame.x_dir (the STEP reference direction), then AXIS2_PLACEMENT_3D('',#o,#n,#x). In: frame, a
// kernel plane; frame.y_dir is not written — STEP derives it from the axis and the reference direction.
// Out: the number of the AXIS2_PLACEMENT_3D, the last of the four; four instances are added.
inline int step_placement(StepFile& file, const geom::Plane& frame);

// The plane as PLANE('',#a), where #a is the placement of the plane's own frame: five instances in
// total, the placement's four first. In: plane, the plane; its frame is written as in step_placement.
// Out: the number of the PLANE, the last instance added.
inline int step_plane(StepFile& file, const geom::Plane& plane);

// The cylinder as CYLINDRICAL_SURFACE('',#a,r), where #a is the placement of cylinder.frame and r is
// step_real(cylinder.radius): five instances, the placement's four first. The STEP axis is
// cylinder.frame.normal, the kernel's axis direction. In: cylinder, written as given — the radius is
// not checked. Out: the number of the CYLINDRICAL_SURFACE, the last instance added.
inline int step_cylinder(StepFile& file, const geom::Cylinder& cylinder);

// The cone as CONICAL_SURFACE('',#a,r,s), where #a is the placement of cone.frame, r is
// step_real(cone.radius) and s is step_real(cone.half_angle): five instances, the placement's four
// first. Written as given — nothing is checked. Out: the number of the CONICAL_SURFACE, the last
// instance added.
inline int step_cone(StepFile& file, const geom::Cone& cone);

// The line as LINE('',#o,#v), where #o is the CARTESIAN_POINT of line.origin and #v is the
// VECTOR('',#d,1.) whose DIRECTION #d is line.dir, added in that order — four instances. The magnitude
// is written 1. so the STEP parameter equals the kernel's t. In: line, written as given — line.dir is
// not normalized. Out: the number of the LINE, the last instance added.
inline int step_line(StepFile& file, const geom::Line& line);

// The circle as CIRCLE('',#a,r), where #a is the placement of circle.frame and r is
// step_real(circle.radius): five instances, the placement's four first. The plane of the STEP circle is
// circle.frame's, so the STEP parameter is the kernel's angle t. In: circle, written as given — the
// radius is not checked. Out: the number of the CIRCLE, the last instance added.
inline int step_circle(StepFile& file, const geom::Circle& circle);

inline std::string step_triple(double x, double y, double z) {
  return "(" + step_real(x) + "," + step_real(y) + "," + step_real(z) + ")";
}

inline int step_point(StepFile& file, math::Point3 p) {
  return step_add(file, "CARTESIAN_POINT(''," + step_triple(p.x, p.y, p.z) + ")");
}

inline int step_direction(StepFile& file, math::Vec3 v) {
  return step_add(file, "DIRECTION(''," + step_triple(v.x, v.y, v.z) + ")");
}

inline int step_placement(StepFile& file, const geom::Plane& frame) {
  const int o = step_point(file, frame.origin);
  const int n = step_direction(file, frame.normal);
  const int x = step_direction(file, frame.x_dir);
  return step_add(file,
                  "AXIS2_PLACEMENT_3D(''," + step_ref(o) + "," + step_ref(n) + "," + step_ref(x) +
                      ")");
}

inline int step_plane(StepFile& file, const geom::Plane& plane) {
  const int a = step_placement(file, plane);
  return step_add(file, "PLANE(''," + step_ref(a) + ")");
}

inline int step_cylinder(StepFile& file, const geom::Cylinder& cylinder) {
  const int a = step_placement(file, cylinder.frame);
  return step_add(file,
                  "CYLINDRICAL_SURFACE(''," + step_ref(a) + "," + step_real(cylinder.radius) + ")");
}

inline int step_cone(StepFile& file, const geom::Cone& cone) {
  const int a = step_placement(file, cone.frame);
  return step_add(file, "CONICAL_SURFACE(''," + step_ref(a) + "," + step_real(cone.radius) + "," +
                            step_real(cone.half_angle) + ")");
}

inline int step_line(StepFile& file, const geom::Line& line) {
  const int o = step_point(file, line.origin);
  const int d = step_direction(file, line.dir);
  const int v = step_add(file, "VECTOR(''," + step_ref(d) + ",1.)");
  return step_add(file, "LINE(''," + step_ref(o) + "," + step_ref(v) + ")");
}

inline int step_circle(StepFile& file, const geom::Circle& circle) {
  const int a = step_placement(file, circle.frame);
  return step_add(file, "CIRCLE(''," + step_ref(a) + "," + step_real(circle.radius) + ")");
}

} // namespace cad::io
