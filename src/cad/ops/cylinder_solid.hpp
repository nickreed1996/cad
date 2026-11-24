// A solid cylinder built directly with the Euler operators: the wall, the start cap and the end
// cap of the cylinder of a given radius about a given axis, over a given height. `op extrude`
// with a `circle` profile needs this solid (SPEC §4.2.4); the op runner calls it in a later task.
// It is also the shape a drilled hole leaves behind: wall, rim and floor.
//
// make_ring_prism cannot build it. A full circle is a ring of ONE edge, and the prism topology
// needs three (the wall plus the two ends), so the solid is built here from the operators.
//
// The four operator calls and what each leaves (the counts of vertices, edges and faces after
// the call):
//
//   m      = mvfs(b, p0)                              V=1  E=0  F=1
//   bottom = mef(b, m.loop, CoedgeId{}, CoedgeId{})   V=1  E=1  F=2   edge 0, closed at p0
//   seam   = mev(b, m.loop, bottom.n1, p1)            V=2  E=2  F=2   vertex 1, edge 1
//   top    = mef(b, m.loop, seam.c1, seam.c1)         V=2  E=3  F=3   edge 2, closed at p1
//
// Which entity is which. Faces: 0 (m.face) the wall, 1 (bottom.face) the start cap, 2 (top.face)
// the end cap. Edges: 0 (bottom.edge) the start circle, 1 (seam.edge) the seam, 2 (top.edge) the
// end circle. Vertices: 0 is p0, the angle-0 point of the start circle; 1 is p1 = p0 + up.
// The wall keeps face 0 and the caps come after it because face 0 is the one the operators start
// with and keep carving the others out of; the loop face 0 keeps reads start circle, seam up,
// end circle, seam down.
//
// The end circle's frame is flipped (y_dir and normal negated) so the circle runs the other way:
// in the wall's loop the end circle is walked against the start circle, and an edge's parameter
// must increase along the edge. Flipping keeps its angle-0 point at p1.
//
// No face is reversed: every surface already has its normal pointing out of the solid. The
// cylinder's normal points away from its axis, which is out of the solid; the start cap's plane
// is the base plane with its normal negated, and the end cap's is the base plane offset by `up`
// keeping its normal.
//
// Cost: O(1) — a fixed topology of 2 vertices, 3 edges and 3 faces. Thread safety: builds and
// returns a new Body; it reads `base` and touches no shared state.
//
// Reproducibility (D-004): the points, surfaces and curves are exactly those of steps 2, 4 and 5
// of make_cylinder_solid, in that order; nothing in this file calls a transcendental function.
#pragma once

#include <cmath>
#include <cstdint>
#include <utility>

#include "cad/geom/circle.hpp"
#include "cad/geom/cylinder.hpp"
#include "cad/geom/line.hpp"
#include "cad/geom/plane.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/euler.hpp"

namespace cad::ops {

// Why make_cylinder_solid refused its input; checked in this order, the first that applies.
enum class CylinderSolidError : std::uint8_t {
  none,
  bad_tolerance,  // tol is not finite and > 0
  bad_center,     // cu or cv is not finite
  bad_radius,     // radius is not finite and > tol
  bad_height,     // height is not finite and > tol
};

// On success error == none and body is the solid; otherwise body is an empty Body.
struct CylinderSolidBuild {
  CylinderSolidError error = CylinderSolidError::none;
  cad::topo::Body body;
};

// The solid cylinder of `radius` about the axis through `base`'s point (cu, cv), growing from the
// base plane by `height` along base.normal: 2 vertices, 3 edges (two circles and a seam), 3 faces
// (the wall and the two caps).
//
// Inputs: base is the plane the cylinder stands on; (cu, cv) is the centre of the start circle in
// base's coordinates, u along base.x_dir and v along base.y_dir; `radius` and `height` and `tol`
// are lengths in the same units as base.origin. `tol` is the body tolerance and is taken by every
// vertex and edge, so it must be finite and > 0; radius must be finite and > tol, height finite
// and > tol, cu and cv finite. A NaN in any of those five gives its own error, so no NaN reaches
// the geometry. `base` itself is not checked: a non-finite value in it reaches the points, the
// surfaces and the curves.
//
// Returns error == none and the solid in body, or the first error that applies (see
// CylinderSolidError, in its order) and an empty body. The four Euler calls below all succeed for
// input that passes the checks, so none of their failures is reported.
//
// Cost: O(1). Thread safety: builds and returns a new Body; reads base only.
inline CylinderSolidBuild make_cylinder_solid(const cad::geom::Plane& base, double cu, double cv,
                                              double radius, double height, double tol) {
  using cad::geom::Circle;
  using cad::geom::Cylinder;
  using cad::geom::line_through;
  using cad::geom::Plane;
  using cad::geom::point_at;
  using cad::topo::at;
  using cad::topo::CoedgeId;

  if (!(std::isfinite(tol) && tol > 0.0)) {
    return CylinderSolidBuild{CylinderSolidError::bad_tolerance, {}};
  }
  if (!(std::isfinite(cu) && std::isfinite(cv))) {
    return CylinderSolidBuild{CylinderSolidError::bad_center, {}};
  }
  if (!(std::isfinite(radius) && radius > tol)) {
    return CylinderSolidBuild{CylinderSolidError::bad_radius, {}};
  }
  if (!(std::isfinite(height) && height > tol)) {
    return CylinderSolidBuild{CylinderSolidError::bad_height, {}};
  }

  const cad::math::Vec3 up = base.normal * height;
  const cad::math::Point3 c0 = point_at(base, cu, cv);
  const cad::math::Point3 c1 = c0 + up;
  const cad::math::Point3 p0 = point_at(base, cu + radius, cv);
  const cad::math::Point3 p1 = p0 + up;

  // The topology: the four calls of the table at the top of this file. b.tol is set first so that
  // every vertex and edge the operators make takes it.
  cad::topo::Body b;
  b.tol = tol;
  const cad::topo::MvfsResult m = cad::topo::mvfs(b, p0);
  const cad::topo::MefResult bottom = *cad::topo::mef(b, m.loop, CoedgeId{}, CoedgeId{});
  const cad::topo::MevResult seam = *cad::topo::mev(b, m.loop, bottom.n1, p1);
  const cad::topo::MefResult top = *cad::topo::mef(b, m.loop, seam.c1, seam.c1);

  // The three surfaces. Each record is taken with at() right after the add that may reallocate.
  const cad::topo::SurfaceRef wall = add_surface(b, Cylinder{Plane{c0, base.x_dir, base.y_dir,
                                                                   base.normal},
                                                             radius});
  at(b, m.face).surface = wall;
  const cad::topo::SurfaceRef start = add_surface(b, Plane{base.origin, base.x_dir, -base.y_dir,
                                                           -base.normal});
  at(b, bottom.face).surface = start;
  const cad::topo::SurfaceRef end = add_surface(b, Plane{base.origin + up, base.x_dir, base.y_dir,
                                                         base.normal});
  at(b, top.face).surface = end;

  // The three curves, each over the full circle or the whole seam. The end circle's frame is
  // flipped for the reason at the top of this file.
  const cad::topo::CurveRef ring0 =
      add_curve(b, Circle{Plane{c0, base.x_dir, base.y_dir, base.normal}, radius});
  at(b, bottom.edge).curve = ring0;
  at(b, bottom.edge).t0 = 0.0;
  at(b, bottom.edge).t1 = cad::geom::kTwoPi;
  const cad::geom::Line rail_line = *line_through(p0, p1, 0.0);
  const cad::topo::CurveRef rail = add_curve(b, rail_line);
  at(b, seam.edge).curve = rail;
  at(b, seam.edge).t0 = 0.0;
  at(b, seam.edge).t1 = height;
  const cad::topo::CurveRef ring1 =
      add_curve(b, Circle{Plane{c1, base.x_dir, -base.y_dir, -base.normal}, radius});
  at(b, top.edge).curve = ring1;
  at(b, top.edge).t0 = 0.0;
  at(b, top.edge).t1 = cad::geom::kTwoPi;

  CylinderSolidBuild out;
  out.body = std::move(b);
  return out;
}

}  // namespace cad::ops
