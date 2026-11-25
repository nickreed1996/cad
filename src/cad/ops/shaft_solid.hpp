// A stepped shaft built directly with the Euler operators: cylinders of different radii stacked
// along one axis, with a flat shoulder between each two. `op revolve` builds this solid (D-021);
// the op runner calls it in a later task.
//
//   make_shaft_solid(Plane{}, 0, 0, {{10, 20}, {6, 30}}, 1e-6)
//   // radius 10 from z = 0 to 20, then radius 6 from z = 20 to 50: 5 faces —
//   // wall 0, start, the shoulder at z = 20, wall 1, end
//
// The calls, per step of radius r and length h, starting below the loop at the level z (0 at the
// base plane) and on the wall `wall` whose running seam coedge is `walk`:
//
//   m      = mvfs(b, rim(r0, 0))                 the one vertex, the one face and its loop
//   bottom = mef(b, m.loop, CoedgeId{}, CoedgeId{})
//                                              edge 0, CLOSED at that vertex: the start circle;
//                                              the new face is the start, m.face the wall
//   per step:
//   seam   = mev(b, wall_loop, walk, rim(r, z + h))
//                                              the step's wall edge, a line up from rim(r, z)
//   top    = mef(b, wall_loop, seam.c1, seam.c1)
//                                              a new face above, closed by the top circle; top.loop
//                                              is its loop
//   for a further step of radius rn:
//   rad    = mev(b, top.loop, top.n2, rim(rn, z))
//                                              a radial edge across the shoulder annulus
//   ring   = mef(b, top.loop, rad.c1, rad.c1)   the shoulder circle; ring.face is the next wall
//   kemr(b, down ? rad.c2 : rad.c1)             splits the shoulder face's loop in two loops
//
// Which face is which: 0 the wall of step 0, 1 the start, then for each further step i its
// shoulder (face 2 i) and its wall (face 2 i + 1), and the end last (face 2 n). No face is
// reversed: every surface already has its normal pointing out of the solid.
//
// Why the radial edge: the shoulder is an annulus, and mef splits a loop between two coedges of
// one loop — it needs a connected loop to split, which a lone-vertex loop is not. So the annulus
// is first closed with the radial edge, split by mef into the circle and the rest, and kemr then
// removes that edge again, leaving the annulus two loops and no seam, the form a hole's opening
// has. The radial edge needs no curve: kemr leaves the edge and its two coedges in the body as
// dead records (alive == false), one edge and two coedges per shoulder; no curve is set on them.
//
// Why kemr takes a different coedge each way: it decides which circle stays in the shoulder's
// FIRST loop, and a face's first loop is its outer one — the larger circle. Stepping down that is
// the old circle, stepping up the new one. Why the shoulder's plane flips: it faces the thinner
// side, away from the material.
//
// The top circles and the shoulder circles have flipped frames (y_dir and normal negated): as in
// cylinder_solid, each is walked against its wall's start circle. Flipping leaves a circle's
// angle-0 point at the rim point its step's seam ends at.
//
// Cost: O(steps). Thread safety: builds and returns a new Body; reads base and steps only.
//
// Reproducibility (D-004): the points, surfaces and curves are made from base's own vectors with
// point_at and line_through, as in cylinder_solid; the only standard functions this file calls
// are std::isfinite and std::fabs.
#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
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

// One step of a shaft: its radius and its length along the axis, in mm.
struct ShaftStep {
  double radius = 0.0;
  double length = 0.0;
};

// Why make_shaft_solid refused its input; checked in this order, the first that applies.
enum class ShaftSolidError : std::uint8_t {
  none,
  bad_tolerance,  // tol is not finite and > 0
  bad_center,     // cu or cv is not finite
  no_steps,       // steps is empty
  bad_radius,     // a step's radius is not finite and > tol            (step = its index)
  bad_length,     // a step's length is not finite and > tol            (step = its index)
  same_radius,    // a step's radius is within tol of the step before's (step = its index)
};

// On success error == none, step == 0 and body is the solid; otherwise body is empty and step is
// the index of the step the error names (0 for the first three errors).
struct ShaftSolidBuild {
  ShaftSolidError error = ShaftSolidError::none;
  std::uint32_t step = 0;
  cad::topo::Body body;
};

// The solid shaft whose steps are `steps`, growing from the base plane along base.normal, step 0
// first: 2 n + 1 faces (the n walls, the start, the end and the n - 1 shoulders), the wall of
// step i the cylinder of radius steps[i].radius over that step's length.
//
// Inputs: base is the plane the shaft starts in; (cu, cv) is its axis in base's coordinates, u
// along base.x_dir and v along base.y_dir; the radii, lengths and `tol` are lengths in the same
// units as base.origin. `tol` is the body tolerance and is taken by every vertex and edge, so it
// must be finite and > 0; every step's radius and length must be finite and > tol; neighbouring
// radii must differ by more than tol; cu and cv must be finite. A NaN in any of those gives its
// own error, so no NaN reaches the geometry. `base` itself is not checked: a non-finite value in
// it reaches the points, the surfaces and the curves.
//
// Returns error == none and the solid in body, or the first error that applies (see
// ShaftSolidError, in its order) with the step that caused it, and an empty body. The Euler calls
// below all succeed for input that passes the checks, so none of their failures is reported.
//
// Cost: O(steps). Thread safety: builds and returns a new Body; reads base and steps only.
inline ShaftSolidBuild make_shaft_solid(const cad::geom::Plane& base, double cu, double cv,
                                       std::span<const ShaftStep> steps, double tol) {
  using cad::geom::Circle;
  using cad::geom::Cylinder;
  using cad::geom::line_through;
  using cad::geom::Plane;
  using cad::geom::point_at;
  using cad::topo::at;
  using cad::topo::CoedgeId;

  if (!(std::isfinite(tol) && tol > 0.0)) {
    return ShaftSolidBuild{ShaftSolidError::bad_tolerance, 0, {}};
  }
  if (!(std::isfinite(cu) && std::isfinite(cv))) {
    return ShaftSolidBuild{ShaftSolidError::bad_center, 0, {}};
  }
  if (steps.empty()) {
    return ShaftSolidBuild{ShaftSolidError::no_steps, 0, {}};
  }
  const std::uint32_t n = static_cast<std::uint32_t>(steps.size());
  for (std::uint32_t i = 0; i != n; ++i) {
    if (!(std::isfinite(steps[i].radius) && steps[i].radius > tol)) {
      return ShaftSolidBuild{ShaftSolidError::bad_radius, i, {}};
    }
    if (!(std::isfinite(steps[i].length) && steps[i].length > tol)) {
      return ShaftSolidBuild{ShaftSolidError::bad_length, i, {}};
    }
    if (i != 0 && !(std::fabs(steps[i].radius - steps[i - 1].radius) > tol)) {
      return ShaftSolidBuild{ShaftSolidError::same_radius, i, {}};
    }
  }

  cad::topo::Body b;
  b.tol = tol;

  // Geometry at the level z along the axis, 0 at the base plane. The two level planes and the two
  // circle frames are the flipped and unflipped forms of the same thing; which one a face gets
  // depends on which side of it the material is.
  const auto rim = [&](double r, double z) {
    return point_at(base, cu + r, cv) + base.normal * z;
  };
  const auto axis_at = [&](double z) { return point_at(base, cu, cv) + base.normal * z; };
  const auto level_up = [&](double z) {
    return Plane{base.origin + base.normal * z, base.x_dir, base.y_dir, base.normal};
  };
  const auto level_down = [&](double z) {
    return Plane{base.origin + base.normal * z, base.x_dir, -base.y_dir, -base.normal};
  };
  const auto circle_up = [&](double r, double z) {
    return Circle{Plane{axis_at(z), base.x_dir, base.y_dir, base.normal}, r};
  };
  const auto circle_down = [&](double r, double z) {
    return Circle{Plane{axis_at(z), base.x_dir, -base.y_dir, -base.normal}, r};
  };
  // A circle edge of the body, over the whole circle.
  const auto add_circle_edge = [&](auto edge, const Circle& c) {
    const cad::topo::CurveRef curve = add_curve(b, c);
    at(b, edge).curve = curve;
    at(b, edge).t0 = 0.0;
    at(b, edge).t1 = cad::geom::kTwoPi;
  };

  // The start: the one vertex at the angle-0 point of the first circle, and the closed edge that
  // is the start circle. The face the operators start with is the wall of step 0.
  const cad::topo::MvfsResult m = cad::topo::mvfs(b, rim(steps[0].radius, 0.0));
  const cad::topo::MefResult bottom = *cad::topo::mef(b, m.loop, CoedgeId{}, CoedgeId{});
  const cad::topo::SurfaceRef start = add_surface(b, level_down(0.0));
  at(b, bottom.face).surface = start;
  add_circle_edge(bottom.edge, circle_up(steps[0].radius, 0.0));

  auto wall = m.face;
  auto wall_loop = m.loop;
  auto walk = bottom.n1;
  double z = 0.0;

  for (std::uint32_t i = 0; i != n; ++i) {
    const double r = steps[i].radius;
    const double ztop = z + steps[i].length;

    // The wall of this step: its seam up to the new level, then the circle closing the face above.
    const cad::topo::MevResult seam = *cad::topo::mev(b, wall_loop, walk, rim(r, ztop));
    const cad::geom::Line rail = *line_through(rim(r, z), rim(r, ztop), 0.0);
    const cad::topo::CurveRef rail_curve = add_curve(b, rail);
    at(b, seam.edge).curve = rail_curve;
    at(b, seam.edge).t0 = 0.0;
    at(b, seam.edge).t1 = steps[i].length;
    const cad::topo::MefResult top = *cad::topo::mef(b, wall_loop, seam.c1, seam.c1);
    add_circle_edge(top.edge, circle_down(r, ztop));
    const cad::topo::SurfaceRef wall_surf =
        add_surface(b, Cylinder{Plane{axis_at(z), base.x_dir, base.y_dir, base.normal}, r});
    at(b, wall).surface = wall_surf;
    z = ztop;

    if (i + 1 == n) {
      const cad::topo::SurfaceRef end = add_surface(b, level_up(z));
      at(b, top.face).surface = end;
      break;
    }

    // The shoulder to the next step: the annulus closed by a radial edge, split by mef, the edge
    // then removed by kemr, which takes the coedge that keeps the larger circle in the shoulder's
    // first loop.
    const double rn = steps[i + 1].radius;
    const cad::topo::MevResult rad = *cad::topo::mev(b, top.loop, top.n2, rim(rn, z));
    const cad::topo::MefResult ring = *cad::topo::mef(b, top.loop, rad.c1, rad.c1);
    add_circle_edge(ring.edge, circle_down(rn, z));
    const bool down = rn < r;
    (void)cad::topo::kemr(b, down ? rad.c2 : rad.c1);
    const cad::topo::SurfaceRef shoulder = add_surface(b, down ? level_up(z) : level_down(z));
    at(b, top.face).surface = shoulder;
    wall = ring.face;
    wall_loop = ring.loop;
    walk = ring.n2;
  }

  ShaftSolidBuild out;
  out.body = std::move(b);
  return out;
}

}  // namespace cad::ops
