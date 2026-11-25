// countersink.hpp — add_countersink: the mouth of a round hole widened by a cone (T-303, D-026).
//
// What a countersink is. A drilled hole is a cylinder wall with a floor; a countersunk hole has its
// mouth widened by a cone, so a flat-head screw sits flush with the face. The hole already exists —
// `add_recess` with a circle ring made a cylinder wall (one face, one seam edge from its top vertex
// to its bottom vertex) and a floor — and this turns the part of that wall above one circle into a
// cone:
//
//     before                     after
//     top circle  (radius r)     top circle  (radius R, moved out)
//     | wall: cylinder      |    \ wall: cone             /
//     |                     |     mid circle (radius r)       <- new edge, new vertex M on the seam
//     |                     |    | bore: cylinder (new)  |
//     bottom circle, floor       bottom circle, floor
//
// A 90 degree countersink (half_angle = pi/4) in a hole of radius 2.75 out to radius 5.2 gives a cone
// (5.2 - 2.75) / tan(pi/4) = 2.45 high.
//
// The two topology steps, and why no new operator is needed: semv puts the new vertex M on the seam
// edge, and mef joins that vertex to itself around the wall, splitting the wall face into the cone
// (the old face) and the bore (the new one). The other way round — a cone recess first, then the hole
// into its floor — cannot work: the cone's narrow end has the hole's radius, so no floor is left.
//
// The cone is reversed like the cylinder it replaces: a cone's own normal points away from the axis,
// and the material is outside the hole. Its frame is the cylinder's, at the narrow end.
//
// What is not checked: that the wider opening still fits in the face it opens in. The caller tests
// that before the hole is cut (D-026 item 4).
//
// Cost: O(1) apart from the appends. Thread safety: changes b, so one caller at a time. Tolerances:
// only the caller's tol — no hidden epsilon. Reproducibility: the height comes from std::tan, which
// is the platform's, so it agrees only within a tolerance (D-004).
//
// Only <cmath>, <cstdint>, <numbers>, <optional>, cad/geom/circle.hpp, cone.hpp, cylinder.hpp,
// line.hpp, plane.hpp, cad/math/point3.hpp, vec3.hpp, cad/ops/recess_topology.hpp,
// cad/topo/body.hpp, cad/topo/euler.hpp, cad/topo/geometry.hpp.
#pragma once

#include <cmath>
#include <cstdint>
#include <numbers>
#include <optional>

#include "cad/geom/circle.hpp"
#include "cad/geom/cone.hpp"
#include "cad/geom/cylinder.hpp"
#include "cad/geom/line.hpp"
#include "cad/geom/plane.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/ops/recess_topology.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/euler.hpp"
#include "cad/topo/geometry.hpp"

namespace cad::ops {

// Why add_countersink refused. none on success.
enum class CountersinkError : std::uint8_t { none, bad_hole, bad_radius, bad_angle, too_deep };

// What add_countersink made. Meaningful only when error is none; every other field is then default
// when it refused.
struct CountersinkBuild {
  CountersinkError error = CountersinkError::none;
  cad::topo::FaceId cone;      // the countersink's wall — the hole's old wall face
  cad::topo::FaceId bore;      // what is left of the hole's wall — a new face
  cad::topo::EdgeId edge;      // the circle where the two meet
  cad::topo::VertexId vertex;  // that circle's vertex, on the seam
  double height = 0.0;         // how far below the face the cone ends, mm
};

// Turn the mouth of the round hole `hole` into a countersink of `radius` at the face, cutting `b` in
// place. `radius` is the countersink's radius at the face, in mm; `half_angle` the angle in radians
// between the hole's axis and the cone's side (45 degrees for a 90 degree countersink); `tol` the
// caller's length tolerance in mm — a cone less than tol wider or higher than the hole, or one ending
// within tol of the floor, is refused, as its wall would be thinner than the body's own tolerance.
// `hole` must be a round hole: one entry in each vector of its RecessTopology, its wall a cylinder
// and reversed. Returns the cone, the bore, the circle edge between them, that edge's vertex on the
// seam, and the height; error names the first check that failed, and b is unchanged when it refused.
// Not checked here: that the wider opening fits in the face the hole opens in (D-026 item 4).
// Precondition: b has no topological defect. Not noexcept: the body's vectors may allocate.
inline CountersinkBuild add_countersink(cad::topo::Body& b, const RecessTopology& hole,
                                        double radius, double half_angle, double tol) {
  const auto refused = [](CountersinkError e) noexcept {
    CountersinkBuild out;
    out.error = e;
    return out;
  };

  if (hole.walls.size() != 1 || hole.top.size() != 1 || hole.bottom.size() != 1 ||
      hole.top_edges.size() != 1 || hole.bottom_edges.size() != 1 || hole.verticals.size() != 1)
    return refused(CountersinkError::bad_hole);
  const cad::topo::FaceId wall = hole.walls[0];
  if (!cad::topo::in_range(b, wall) || !cad::topo::at(b, wall).alive)
    return refused(CountersinkError::bad_hole);
  const cad::topo::SurfaceRef wall_surface = cad::topo::at(b, wall).surface;
  if (wall_surface.kind != cad::topo::SurfaceKind::cylinder || !cad::topo::in_range(b, wall_surface) ||
      !cad::topo::at(b, wall).reversed)
    return refused(CountersinkError::bad_hole);
  const cad::geom::Cylinder cy = b.cylinders[wall_surface.index];
  if (!std::isfinite(radius) || !(radius - cy.radius > tol))
    return refused(CountersinkError::bad_radius);
  if (!(half_angle > 0.0) || !(half_angle < std::numbers::pi / 2))
    return refused(CountersinkError::bad_angle);
  const double h = (radius - cy.radius) / std::tan(half_angle);
  if (!(h > tol))
    return refused(CountersinkError::bad_angle);
  const cad::math::Point3 q = cad::topo::at(b, hole.top[0]).point;
  const cad::math::Point3 hb = cad::topo::at(b, hole.bottom[0]).point;
  if (!(cad::math::length(hb - q) - h > tol))
    return refused(CountersinkError::too_deep);

  // The points. P is the hole's centre in the face's plane, its normal the face's outward normal.
  const cad::geom::Plane P = cy.frame;
  const cad::math::Vec3 radial = (q - P.origin) * (1.0 / cy.radius);
  const cad::math::Point3 mp = q + P.normal * (-h);
  const cad::math::Point3 qn = P.origin + radial * radius;
  const cad::math::Point3 cm = P.origin + P.normal * (-h);

  // The topology. Both seam coedges lie in the wall's one loop, so the new edge runs from M to M: the
  // old face keeps the top circle and the upper seam, the new face the lower seam and the bottom
  // circle. a ends at M along the seam, z ends at M along the new edge.
  const cad::topo::EdgeId seam = hole.verticals[0];
  const cad::topo::SemvResult sv = *cad::topo::semv(b, seam, mp);
  const cad::topo::CoedgeId c1 = cad::topo::at(b, seam).coedge;
  const cad::topo::CoedgeId c2 = cad::topo::at(b, c1).partner;
  const cad::topo::CoedgeId a = cad::topo::at(b, c1).reversed ? c2 : c1;
  const cad::topo::CoedgeId z = cad::topo::at(b, sv.n1).reversed ? sv.n1 : sv.n2;
  const cad::topo::MefResult mf = *cad::topo::mef(b, cad::topo::at(b, a).loop, a, z);

  // The geometry. Every record is read through `at` again after each append.
  const cad::topo::SurfaceRef cone_ref = cad::topo::add_surface(
      b, cad::geom::Cone{cad::geom::Plane{cm, P.x_dir, P.y_dir, P.normal}, cy.radius, half_angle});
  cad::topo::at(b, wall).surface = cone_ref;
  cad::topo::at(b, hole.top[0]).point = qn;
  const std::uint32_t top_circle = cad::topo::at(b, hole.top_edges[0]).curve.index;
  b.circles[top_circle].radius = radius;

  const cad::topo::Edge bottom_edge = cad::topo::at(b, hole.bottom_edges[0]);
  const cad::geom::Circle bottom_circle = b.circles[bottom_edge.curve.index];
  const double bottom_t0 = bottom_edge.t0;
  const double bottom_t1 = bottom_edge.t1;
  const cad::topo::CurveRef mid_curve =
      cad::topo::add_curve(b, cad::geom::Circle{cad::geom::Plane{cm, bottom_circle.frame.x_dir,
                                                                 bottom_circle.frame.y_dir,
                                                                 bottom_circle.frame.normal},
                                                bottom_circle.radius});
  cad::topo::Edge& new_edge = cad::topo::at(b, mf.edge);
  new_edge.curve = mid_curve;
  new_edge.t0 = bottom_t0;
  new_edge.t1 = bottom_t1;

  // The two seam edges, after the top vertex moved.
  const auto reline = [&b](cad::topo::EdgeId e) {
    const cad::math::Point3 p0 = cad::topo::at(b, cad::topo::at(b, e).v0).point;
    const cad::math::Point3 p1 = cad::topo::at(b, cad::topo::at(b, e).v1).point;
    const cad::geom::Line rail = *cad::geom::line_through(p0, p1, 0.0);
    const double len = cad::math::length(p1 - p0);
    const cad::topo::CurveRef cr = cad::topo::add_curve(b, rail);
    cad::topo::Edge& rec = cad::topo::at(b, e);
    rec.curve = cr;
    rec.t0 = 0.0;
    rec.t1 = len;
  };
  reline(seam);
  reline(sv.edge);

  CountersinkBuild out;
  out.cone = wall;
  out.bore = mf.face;
  out.edge = mf.edge;
  out.vertex = sv.vertex;
  out.height = h;
  return out;
}

}  // namespace cad::ops
