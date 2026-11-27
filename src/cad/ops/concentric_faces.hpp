// concentric_faces.hpp — the test behind `mate concentric(a.face, b.face)`: do the axes of two
// placed round faces coincide (D-034)?
//
// What it answers. A mate states what must be true of the positions the assembly file already gives
// its instances (docs/decisions/D-034); this is the test for a concentric mate. Each side is one
// face of one body under one transform — the instance's placement — and the question is whether the
// two faces' axes are the same line. Example: a plate with a hole about the line x = 50, y = 30, and
// a shaft about its own Z axis. The shaft placed at (50, 30, 25) is concentric with gap 0; placed at
// (50.5, 30, 0) it is apart with gap 0.5 mm.
//
// The placed axis of a face. The face must lie on a cylinder or a cone, whose axis is the line
// through frame.origin along frame.normal (cad/geom/cylinder.hpp, cad/geom/cone.hpp). The transform
// takes both into place: the axis of the placed face is the line through apply(tr, frame.origin)
// along the unit vector normalized(apply(tr, frame.normal), 0.0).
//
// Which points are tested, and why. The centres of the face's own circle edges — the face's loops
// walked along their coedges, in that order, with a centre repeated for every edge that has one —
// are where the face really sits on its axis: the two ends of a bore, of a shaft's step, of a
// chamfer's cone. Every centre of one face is measured against the other face's axis and the largest
// of those distances is the gap, so the misfit is measured over the length the faces actually have:
// a tilt that moves the far end of a 12 mm bore by 0.12 mm is a 0.12 mm gap. That is why the
// tolerance is a length and no angle tolerance is needed (AGENTS.md rule 4: tol is the caller's and
// is only used on lengths). Both directions are tested because one face can be much longer than the
// other: a long shaft tilted in a short hole is off by what the shaft's far end moves. A face with no
// circle edge in range has nothing else to go on, so its one centre is its frame origin.
//
// What counts as concentric. Only the axes, never their sense: axes pointing opposite ways are
// concentric, so a part flipped over still fits. A cone counts — a chamfered hole mouth or a
// countersink has an axis like any bore.
//
// What is refused rather than answered. A tol that is not finite and > 0; a face that is not in
// range of its body or is not alive; a face that does not lie on a cylinder or a cone in range; a
// transform that maps the axis direction to a zero-length or non-finite vector, or that puts a
// centre or an axis origin somewhere a distance from it is not finite (a placement that flattens the
// axis, or one with a NaN in it). Nothing here requires the transforms to be rigid — a rotation and
// a translation is what a placement holds, and a scale is answered like any other linear map as long
// as the axis survives it.
//
// Cost: O(edges of the two faces) — each face's loop and coedge chains are walked once, no geometry
// is built and nothing allocates but the centre list.
//
// Thread safety: reads only. Concurrent calls on the same const bodies are safe.
//
// Only <cmath>, <cstdint>, <optional>, <vector>, cad/geom/plane.hpp, cad/math/point3.hpp,
// cad/math/transform.hpp, cad/math/vec3.hpp, cad/topo/body.hpp and cad/topo/geometry.hpp.
#pragma once

#include <cmath>
#include <cstdint>
#include <optional>
#include <vector>

#include "cad/geom/plane.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/transform.hpp"
#include "cad/math/vec3.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/geometry.hpp"

namespace cad::ops {

// Why a mate did not hold, or why it could not be judged. `none`, `apart` and `same_way` are answers
// about the geometry; the rest say the call could not be judged and carry no gap. `same_way` is only
// ever given by the coincident test.
enum class FaceMateError : std::uint8_t {
  none = 0,          // the mate holds: gap <= tol
  bad_tol = 1,       // tol is not finite, or not > 0
  bad_face = 2,      // a face is not in range of its body or is not alive
  wrong_surface = 3, // a face does not lie on a cylinder or a cone in range
  bad_transform = 4, // a transform flattens the axis or gives a distance that is not finite
  apart = 5,         // the mate does not hold: gap > tol
  same_way = 6,      // coincident only: the two plane faces look the same way, not at each other
};

// The result of a mate test. `gap` is in mm and is set for `none` and `apart`, 0.0 otherwise; it is
// reported on success too, so a message can say how close a passing mate is.
struct FaceMate {
  FaceMateError error = FaceMateError::none;
  double gap = 0.0;  // mm; how far off the mate is
};

namespace detail {

// The axis of one face as placed by one transform, plus the points that say where the face sits on
// it. `error` is `none` when origin, dir and centres are all filled in; dir is a unit vector then.
struct PlacedAxis {
  FaceMateError error = FaceMateError::none;
  cad::math::Point3 origin{0.0, 0.0, 0.0};
  cad::math::Vec3 dir{0.0, 0.0, 0.0};         // unit
  std::vector<cad::math::Point3> centres;     // mm, at least one when error is none
};

// The axis of face `f` of body `b` after the transform `tr`, in mm. Checks in order: `bad_face`
// unless f is in range and alive; the face's surface must be a cylinder or a cone in range, else
// `wrong_surface`; dir = normalized(apply(tr, frame.normal), 0.0) or `bad_transform` — a NaN or an
// infinity in the transform, or a linear part that maps the normal to zero, all fail there; then
// origin = apply(tr, frame.origin) and the centres, which are the placed centre of every edge whose
// curve is a circle in range, walked through the face's loops (first_loop along next, a loop with no
// valid first coedge skipped) and each loop's coedges (first along next until back at first). A face
// with no such edge gets its frame origin as its one centre. Loop and coedge chains are also walked
// no further than the body has records for, so a malformed chain of links that never returns to its
// start cannot spin forever. Reads only; the centres are returned in walk order and the same centre
// may appear more than once.
inline PlacedAxis placed_axis(const cad::topo::Body& b, cad::topo::FaceId f,
                              const cad::math::Transform& tr) {
  namespace t = cad::topo;
  namespace m = cad::math;
  PlacedAxis out;
  if (!t::in_range(b, f) || !t::at(b, f).alive) {
    out.error = FaceMateError::bad_face;
    return out;
  }
  const t::SurfaceRef ref = t::at(b, f).surface;
  const cad::geom::Plane* found = nullptr;
  if (ref.kind == t::SurfaceKind::cylinder && t::in_range(b, ref)) {
    found = &b.cylinders[ref.index].frame;
  } else if (ref.kind == t::SurfaceKind::cone && t::in_range(b, ref)) {
    found = &b.cones[ref.index].frame;
  } else {
    out.error = FaceMateError::wrong_surface;
    return out;
  }
  const std::optional<m::Vec3> unit = m::normalized(m::apply(tr, found->normal), 0.0);
  if (!unit) {
    out.error = FaceMateError::bad_transform;
    return out;
  }
  out.dir = *unit;
  out.origin = m::apply(tr, found->origin);

  const t::Face& face = t::at(b, f);
  std::uint32_t loop_steps = static_cast<std::uint32_t>(b.loops.size());
  for (t::LoopId lid = face.first_loop; t::in_range(b, lid) && loop_steps > 0;
       lid = t::at(b, lid).next, --loop_steps) {
    const t::Loop& loop = t::at(b, lid);
    if (!loop.first.valid()) continue;
    const t::CoedgeId first_co = loop.first;
    std::uint32_t coedge_steps = static_cast<std::uint32_t>(b.coedges.size());
    t::CoedgeId cid = first_co;
    while (t::in_range(b, cid) && coedge_steps > 0) {
      const t::Coedge& co = t::at(b, cid);
      if (t::in_range(b, co.edge)) {
        const t::CurveRef curve = t::at(b, co.edge).curve;
        if (curve.kind == t::CurveKind::circle && t::in_range(b, curve)) {
          out.centres.push_back(m::apply(tr, b.circles[curve.index].frame.origin));
        }
      }
      cid = co.next;
      --coedge_steps;
      if (cid == first_co) break;
    }
  }
  if (out.centres.empty()) out.centres.push_back(out.origin);
  return out;
}

}  // namespace detail

// Tests a concentric mate between face `fa` of body `a` placed by `ta` and face `fb` of body `b`
// placed by `tb`, all in mm, accepting it when the gap is at most `tol`.
//
// The gap is the largest of the distances from every centre of one face to the other face's axis —
// both directions, because one face can be much longer than the other — where the distance of a
// point p from the axis (o, d) is length(cross(p - o, d)) and d is a unit vector.
//
// The order of the checks is fixed: `bad_tol` unless tol is finite and > 0; then side A's placed
// axis, then side B's (side A is judged completely before side B is looked at), each error returned
// as it stands with gap 0.0; then the distances, in the order A's centres against B's axis and then
// B's centres against A's axis, starting from gap 0.0 — a distance that is not finite is
// `bad_transform`, checked with std::isfinite rather than std::fmax, which drops a NaN. A gap equal
// to tol passes: `apart` only when gap > tol. Reads only; pure.
inline FaceMate faces_concentric(const cad::topo::Body& a, cad::topo::FaceId fa,
                                 const cad::math::Transform& ta, const cad::topo::Body& b,
                                 cad::topo::FaceId fb, const cad::math::Transform& tb,
                                 double tol) {
  namespace m = cad::math;
  if (!std::isfinite(tol) || !(tol > 0.0)) return {FaceMateError::bad_tol, 0.0};
  const detail::PlacedAxis axis_a = detail::placed_axis(a, fa, ta);
  if (axis_a.error != FaceMateError::none) return {axis_a.error, 0.0};
  const detail::PlacedAxis axis_b = detail::placed_axis(b, fb, tb);
  if (axis_b.error != FaceMateError::none) return {axis_b.error, 0.0};

  double gap = 0.0;
  for (const m::Point3& p : axis_a.centres) {
    const double g = m::length(m::cross(p - axis_b.origin, axis_b.dir));
    if (!std::isfinite(g)) return {FaceMateError::bad_transform, 0.0};
    if (g > gap) gap = g;
  }
  for (const m::Point3& p : axis_b.centres) {
    const double g = m::length(m::cross(p - axis_a.origin, axis_a.dir));
    if (!std::isfinite(g)) return {FaceMateError::bad_transform, 0.0};
    if (g > gap) gap = g;
  }
  if (gap > tol) return {FaceMateError::apart, gap};
  return {FaceMateError::none, gap};
}

}  // namespace cad::ops
