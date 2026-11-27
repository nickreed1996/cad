// coincident_faces.hpp — the test behind `mate coincident(a.face, b.face)`: do two placed plane
// faces lie in one plane and look at each other (D-034)?
//
// What it answers. A mate states what must be true of the positions the assembly file already gives
// its instances (docs/decisions/D-034); this is the test for a coincident mate. Each side is one
// plane face of one body under one transform — the instance's placement — and the question is
// whether the two faces are in one plane, face to face, the way one part rests on another. Example:
// a plate 100 x 60 x 20 and a second one placed at (0, 0, 20). The first's stock.top and the
// second's stock.bottom are coincident with gap 0; the second placed at (0, 0, 20.3) leaves the same
// two faces apart with gap 0.3 mm; two tops level with each other are in one plane but look the same
// way, which is same_way, not coincident.
//
// The placed plane of a face. The face must lie on a plane (cad/geom/plane.hpp), whose outward
// normal is the plane normal negated when the face is `reversed`. The transform takes both into
// place: the placed plane is the point apply(tr, pl.origin) with the unit normal
// normalized(apply(tr, outward), 0.0).
//
// Which points are tested, and why. The points where the face really is: the placed endpoints of
// every edge it walks (its corners) and, for an edge whose curve is a circle in range, four points
// of that circle — centre plus or minus the radius along each frame direction. Four of a circle
// rather than its centre alone because a disc's only vertex can lie on the very line it is tilted
// about, so the rim has to be looked at. Every point of one face is measured against the other
// face's plane and the largest of those distances is the gap, so a tilt is measured as what it lifts
// the far corner: 0.6 mm at the far edge of a 60 mm face is a 0.6 mm gap. That is why the tolerance
// is a length and no angle tolerance is needed (AGENTS.md rule 4: tol is the caller's and is only
// used on lengths). Both directions are tested because one face can be much larger than the other:
// a small block tilted on a large plate is off by what the plate's far corner is from the block's
// plane. A face with no edge at all has nothing else to go on, so its one point is its plane origin.
//
// What counts as coincident. Being in one plane is half the test; the two outward normals must also
// point away from each other, dot(normal of A, normal of B) < 0, the way two faces that touch do.
// `apart` is answered before `same_way`: two faces square to each other are simply not in one plane,
// while `same_way` is for faces that are in one plane but look the same way (two tops level with
// each other). That is a different statement about the design (flush), so it is not passed off as
// coincident; a `flush` kind can be added later.
//
// What is not tested. Whether the faces overlap. Two coplanar faces side by side are in one plane,
// and whether they touch is not what this mate says.
//
// What is refused rather than answered. A tol that is not finite and > 0; a face that is not in
// range of its body or is not alive; a face that does not lie on a plane in range; a transform that
// maps the outward normal to a zero-length, infinite or NaN vector, so that it has no unit normal; a
// transform that puts a tested point or a plane origin where the distance of a tested point from the
// other face's plane is not finite (a placement that flattens the normal, or one with a NaN in it).
// Nothing here requires the transforms to be rigid — a rotation and a translation is what a
// placement holds, and a scale is answered like any other linear map as long as the normal survives
// it.
//
// Cost: O(edges of the two faces) — each face's loop and coedge chains are walked once, no geometry
// is built and nothing allocates but the point list.
//
// Thread safety: reads only. Concurrent calls on the same const bodies are safe.
//
// Only <cmath>, <cstdint>, <optional>, <vector>, cad/geom/circle.hpp, cad/geom/plane.hpp,
// cad/math/point3.hpp, cad/math/transform.hpp, cad/math/vec3.hpp, cad/ops/concentric_faces.hpp,
// cad/topo/body.hpp and cad/topo/geometry.hpp.
#pragma once

#include <cmath>
#include <cstdint>
#include <optional>
#include <vector>

#include "cad/geom/circle.hpp"
#include "cad/geom/plane.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/transform.hpp"
#include "cad/math/vec3.hpp"
#include "cad/ops/concentric_faces.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/geometry.hpp"

namespace cad::ops {
namespace detail {

// The plane of one face as placed by one transform, plus the points that say where the face really
// is. `error` is `none` when origin, normal and points are all filled in; normal is a unit vector
// then.
struct PlacedPlane {
  FaceMateError error = FaceMateError::none;
  cad::math::Point3 origin{0.0, 0.0, 0.0};
  cad::math::Vec3 normal{0.0, 0.0, 0.0};        // unit, outward
  std::vector<cad::math::Point3> points;        // mm, at least one when error is none
};

// The plane of face `f` of body `b` after the transform `tr`, in mm. Checks in order: `bad_face`
// unless f is in range and alive; the face's surface must be a plane in range, else
// `wrong_surface`; normal = normalized(apply(tr, outward), 0.0) or `bad_transform`, where outward is
// the plane negated when the face is reversed — a NaN or an infinity in the transform, or a linear
// part that maps the normal to zero, all fail there; then origin = apply(tr, pl.origin) and the
// points, which are the placed v0 and v1 of every edge, plus the four rim points
// o + x_dir*r, o - x_dir*r, o + y_dir*r, o - y_dir*r of every edge whose curve is a circle in
// range, walked through the face's loops (first_loop along next, a loop with no valid first coedge
// skipped) and each loop's coedges (first along next until back at first). A face with no point at
// all gets its plane origin as its one point. Loop and coedge chains are also walked no further
// than the body has records for, so a malformed chain of links that never returns to its start
// cannot spin forever. Reads only; the points are returned in walk order and the same point may
// appear more than once.
inline PlacedPlane placed_plane(const cad::topo::Body& b, cad::topo::FaceId f,
                                const cad::math::Transform& tr) {
  namespace t = cad::topo;
  namespace m = cad::math;
  PlacedPlane out;
  if (!t::in_range(b, f) || !t::at(b, f).alive) {
    out.error = FaceMateError::bad_face;
    return out;
  }
  const t::Face& face = t::at(b, f);
  const t::SurfaceRef ref = face.surface;
  if (ref.kind != t::SurfaceKind::plane || !t::in_range(b, ref)) {
    out.error = FaceMateError::wrong_surface;
    return out;
  }
  const cad::geom::Plane& pl = b.planes[ref.index];
  const m::Vec3 outward = face.reversed ? -pl.normal : pl.normal;
  const std::optional<m::Vec3> unit = m::normalized(m::apply(tr, outward), 0.0);
  if (!unit) {
    out.error = FaceMateError::bad_transform;
    return out;
  }
  out.normal = *unit;
  out.origin = m::apply(tr, pl.origin);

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
        const t::Edge& edge = t::at(b, co.edge);
        if (t::in_range(b, edge.v0)) out.points.push_back(m::apply(tr, t::at(b, edge.v0).point));
        if (t::in_range(b, edge.v1)) out.points.push_back(m::apply(tr, t::at(b, edge.v1).point));
        const t::CurveRef curve = edge.curve;
        if (curve.kind == t::CurveKind::circle && t::in_range(b, curve)) {
          const cad::geom::Circle& ci = b.circles[curve.index];
          const m::Point3 o = ci.frame.origin;
          const double r = ci.radius;
          out.points.push_back(m::apply(tr, o + ci.frame.x_dir * r));
          out.points.push_back(m::apply(tr, o - ci.frame.x_dir * r));
          out.points.push_back(m::apply(tr, o + ci.frame.y_dir * r));
          out.points.push_back(m::apply(tr, o - ci.frame.y_dir * r));
        }
      }
      cid = co.next;
      --coedge_steps;
      if (cid == first_co) break;
    }
  }
  if (out.points.empty()) out.points.push_back(out.origin);
  return out;
}

}  // namespace detail

// Tests a coincident mate between the plane face `fa` of body `a` placed by `ta` and the plane face
// `fb` of body `b` placed by `tb`, all in mm, accepting it when the gap is at most `tol`.
//
// The gap is the largest of the distances from every point of one face to the other face's plane —
// both directions, because one face can be much larger than the other — where the distance of a
// point p from the plane (o, n) is std::fabs(dot(p - o, n)) and n is a unit vector.
//
// The order of the checks is fixed: `bad_tol` unless tol is finite and > 0; then side A's placed
// plane, then side B's (side A is judged completely before side B is looked at), each error returned
// as it stands with gap 0.0; then the distances, in the order A's points against B's plane and then
// B's points against A's plane, starting from gap 0.0 — a distance that is not finite is
// `bad_transform`, checked with std::isfinite rather than std::fmax, which drops a NaN. A gap equal
// to tol passes: `apart` only when gap > tol, and it is answered before `same_way`, which is given
// when the dot of the two placed unit normals is not < 0 — the faces are in one plane but look the
// same way. Only `none` and `apart` carry a gap. Reads only; pure.
inline FaceMate faces_coincident(const cad::topo::Body& a, cad::topo::FaceId fa,
                                 const cad::math::Transform& ta, const cad::topo::Body& b,
                                 cad::topo::FaceId fb, const cad::math::Transform& tb,
                                 double tol) {
  namespace m = cad::math;
  if (!std::isfinite(tol) || !(tol > 0.0)) return {FaceMateError::bad_tol, 0.0};
  const detail::PlacedPlane plane_a = detail::placed_plane(a, fa, ta);
  if (plane_a.error != FaceMateError::none) return {plane_a.error, 0.0};
  const detail::PlacedPlane plane_b = detail::placed_plane(b, fb, tb);
  if (plane_b.error != FaceMateError::none) return {plane_b.error, 0.0};

  double gap = 0.0;
  for (const m::Point3& p : plane_a.points) {
    const double g = std::fabs(m::dot(p - plane_b.origin, plane_b.normal));
    if (!std::isfinite(g)) return {FaceMateError::bad_transform, 0.0};
    if (g > gap) gap = g;
  }
  for (const m::Point3& p : plane_b.points) {
    const double g = std::fabs(m::dot(p - plane_a.origin, plane_a.normal));
    if (!std::isfinite(g)) return {FaceMateError::bad_transform, 0.0};
    if (g > gap) gap = g;
  }
  if (gap > tol) return {FaceMateError::apart, gap};
  if (!(m::dot(plane_a.normal, plane_b.normal) < 0.0)) return {FaceMateError::same_way, 0.0};
  return {FaceMateError::none, gap};
}

}  // namespace cad::ops
