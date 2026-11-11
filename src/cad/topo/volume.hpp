// volume.hpp — the volume a polyhedral body encloses, from its loops' vertex rings (T-077).
//
// What this is for. The first mass property (SPEC §9 analysis). It is an independent check for every
// operation that builds a polyhedral solid — a prism's volume is its base area times its height along
// the base normal — and later the oracle for booleans: volume(A ∪ B) = volume(A) + volume(B) −
// volume(A ∩ B). Only bodies with planar faces and straight edges are handled; anything else gives
// std::nullopt.
//
// The formula (divergence theorem). Fix a point r. Each ring of each face is fanned from its first
// vertex: consecutive ring points p and q, together with the ring's first point a and the point r,
// give the tetrahedron (r, a, p, q), whose signed volume is dot(a − r, cross(p − r, q − r)) / 6.
// Summed over every ring of the body, those six-volumes give the enclosed volume when the rings run
// anticlockwise seen from outside (docs/algorithms/brep-validity-and-euler.md, "Terms"). The sum does
// not depend on which point r is: moving r by a vector t changes it by −2 * dot(t, S), where S is the
// sum of the signed area vectors of all the fan triangles. S is zero on a closed body: the diagonals
// a ring's fan is made of cancel in pairs within that fan, and each edge a ring bounds is bounded
// once more by the neighbouring face's ring, which runs the other way against it.
//
// Why r is the first live vertex. The differences a − r, p − r, q − r are what the formula needs, not
// the points themselves. Taking r as a vertex of the body makes each difference a small number even
// when the body sits far from the origin, where subtracting 0 would leave large coordinates whose
// cross product cancels digit by digit; tests place a unit cube at 1e8 to pin this down. A body with
// no live vertex uses {0, 0, 0}. Dead vertices are skipped: a killed vertex far away must not become
// the reference point.
//
// Why only the geometry kinds are read. The sum uses vertex points only — no plane, no line, no
// parameter range. What the kinds guarantee is that those rings really are the boundaries of flat
// faces along straight segments, which is what makes the fan of tetrahedra the solid; the index in a
// SurfaceRef or CurveRef is never touched. A live face on a cylinder or a live edge on a circle makes
// the body not polyhedral, so the result would not be the enclosed volume and std::nullopt is
// returned instead. Dead records are not checked and not summed.
//
// Holes and voids need no special case. A hole loop of a face turns the opposite way to that face's
// outer ring, so its fan subtracts the area it bounds; the faces of an inner (void) shell run the
// other way round as a whole, so their shells subtract their volume. Both fall out of the orientation
// convention, and the tests cover a face that kfmrh gave a second loop.
//
// Precondition. b has no topological defect (check_topology in cad/topo/validate.hpp is empty) and
// each face's vertices lie on its plane (check_geometry in cad/topo/validate_geometry.hpp is empty);
// then every ring is walkable with `next` and the result is the enclosed volume up to rounding.
// Nothing here checks that: a broken body is read through unchecked handles, as elsewhere in
// cad/topo (cad/topo/body.hpp, "Reading and writing a record").
//
// Reproducibility (D-004). The face and loop order is index and `next` order, and the terms are added
// strictly in that order. Each term is a fixed sequence of IEEE subtractions, multiplications and
// additions (cad::math::dot and cad::math::cross, each operation correctly rounded, no fused
// multiply-add under the project's -ffp-contract=off), so the result is bit-identical in every build,
// at any optimisation level, and independent of thread count (this function runs on one thread).
//
// Cost: O(V + coedges) — every live face, loop and coedge once.
//
// Thread safety: reads only. Concurrent calls on the same const Body are safe.
//
// Only <cstddef> and <optional>, cad/math/point3.hpp, cad/math/vec3.hpp and cad/topo/body.hpp.
#pragma once

#include <cstddef>
#include <optional>

#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/topo/body.hpp"

namespace cad::topo {

// The volume b encloses, in the cube of the body's length unit, or std::nullopt if b is not
// polyhedral: std::nullopt as soon as any live face's surface.kind is not SurfaceKind::plane or any
// live edge's curve.kind is not CurveKind::line (the kind alone is read, never the index).
//
// The reference point is the point of the first live vertex in index order, or {0, 0, 0} when the
// body has none. Every loop of every live face is summed, from first_loop along `next`; a loop whose
// `first` is invalid (an isolated-vertex loop) contributes nothing, and a ring of one or two coedges
// bounds no tetrahedron and contributes nothing either. The sum is the fixed one described in the
// file header, so a body's volume never depends on the allocator or the thread count.
//
// Precondition: b has no topological defect and each face's vertices lie on its plane (see the file
// header). Cost: O(V + coedges). Reads only, so safe to call concurrently on one const Body.
inline std::optional<double> polyhedron_volume(const Body& b) noexcept {
  for (std::size_t i = 0; i < b.faces.size(); ++i) {
    if (b.faces[i].alive && b.faces[i].surface.kind != SurfaceKind::plane) return std::nullopt;
  }
  for (std::size_t i = 0; i < b.edges.size(); ++i) {
    if (b.edges[i].alive && b.edges[i].curve.kind != CurveKind::line) return std::nullopt;
  }
  cad::math::Point3 r{0.0, 0.0, 0.0};
  for (std::size_t i = 0; i < b.vertices.size(); ++i) {
    if (b.vertices[i].alive) {
      r = b.vertices[i].point;
      break;
    }
  }
  double sum = 0.0;
  for (std::size_t i = 0; i < b.faces.size(); ++i) {
    if (!b.faces[i].alive) continue;
    for (LoopId l = b.faces[i].first_loop; l.valid(); l = at(b, l).next) {
      const CoedgeId c0 = at(b, l).first;
      if (!c0.valid()) continue;
      const cad::math::Vec3 a = at(b, start(b, c0)).point - r;
      CoedgeId c1 = at(b, c0).next;
      if (c1 == c0) continue;
      CoedgeId c2 = at(b, c1).next;
      while (c2 != c0) {
        const cad::math::Vec3 p = at(b, start(b, c1)).point - r;
        const cad::math::Vec3 q = at(b, start(b, c2)).point - r;
        sum = sum + cad::math::dot(a, cad::math::cross(p, q));
        c1 = c2;
        c2 = at(b, c2).next;
      }
    }
  }
  return sum / 6.0;
}

}  // namespace cad::topo
