// prism.hpp — prism_topology and make_prism: the prism over an n-sided base, its topology built from
// the Euler operators of cad/topo/euler.hpp (T-073) and its geometry added by make_prism (T-075;
// first file of the `ops` module).
//
// The `ops` module holds the modeling operations: the calls that make and edit bodies, on top of the
// geometry (geom), the boundary representation and its Euler operators (topo) and naming
// (naming). This is its first file.
//
// What a prism is here. Over a base polygon with points P0 .. P(n-1) and a height vector: a top face
// through Pk + height, a bottom face through the base points, and n side faces, one over each base
// edge k -> k+1. A box is the prism over a rectangle; an extrude of a polygon is a prism.
//
// Why the operator sequence is fixed. Every entity a prism gets comes from one operator call, and
// each operator appends its records, so the sequence decides the index of every vertex, edge, face
// and loop (D-009: creation order is entity order). The sequence below is part of the result: names
// in later milestones are derived from those indices, so a change to the order or the number of calls
// silently renames entities.
//
// The sequence, with V/E/F/L after each stage (n >= 2):
//   stage                                          V    E    F    L
//   1. mvfs at P0                                   1    0    1    1
//   2. n-1 mev around the base                      n   n-1    1    1
//   3. one mef closing the base ring                n     n    2    2
//   4. n mev up by height                         2n    2n    2    2
//   5. n mef splitting off the sides              2n    3n  n+2  n+2
// which gives V = 2n, E = 3n, F = n + 2, L = n + 2, one lump and one shell. The whole body has no
// holes, so V - E + 2F - L = 2.
//
// Which face is which. Face 0 is the top, face 1 the bottom, face 2 + k the side over base edge
// k -> k+1. The top is loop 0 — the loop mvfs made — because that is the loop every later step
// extends: stage 2 runs its ring through the base points, stage 4 hangs the top points off it and
// stage 5 cuts the sides away from it, each with a coedge of it as an argument. Vertex k is at Pk and
// vertex n + k at Pk + height, exactly; each face's ring runs anticlockwise seen from outside when
// the base runs anticlockwise seen from the side the height points to.
//
// prism_topology is topology only: surfaces and curves are left unassigned (SurfaceKind::none,
// CurveKind::none). Its precondition is n >= 2, which it checks: n = 2 is the prism over a ring of two
// edges with an arc (make_ring_prism, D-056) — two points enclose nothing, so make_prism keeps
// requiring n >= 3. That the base is a simple polygon,
// anticlockwise seen from +height, and that height is not parallel to it, are unchecked there because
// the topology does not depend on them; make_prism checks all of them, the simple polygon in step 6b.
//
// What make_prism adds. First the input checks, which report one PrismError for the first rule that
// applied, then the geometry that turns the skeleton into a solid: one plane per face, added in face
// order, and one line per edge, added in edge order, so the result passes check_topology and
// check_geometry.
//
// Why the error order is fixed. too_few_points, bad_tolerance, not_finite, degenerate_base,
// not_planar, self_intersecting, flat, clockwise, in that order and once each. An input can break
// several rules at once, and a caller or a test that only gets one reason must always get the same
// one. The size and tolerance checks come first because everything after them indexes base[0] and
// compares against tol, and the finiteness check before the rest because a later check fed a NaN or an
// infinity would report a geometric reason (degenerate, not planar) for what is really bad input.
// self_intersecting sits after not_planar because the projection needs a normal and a planar base
// (steps 5 and 6) to mean anything, and before flat and clockwise because a crossing base should be
// reported as crossing even when the height is also flat or against the turning direction: its turning
// direction is not well defined.
//
// Why each check is strict or inclusive where it is. Every tolerance test is written with ! around
// the comparison it wants to pass, so a NaN fails it rather than passing by being unordered.
//   - bad_tolerance: !(isfinite(tol) && tol > 0.0). tol bounds every later comparison, so NaN, an
//     infinite tol and tol <= 0 are all refused; the smallest positive denormal is accepted.
//   - degenerate_base (edges): an edge of exactly tol is refused (strict) because a vertex pair that
//     close is not distinguishable from one vertex at this tolerance.
//   - degenerate_base (area): normalized is inclusive, so |N| of exactly tol * tol is refused too.
//   - not_planar: a point at exactly tol from the base plane is accepted (inclusive) — the tolerance
//     says how far a point may be from where it belongs, and that is as far as it may be.
//   - flat: a height's component of exactly tol along the normal is refused (strict), same reason as
//     an edge of exactly tol.
//
// The fan normal, and why it is summed from P0 in that order. N = sum over k = 1 .. n-2 of
// cross(Pk - P0, P(k+1) - P0), accumulated in that order: summing differences from one point keeps
// the operands small when the base sits far from the origin (a sum of cross(Pk, P(k+1)) would cancel
// large terms), and a fixed order and fixed operands give the same bits in every build (D-004). |N| is twice the base's area, so comparing it with tol * tol compares twice
// the area with the square of the tolerance: what is left is a sliver too thin to put a normal on, or
// a row of points that is not a face at all.
//
// Why each plane's normal points out of the solid, and why face.reversed therefore stays false. The
// top's plane takes nhat, which the height's positive component along it shows is the side the
// material is swept towards; the bottom takes -nhat. A side over base edge k -> k+1 is spanned by
// d = P(k+1) - Pk and height, so cross(d, height) is its normal; for a base that is a simple polygon
// turning anticlockwise about nhat, that points away from the base's interior. A reversed face would
// negate an already outward normal and point it in.
//
// Why each line runs from v0 to v1 with t0 = 0 and t1 = length(v1 - v0). line_through normalizes, so
// the curve's parameter is a distance along the edge measured from v0, the range is increasing with
// t0 < t1 (G1), and point_at at t0 and t1 are the two vertex points (G2).
//
// Tolerances. make_prism sets none of them itself: every vertex and edge gets tol = b.tol from the
// Euler operators prism_topology calls, and make_prism passes its tol straight through as b.tol.
//
// The simple-polygon check (step 6b) and its projection. The base is projected onto the plane through
// P0 with normal nhat — the plane the base is within tol of after step 6 — and tested by
// cad::math::first_self_intersection. project is an orthogonal projection, so for a planar base it
// keeps which edges cross. The 2D test is exact on the coordinates it is given, but the projection
// itself rounds: a base whose edges only just meet or only just miss, within the rounding of the
// projection, may be classified either way. Edges that come within tol of each other without meeting
// are not rejected; a later check may add that. On success and for every other error PrismBuild
// reports no pair.
//
// What PrismBuild::crossing holds. When error == self_intersecting, the first pair of base edges that
// cross or touch, as first_self_intersection reports it — edge k from base[k] to base[(k + 1) % n],
// the smaller index first — so a caller can say which two edges of the profile to blame. {0, 0}
// otherwise.
//
// Complexity: make_prism's checks are O(n) up to step 6, O(n²) for the simple-polygon check
// (first_self_intersection) plus one allocation of n points, then prism_topology (below), then O(n) to
// add the n + 2 planes and 3n lines.
//
// Complexity of prism_topology: O(n) operator calls. Each is O(1) except mef, whose relink walks the
// coedges that move to the new loop; that walk is O(n) here, so O(n²) for the whole prism — fine for
// a base polygon.
//
// Thread safety: both build and return a new Body; nothing shared, no global state.
//
// Only <array>, <cmath>, <cstddef>, <cstdint>, <optional>, <utility>, <vector>, cad/geom/line.hpp,
// cad/geom/plane.hpp, cad/math/point2.hpp, cad/math/point3.hpp, cad/math/polygon2.hpp,
// cad/math/vec3.hpp, cad/topo/body.hpp and cad/topo/euler.hpp.
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

#include "cad/geom/line.hpp"
#include "cad/geom/plane.hpp"
#include "cad/math/point2.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/polygon2.hpp"
#include "cad/math/vec3.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/euler.hpp"

namespace cad::ops {

// The topology of the prism over `base` (n = base.size() points P0 .. P(n-1)) with top points
// Pk + height.
//
// Inputs: the base points in order around the polygon, the height vector (the displacement from a
// base point to the point above it), and the body's linear tolerance, which every new vertex and edge
// takes. Returns std::nullopt when n < 2; otherwise a Body with tol = tol, built with the operator
// sequence in this file's header: V = 2n, E = 3n, F = n + 2, L = n + 2, one lump and one shell, face 0
// the top, face 1 the bottom and face 2 + k the side over base edge k -> k+1. Vertex k is at base[k]
// and vertex n + k at base[k] + height, exactly. Surfaces and curves are left none.
//
// n = 2 is allowed for the prism over a ring of two edges with an arc (make_ring_prism): stage 2 makes
// one mev, stage 3's mef closes the ring with a second edge between the same two vertices. A polygon
// of two points has no area, so make_prism still refuses n < 3.
//
// The Euler operators take their preconditions from the body as built, so every call here succeeds
// and its result is dereferenced directly. Not noexcept: the body's vectors may allocate.
inline std::optional<cad::topo::Body> prism_topology(const std::vector<cad::math::Point3>& base,
                                                     cad::math::Vec3 height, double tol) {
  const std::size_t n = base.size();
  if (n < 2)
    return std::nullopt;

  cad::topo::Body b;
  b.tol = tol;

  // 1. The one lump, shell, face and isolated-vertex loop, at P0.
  const cad::topo::MvfsResult m = cad::topo::mvfs(b, base[0]);
  const cad::topo::LoopId l = m.loop;

  // 2. A ring of spurs through the base points: mev k hangs vertex k off the end of the previous
  // mev's coedge, so e[k] is the coedge of l that ends at vertex k. r1 is the far coedge of the first
  // spur, the one still at vertex 0.
  std::vector<cad::topo::CoedgeId> e(n);
  cad::topo::CoedgeId r1{};
  cad::topo::CoedgeId prev{};
  for (std::size_t k = 1; k < n; ++k) {
    const cad::topo::MevResult r = *cad::topo::mev(b, l, k == 1 ? cad::topo::CoedgeId{} : prev,
                                                   base[k]);
    if (k == 1)
      r1 = r.c2;
    prev = r.c1;
    e[k] = r.c1;
  }

  // 3. Close the ring: the new edge runs from vertex n-1 to vertex 0 and the face it splits off
  // (face 1) is the bottom. l keeps the ring through vertices 0 .. n-1 in base order.
  const cad::topo::MefResult close = *cad::topo::mef(b, l, prev, r1);
  e[0] = close.n1;

  // 4. The top points: vertex n + k above vertex k, on the edge u[k] that ends there.
  std::vector<cad::topo::CoedgeId> u(n);
  for (std::size_t k = 0; k < n; ++k)
    u[k] = cad::topo::mev(b, l, e[k], base[k] + height)->c1;

  // 5. One mef per side: the new edge runs from the end of a to the end of the next u, so face 2 + k
  // is the side over base edge k -> k+1, and l (face 0) is left with the top ring.
  cad::topo::CoedgeId a = u[0];
  for (std::size_t k = 0; k < n; ++k)
    a = cad::topo::mef(b, l, a, u[(k + 1) % n])->n1;

  return b;
}

// Why make_prism refused its input, and what it checked first. The checks run in the order of the
// enumerators (see make_prism), so for an input that breaks several rules the caller always gets the
// same, single reason; a test can rely on which one is reported.
enum class PrismError : std::uint8_t {
  none,            // success
  too_few_points,  // base.size() < 3
  bad_tolerance,   // !(std::isfinite(tol) && tol > 0.0)
  not_finite,      // a coordinate of height or of a base point is not finite (NaN or infinite)
  degenerate_base, // an edge of the base (closing edge included) is not longer than tol, or the
                   // base has (almost) no area: see step 5
  not_planar,      // a base point is more than tol from the base plane
  self_intersecting, // two edges of the base cross or touch: see step 6b
  flat,            // the height's component along the base normal is not more than tol
  clockwise,       // the base turns clockwise seen from the side height points to
};

// The result of make_prism: on success error == none and body is the prism; otherwise body is an
// empty Body (default-constructed: no entities, no geometry). crossing is the first pair of base edges
// that cross or touch, as step 6b reports it, when error == self_intersecting; {0, 0} otherwise.
struct PrismBuild {
  PrismError error = PrismError::none;
  cad::topo::Body body;
  cad::math::EdgePair crossing{};
};

// The solid prism over base (P0 .. P(n-1)) swept by height, with tolerance tol.
//
// Inputs: the base points in order around the polygon, the height vector (the displacement from a
// base point to the point above it) and tol > 0, the body's linear tolerance, which every new vertex
// and edge takes. On success body is the prism from prism_topology with tol = b.tol, one plane per
// face in face order stored in b.faces[f].surface with face.reversed left false, and one line per
// edge in edge order stored in e.curve with t0 = 0 and t1 the edge's length. On failure error names
// the first rule that applied, checked in the order of the PrismError enumerators, and body is empty.
//
// The planes and lines are the fixed formulas in this function's body, so the same input gives the
// same bits in every build (D-004). The base must be a simple polygon: step 6b projects it onto the
// base plane and reports self_intersecting and the offending pair in crossing when two edges cross or
// touch. Not noexcept: the body's vectors may allocate.
inline PrismBuild make_prism(const std::vector<cad::math::Point3>& base, cad::math::Vec3 height,
                             double tol) {
  const auto fail = [](PrismError e) {
    return PrismBuild{e, cad::topo::Body{}, cad::math::EdgePair{}};
  };
  const std::size_t n = base.size();

  // 1 and 2. Size and tolerance first: the checks below index base[0] and compare against tol.
  if (n < 3)
    return fail(PrismError::too_few_points);
  if (!(std::isfinite(tol) && tol > 0.0))
    return fail(PrismError::bad_tolerance);

  // 3. Every coordinate finite. Written with ! and isfinite so a NaN or an infinite coordinate fails.
  if (!(std::isfinite(height.x) && std::isfinite(height.y) && std::isfinite(height.z)))
    return fail(PrismError::not_finite);
  for (const cad::math::Point3& p : base)
    if (!(std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)))
      return fail(PrismError::not_finite);

  // 4. Every edge of the base, the closing edge included, longer than tol (strict: exactly tol fails).
  for (std::size_t k = 0; k < n; ++k)
    if (!(cad::math::distance(base[k], base[(k + 1) % n]) > tol))
      return fail(PrismError::degenerate_base);

  // 5. The fan normal. |N| is twice the base's area, so a base that is a line or a sliver gives
  // |N| <= tol * tol and no usable normal. The sum runs from P0 in this order so the bits are fixed.
  cad::math::Vec3 N{0.0, 0.0, 0.0};
  for (std::size_t k = 1; k + 1 < n; ++k)
    N = N + cad::math::cross(base[k] - base[0], base[k + 1] - base[0]);
  const std::optional<cad::math::Vec3> nhat = cad::math::normalized(N, tol * tol);
  if (!nhat)
    return fail(PrismError::degenerate_base);

  // 6. Every base point within tol of the plane through P0 with normal nhat (inclusive).
  for (std::size_t k = 1; k < n; ++k)
    if (!(std::fabs(cad::math::dot(base[k] - base[0], *nhat)) <= tol))
      return fail(PrismError::not_planar);

  // 6b. The base must be a simple polygon. Project it orthogonally onto the plane through P0 with
  // normal nhat and ask the exact 2D test; a pair means two base edges cross or touch. The frame
  // succeeds after steps 4 to 6: nhat is unit length (step 5), and P1 - P0 is longer than tol (step 4)
  // while its component along nhat is at most tol (step 6), so the part make_plane keeps after removing
  // that component is not zero.
  const cad::geom::Plane frame = *cad::geom::make_plane(base[0], *nhat, base[1] - base[0], 0.0);
  std::vector<cad::math::Point2> uv;
  uv.reserve(n);
  for (const cad::math::Point3& p : base) {
    const std::array<double, 2> c = cad::geom::project(frame, p);
    uv.push_back(cad::math::Point2{c[0], c[1]});
  }
  if (const std::optional<cad::math::EdgePair> x = cad::math::first_self_intersection(uv); x)
    return PrismBuild{PrismError::self_intersecting, cad::topo::Body{}, *x};

  // 7. The height must leave the base plane, and along nhat — nhat points to the side the base turns
  // anticlockwise about, so h > 0 is the anticlockwise case prism_topology requires.
  const double h = cad::math::dot(height, *nhat);
  if (!(std::fabs(h) > tol))
    return fail(PrismError::flat);
  if (h < 0.0)
    return fail(PrismError::clockwise);

  // 8. The skeleton. The operators give every vertex and edge tol = b.tol.
  cad::topo::Body b = *prism_topology(base, height, tol);

  // 9. One plane per face, its normal pointing out of the solid: the top along nhat, the bottom
  // against it, a side along cross(d, height), which points away from the base's interior because
  // the base turns anticlockwise about nhat. Every one succeeds after steps 4 to 7.
  const cad::math::Vec3 x0 = base[1] - base[0];
  for (std::size_t f = 0; f < b.faces.size(); ++f) {
    cad::geom::Plane plane;
    if (f == 0) {
      plane = *cad::geom::make_plane(base[0] + height, *nhat, x0, 0.0);
    } else if (f == 1) {
      plane = *cad::geom::make_plane(base[0], -*nhat, x0, 0.0);
    } else {
      const std::size_t k = f - 2;
      const cad::math::Vec3 d = base[(k + 1) % n] - base[k];
      plane = *cad::geom::make_plane(base[k], cad::math::cross(d, height), d, 0.0);
    }
    const cad::topo::SurfaceRef ref = cad::topo::add_surface(b, plane);
    b.faces[f].surface = ref;
  }

  // 10. One line per edge, from its v0 to its v1. line_through gives a unit direction, so t is
  // distance along the edge and the range is [0, length].
  for (cad::topo::Edge& e : b.edges) {
    const cad::math::Point3 a = cad::topo::at(b, e.v0).point;
    const cad::math::Point3 z = cad::topo::at(b, e.v1).point;
    const cad::topo::CurveRef ref = cad::topo::add_curve(b, *cad::geom::line_through(a, z, 0.0));
    e.curve = ref;
    e.t0 = 0.0;
    e.t1 = cad::math::length(z - a);
  }

  // 11. Done.
  return {PrismError::none, std::move(b), cad::math::EdgePair{}};
}

}  // namespace cad::ops
