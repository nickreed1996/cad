// prism.hpp — prism_topology: the topology of a prism over an n-sided base, built from the Euler
// operators of cad/topo/euler.hpp (T-073, first file of the `ops` module).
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
// The sequence, with V/E/F/L after each stage (n >= 3):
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
// Preconditions: n >= 3, which is checked. Unchecked: that the base is a simple polygon, anticlockwise
// seen from +height, and that height is not parallel to it — topology does not depend on these, the
// geometry task will check them.
//
// Topology only. Surfaces and curves are left unassigned (SurfaceKind::none, CurveKind::none);
// make_prism in a later task puts a plane on each face and a line on each edge.
//
// Complexity: O(n) operator calls. Each is O(1) except mef, whose relink walks the coedges that move
// to the new loop; that walk is O(n) here, so O(n²) for the whole prism — fine for a base polygon.
//
// Thread safety: builds and returns a new Body; nothing shared, no global state.
//
// Only <cstddef>, <optional>, <vector>, cad/math/point3.hpp, cad/math/vec3.hpp, cad/topo/body.hpp
// and cad/topo/euler.hpp.
#pragma once

#include <cstddef>
#include <optional>
#include <vector>

#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/euler.hpp"

namespace cad::ops {

// The topology of the prism over `base` (n = base.size() points P0 .. P(n-1)) with top points
// Pk + height.
//
// Inputs: the base points in order around the polygon, the height vector (the displacement from a
// base point to the point above it), and the body's linear tolerance, which every new vertex and edge
// takes. Returns std::nullopt when n < 3; otherwise a Body with tol = tol, built with the operator
// sequence in this file's header: V = 2n, E = 3n, F = n + 2, L = n + 2, one lump and one shell, face 0
// the top, face 1 the bottom and face 2 + k the side over base edge k -> k+1. Vertex k is at base[k]
// and vertex n + k at base[k] + height, exactly. Surfaces and curves are left none.
//
// The Euler operators take their preconditions from the body as built, so every call here succeeds
// and its result is dereferenced directly. Not noexcept: the body's vectors may allocate.
inline std::optional<cad::topo::Body> prism_topology(const std::vector<cad::math::Point3>& base,
                                                     cad::math::Vec3 height, double tol) {
  const std::size_t n = base.size();
  if (n < 3)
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

}  // namespace cad::ops
