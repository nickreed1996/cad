// mesh_props.hpp — two properties of a triangle mesh: the volume it encloses and whether it is a
// closed surface with consistent orientation (T-083, `mesh` module).
//
// What these are for. mesh_polyhedron (cad/mesh/body_mesh.hpp) turns a polyhedral body into a
// TriMesh; polyhedron_volume (cad/topo/volume.hpp) measures that body through its B-rep rings.
// mesh_volume measures the same solid through the mesh's triangles, so it checks mesh_polyhedron
// independently of the B-rep: a mesh that is closed and oriented and whose volume equals the body's
// polyhedron_volume is a faithful tessellation of it. The two share the formula and nothing else —
// the mesh path never reads a face, loop or coedge — so agreeing means the triangles carry the
// body's surface, not merely about the right amount of it. Both functions also gate export: the STL
// writer of the next task is given only meshes that pass is_closed_oriented, and the tests export
// only such meshes.
//
// The volume (divergence theorem). Fix a point r and, for each triangle t, add
// dot(a - r, cross(p - r, q - r)) for a, p, q = t[0], t[1], t[2], then divide the sum by 6. Each term
// is six times the signed volume of the tetrahedron (r, a, p, q) — the same fan as cad/topo/volume.hpp,
// there over B-rep rings, here over the mesh's own triangles — and over a closed surface those
// tetrahedra fill the enclosed solid. The sum does not depend on which point r is: shifting r shears
// every tetrahedron, and the extra terms cancel between the two triangles that share an edge, so they
// vanish for a closed mesh.
//
// Why r is the first point of the first triangle. The formula needs the differences a - r, p - r and
// q - r, not the points themselves. Taking r from the triangles keeps every difference small when the
// mesh sits far from the origin, where a reference of {0, 0, 0} would leave large coordinates whose
// cross product cancels digit by digit; a test puts a unit cube at 1e8 to pin that down. points[0] is
// no good as the reference: nothing says a triangle uses it, and an unused point may sit far away from
// the surface, which brings the same cancellation back.
//
// Why the sign tells the orientation. Each term is a signed volume, so a mesh whose triangles run
// anticlockwise seen from outside gives a positive volume and one whose triangles all run the other
// way gives the negated value — swapping a triangle's last two points negates its cross product, and
// with it its term, exactly (cad/math/vec3.hpp, "cross"). The magnitude says nothing about which way
// the triangles run, so a volume compared with polyhedron_volume is only a check once the sign is
// known to be positive.
//
// What "closed and oriented" means here. Every directed edge (t[k], t[(k + 1) % 3]) that the mesh
// uses occurs exactly once, and its reverse (v, u) occurs exactly once too: no boundary edge, and no
// two triangles meeting the same way round. Edges are all that is looked at; no coordinate is read
// beyond the range rule.
//
// Why each step is needed. A missing triangle leaves its three edges' reverses with nothing to pair
// with, which the reverse test catches. A triangle listed twice, and a triangle whose points run the
// other way round, both leave some directed edge occurring twice — the second because its own edges
// now run against the neighbours it shares them with — which the sorted-adjacent test catches; a
// whole mesh given twice fails the same way. The range and repeated-index test comes first because a
// triangle such as {u, v, u} has edges (u, v), (v, u) and (u, u), which pair with one another and
// would pass the edge test alone, and because an out-of-range index would be read past the end of
// points by anything that trusted it, mesh_volume among them.
//
// What is not checked. Vertex manifoldness: two closed pieces that share a vertex but no edge pass,
// since no edge is left over (the tests cover two cubes touching at one corner). Self-intersection:
// nothing here asks where a triangle lies, so a mesh of triangles passing through each other passes.
// Neither is a defect STL export cannot write, and both need the coordinates, not just the edges.
//
// Reproducibility (D-004). The volume adds its terms strictly in triangle order with the fixed
// formulas of cad/math/vec3.hpp (no fused multiply-add under -ffp-contract=off), so it is
// bit-identical in every build and at any optimisation level. The closed test sorts the edge keys
// ascending and only compares them for equality and order, so it does not depend on how the sort
// handles equal keys — and equal keys make it answer false anyway. Both run on one thread.
//
// Cost: mesh_volume is O(T) with no allocation; is_closed_oriented is O(T log T) with one allocation
// of 3T keys, where T is m.tris.size().
//
// Thread safety: both read their argument only, so concurrent calls on one const TriMesh are safe.
//
// Only <algorithm>, <cstddef>, <cstdint>, <vector>, cad/math/point3.hpp, cad/math/vec3.hpp and
// cad/mesh/body_mesh.hpp.
#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/mesh/body_mesh.hpp"

namespace cad::mesh {

// The volume m encloses, in the cube of the mesh's length unit, positive when its triangles run
// anticlockwise seen from outside and negative when they all run the other way. Computed by the fan
// described in the file header, from the reference point m.points[m.tris[0][0]]. m.tris empty gives
// 0.0. Nothing checks that m is closed: an open mesh gives a value that depends on the reference
// point, so call is_closed_oriented first when the value is meant to be a volume.
//
// Precondition: every index in m.tris is < m.points.size(). Cost: O(T), no allocation. Reads m only.
inline double mesh_volume(const TriMesh& m) noexcept {
  if (m.tris.empty()) return 0.0;
  const cad::math::Point3 r = m.points[m.tris[0][0]];
  double sum = 0.0;
  for (const auto& t : m.tris) {
    const cad::math::Vec3 a = m.points[t[0]] - r;
    const cad::math::Vec3 p = m.points[t[1]] - r;
    const cad::math::Vec3 q = m.points[t[2]] - r;
    sum = sum + cad::math::dot(a, cad::math::cross(p, q));
  }
  return sum / 6.0;
}

// True when m is a closed surface with consistent orientation, by edges: every directed edge the
// triangles use occurs once and its reverse occurs once (see the file header for what that catches and
// what it leaves alone). m.tris empty gives true.
//
// Cost: O(T log T), one allocation of 3T keys. Reads m only.
inline bool is_closed_oriented(const TriMesh& m) {
  std::vector<std::uint64_t> keys;
  keys.reserve(m.tris.size() * 3);
  for (const auto& t : m.tris) {
    for (std::size_t k = 0; k < 3; ++k) {
      if (m.points.size() <= static_cast<std::size_t>(t[k])) return false;
    }
    if (t[0] == t[1] || t[1] == t[2] || t[0] == t[2]) return false;
    for (std::size_t k = 0; k < 3; ++k) {
      const std::uint64_t u = t[k];
      const std::uint64_t v = t[(k + 1) % 3];
      keys.push_back((u << 32) | v);
    }
  }
  std::sort(keys.begin(), keys.end());
  for (std::size_t i = 1; i < keys.size(); ++i) {
    if (keys[i] == keys[i - 1]) return false;
  }
  const std::uint64_t low = UINT64_C(0xFFFFFFFF);
  for (const std::uint64_t e : keys) {
    const std::uint64_t rev = ((e & low) << 32) | (e >> 32);
    if (!std::binary_search(keys.begin(), keys.end(), rev)) return false;
  }
  return true;
}

}  // namespace cad::mesh
