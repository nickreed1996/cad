// ray_cast.hpp — the nearest triangle of a triangle mesh that a ray hits (T-156).
//
// What this is for. The wall and floor thickness checks (docs/algorithms/checks.md, checks 3 and 4;
// SPEC §5.4 "minimum wall and floor thickness") cast a ray from each face into the material and
// measure how far it goes before it leaves the part — SPEC §0's cable_slot floor at z = 11 has 11 mm
// under it. ray_cast gives the far side of the part for one such ray.
//
// The algorithm. Möller and Trumbore's (1997) ray-triangle test, written out with exactly the formula
// the task fixes: same operations, same order. Only + - * /, std::fabs and the cross and dot products
// of "cad/math/vec3.hpp" are used, all exact or correctly rounded, so a hit's t is bit-identical in
// every build (D-004).
//
// Edges and vertices are inside. u, v and u + v are compared with 0 and 1 inclusively, so a ray
// through a shared edge or vertex hits both triangles that share it; when the two give the same t,
// ray_cast keeps the lower triangle index.
//
// No back-face culling. Only |det| is tested, never its sign, because a ray cast for a thickness
// check starts inside the part and meets the inner side of the faces it leaves through; culling back
// faces would miss the far side altogether.
//
// t_min. A ray whose origin lies exactly on a face would hit that same face at t = 0; only t strictly
// greater than t_min counts, so a small positive t_min skips the face the ray starts on.
//
// Cost: O(m.tris.size()) per ray — every triangle is tested, there is no acceleration structure. The
// meshes of phase 1 parts have a few thousand triangles; a BVH is a later task if profiling asks for
// one.
//
// Thread safety: pure. Both functions read their arguments only, so concurrent calls on one const
// TriMesh are safe.
#pragma once

#include <cmath>
#include <cstdint>

#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/mesh/body_mesh.hpp"

namespace cad::mesh {

// |det| below this: the ray is parallel to the triangle's plane (no hit).
inline constexpr double kRayParallel = 1e-12;

// The nearest hit: hit false when there is none (t 0, tri 0); else t, the ray parameter (the point is
// origin + t * dir), and tri, the triangle's index.
struct RayHit {
  bool hit = false;
  double t = 0.0;
  std::uint32_t tri = 0;
};

// The line o + t d against the triangle (a, b, c), by the fixed formula (see the file header).
// In: o, a point of the line; d, its direction (it need not be a unit vector: t is then in d's units,
// and the distance from o to the intersection is |t| * length(d)); a, b, c, the triangle's three
// points; t, an out parameter written only when this returns true. All coordinates are length units of
// the mesh.
// Out: true and t, the parameter of the intersection point o + t d, when the line meets the triangle
// with its edges and vertices included; t may be negative, meaning the intersection is behind o,
// because this is the line's test, not the ray's. False, with t left as the caller passed it, when
// std::fabs(det) < kRayParallel (the line is parallel to the triangle's plane) or when u or v fails its
// range test. Cost: a fixed number of arithmetic operations. Thread safety: pure.
inline bool ray_triangle(cad::math::Point3 o, cad::math::Vec3 d, cad::math::Point3 a, cad::math::Point3 b,
                         cad::math::Point3 c, double& t) noexcept {
  const cad::math::Vec3 e1 = b - a;
  const cad::math::Vec3 e2 = c - a;
  const cad::math::Vec3 p = cad::math::cross(d, e2);
  const double det = cad::math::dot(e1, p);
  if (std::fabs(det) < kRayParallel) return false;
  const double inv = 1.0 / det;
  const cad::math::Vec3 s = o - a;
  const double u = cad::math::dot(s, p) * inv;
  if (u < 0.0 || u > 1.0) return false;
  const cad::math::Vec3 q = cad::math::cross(s, e1);
  const double v = cad::math::dot(d, q) * inv;
  if (v < 0.0 || u + v > 1.0) return false;
  t = cad::math::dot(e2, q) * inv;
  return true;
}

// The nearest triangle of m that the ray origin + t dir hits, taking only t > t_min.
// In: m, the mesh; origin, the ray's start; dir, its direction (it need not be a unit vector: the t
// returned is in its units); t_min, the smallest t that counts, strictly (a ray that starts on a face
// skips it with a small positive t_min). Every index of m.tris must name a point of m.points.
// Out: hit false with t 0 and tri 0 when no triangle is hit — an empty mesh always gives that; else the
// smallest t > t_min and that triangle's index. Triangles are tested in index order and a later one
// takes over only with a strictly smaller t, so a tie keeps the lower index. Cost: O(m.tris.size()).
// Thread safety: reads m, origin and dir only.
inline RayHit ray_cast(const TriMesh& m, cad::math::Point3 origin, cad::math::Vec3 dir, double t_min) noexcept {
  RayHit best;
  for (std::uint32_t i = 0; i < m.tris.size(); ++i) {
    const std::array<std::uint32_t, 3>& tri = m.tris[i];
    double t = 0.0;
    if (!ray_triangle(origin, dir, m.points[tri[0]], m.points[tri[1]], m.points[tri[2]], t)) continue;
    if (!(t > t_min)) continue;
    if (!best.hit || t < best.t) {
      best.hit = true;
      best.t = t;
      best.tri = i;
    }
  }
  return best;
}

}  // namespace cad::mesh
