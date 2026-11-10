// plane_plane.hpp — the line where two infinite planes meet, the first face-face intersection of
// the geom module (SPEC.md §13 "intersections"). Every edge between two planar faces of a part —
// the walls of a pocket, a step, a chamfer — lies on such a line, so face-face intersection and the
// boolean operations start here.
//
// Method. A line that lies in both planes is perpendicular to both normals, so its direction is
// d = cad::math::cross(p.normal, q.normal), as long as that is not zero. Its point is the one
// closest to p.origin: from p.origin move along cross(d, p.normal), which is perpendicular to
// p.normal so the move stays in plane p, and to d so it is the shortest way from p.origin to the
// line. The length of the move follows from the identities of the dot and cross products
//   dot(q.normal, cross(d, p.normal)) = dot(d, cross(p.normal, q.normal)) = dot(d, d),
// which say that moving k along that vector changes the signed distance to q by k * dot(d, d).
// Choosing k = -signed_distance(q, p.origin) / dot(d, d) cancels the distance from q, so the point
// lands on q; the move kept it on p, so it is on both planes and therefore on their line.
//
// Direction. cross takes its arguments in order, so the line runs along cross(p.normal, q.normal)
// and swapping the two planes reverses it. The returned dir is d / length(d): unit length up to
// rounding, and nothing re-normalizes it afterwards.
//
// Parallel planes. min_sin >= 0 is the caller's tolerance on length(d), the value the method divides
// by; a pair whose length(d) is at or below min_sin gives std::nullopt, because such planes either
// coincide or never meet, and no line is defined for them. The test is strict, and it is written
// with ! so a NaN fails it. For unit normals length(d) is |sin| of the angle between the planes, so
// min_sin = 0 rejects only exactly parallel pairs; the normals are used as given and nothing here
// re-normalizes them, so that reading of min_sin needs unit normals.
//
// Reproducibility. No trigonometry and no iteration: every step is evaluated in the fixed order
// written in the function body, so a given pair of planes gives bit-identical results across
// compilers and optimization levels (docs/decisions/D-004). No error bounds are proven here.
#pragma once

#include <cmath>
#include <optional>

#include "cad/geom/line.hpp"
#include "cad/geom/plane.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"

namespace cad::geom {

// The line where the planes p and q meet, evaluated in the fixed order below, or std::nullopt when
// they are parallel within the tolerance (then they coincide or never meet):
//   d = cad::math::cross(p.normal, q.normal)
//   len = cad::math::length(d)
//   if (!(len > min_sin)) return std::nullopt;
//   k = -signed_distance(q, p.origin) / cad::math::dot(d, d)
//   origin = p.origin + cad::math::cross(d, p.normal) * k
//   return Line{origin, d / len}
// In: p and q the two planes, used as given — a plane from make_plane has a unit normal, and the
// |sin| reading of the tolerance below is for unit normals; min_sin >= 0 the caller's tolerance on
// length(d), so 0 fails only exactly parallel planes.
// Out: the line of the crossing. Its dir is d / len, unit length up to rounding and directed along
// cross(p.normal, q.normal), so the order of the arguments sets which way the line runs. Its origin
// is the point of the line closest to p.origin, not to q.origin, and it is on both planes.
// Edge cases: coincident planes, parallel planes apart, and parallel planes with opposite normals
// all give std::nullopt. So does a NaN in any component of p.normal or q.normal, or a NaN min_sin,
// because len is then not greater than min_sin and the test above fails.
// Thread safety: reads only its arguments.
inline std::optional<Line> intersect(const Plane& p, const Plane& q, double min_sin) noexcept {
  const Vec3 d = cad::math::cross(p.normal, q.normal);
  const double len = cad::math::length(d);
  if (!(len > min_sin)) return std::nullopt;  // parallel within the tolerance, or NaN
  const double k = -signed_distance(q, p.origin) / cad::math::dot(d, d);
  const Point3 origin = p.origin + cad::math::cross(d, p.normal) * k;
  return Line{origin, d / len};
}

}  // namespace cad::geom
