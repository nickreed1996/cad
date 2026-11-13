// edge_samples.hpp — every live edge of a body as a list of points along it, the raw material for
// meshing a curved face (T-137).
//
// What this is for. A face that lies on a cylinder cannot be meshed from its vertices alone: the
// boundary it is cut with needs points along the curved edges between those vertices. sample_edges
// walks a body's edges once and returns, per edge, the points that run along it from its start
// vertex to its end vertex — a line as its two ends, a circle or ellipse as n + 1 points at even
// parameter steps. The mesher for bodies with cylinders (T-138) builds every face's boundary from
// these lists, which is what tessellates the §0 bracket and exports it as STL (SPEC.md §13 M5; its
// slot corners and holes are cylinders — docs/algorithms/recess.md, T-131).
//
// Why edges are sampled once for the whole body. An edge is used by two faces, and each of them
// takes its boundary from the same list here, so the two sides of the edge get the very same points
// and the mesh comes out closed. Sampling per face would put a slightly different point on each side
// of every curved edge.
//
// Why the ends are the vertex points. The first and last points of an edge's list are the points of
// edge.v0 and edge.v1 themselves, never the curve evaluated at t0 and t1, so two edges meeting at a
// vertex share that vertex's point exactly and the chains of points close.
//
// Segment count. A curve edge is cut into n = arc_segments(t1 - t0, per_turn) segments, its
// parameter range in n equal steps, where per_turn is how many segments a full turn would be cut
// into and kSegmentsPerTurn is the default of that. The count is rounded up from
// sweep / 2*pi * per_turn less a margin of 1e-9, so a sweep that is a whole multiple of a step —
// a quarter turn at per_turn / 4 — keeps that count even when the subtraction that produced its
// sweep rounded up, giving the same points in every build (docs/decisions/D-004). The count is then
// clamped: 1 when it would be below 1, 1000000 when it would be above.
//
// Chord error. A circle of radius r whose full turn is cut into n parts lies within
// r (1 - cos(pi / n)) of the chords joining consecutive sample points: 0.12% of r at 64.
//
// Cost: O(total points). Thread safety: sample_edges only reads b, so concurrent calls on one const
// Body are safe.
//
// Only <cmath>, <cstddef>, <cstdint>, <vector>, cad/geom/circle.hpp, cad/math/point3.hpp,
// cad/topo/body.hpp and cad/topo/geometry.hpp.
#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "cad/geom/circle.hpp"
#include "cad/math/point3.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/geometry.hpp"

namespace cad::mesh {

// The default number of segments a full turn of a curve is cut into.
inline constexpr std::uint32_t kSegmentsPerTurn = 64;

// The number of segments a curve edge of parameter sweep `sweep` is cut into. `sweep` is t1 - t0 of
// that edge — radians for a circle or ellipse, the line's parameter difference for a line, which is
// never sampled. `per_turn` is how many segments a full turn would be cut into. Exactly:
// x = std::ceil(sweep / cad::geom::kTwoPi * static_cast<double>(per_turn) - 1e-9); the result is 1
// when !(x >= 1.0), which covers a zero, negative or NaN sweep, 1000000 when !(x <= 1e6), which
// covers an infinite sweep, and otherwise static_cast<std::uint32_t>(x). The 1e-9 keeps a quarter
// turn whose sweep was rounded up by a subtraction at exactly per_turn / 4.
inline std::uint32_t arc_segments(double sweep, std::uint32_t per_turn) noexcept {
  const double x = std::ceil(sweep / cad::geom::kTwoPi * static_cast<double>(per_turn) - 1e-9);
  if (!(x >= 1.0)) return 1;
  if (!(x <= 1e6)) return 1000000;
  return static_cast<std::uint32_t>(x);
}

// Every edge of `b` as the points along it, in the body's length unit. `out` has b.edges.size()
// entries and out[i] is empty for a dead edge. For a live edge e, with a the point of e.v0 and z the
// point of e.v1: a line or a curve of kind none gives {a, z}; any other kind gives n + 1 points,
// where n = arc_segments(e.t1 - e.t0, per_turn): a, then for j = 1 .. n - 1 curve_point(b, e.curve,
// e.t0 + (e.t1 - e.t0) * (static_cast<double>(j) / static_cast<double>(n))), then z. A closed circle
// has v0 and v1 as one vertex, so its first and last points are that vertex's point.
//
// The two ends are the vertex points themselves, never the curve evaluated at t0 and t1, so two
// edges meeting at a vertex share that point exactly. Precondition: for every live edge, e.v0 and
// e.v1 are in range and e.curve has kind none or is in range (cad::topo::in_range). Reads b only;
// cost O(total points).
inline std::vector<std::vector<cad::math::Point3>> sample_edges(const cad::topo::Body& b,
                                                                std::uint32_t per_turn) {
  std::vector<std::vector<cad::math::Point3>> out(b.edges.size());
  for (std::size_t i = 0; i < b.edges.size(); ++i) {
    const cad::topo::Edge& e = b.edges[i];
    if (!e.alive) continue;
    const cad::math::Point3 a = cad::topo::at(b, e.v0).point;
    const cad::math::Point3 z = cad::topo::at(b, e.v1).point;
    if (e.curve.kind == cad::topo::CurveKind::line || e.curve.kind == cad::topo::CurveKind::none) {
      out[i] = {a, z};
      continue;
    }
    const std::uint32_t n = arc_segments(e.t1 - e.t0, per_turn);
    std::vector<cad::math::Point3>& pts = out[i];
    pts.reserve(n + 1);
    pts.push_back(a);
    const double sweep = e.t1 - e.t0;
    for (std::uint32_t j = 1; j < n; ++j) {
      const double t = e.t0 + sweep * (static_cast<double>(j) / static_cast<double>(n));
      pts.push_back(cad::topo::curve_point(b, e.curve, t));
    }
    pts.push_back(z);
  }
  return out;
}

}  // namespace cad::mesh
