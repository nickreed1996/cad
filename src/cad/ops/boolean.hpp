// boolean.hpp — `boolean_op`: the union, intersection or difference of two bodies with planar faces,
// as a new valid body (T-117, steps 5 and 6 of docs/algorithms/booleans.md "Method" and "Phase 1").
// Steps 5 (selection) and 6 (rebuild) pick the pieces that survive the operation and build them into a
// body, keeping for every output face the face of the operand it came from.
//
// The method in five lines (docs/algorithms/booleans.md "Method"); steps 1 to 4 live in the headers
// named on their line and are called here in that order:
//   1. intersection points — where an edge of one body crosses a face of the other:
//      cad/ops/boolean_points.hpp (T-113).
//   2. intersection segments — the segments where a face of a meets a face of b:
//      cad/ops/boolean_segments.hpp (T-114).
//   3. face splitting — every live face cut by the segments on it into pieces of global point ids:
//      cad/ops/boolean_pieces.hpp (T-115).
//   4. classification — inside or outside the other body, for every piece:
//      cad/ops/boolean_classify.hpp (T-116).
//   5. selection and rebuild — this file.
//
// Selection, and the reason for each entry:
//
//   op         piece of a kept when   piece of b kept when
//   unite      outside b              outside a
//   intersect  inside b               inside a
//   subtract   outside b              inside a, flipped
//
// The boundary of a unite b is the part of the two surfaces that lies outside the other solid: a piece
// the other body has swallowed is inside the union, not on its skin, so it goes. The boundary of the
// intersection is the part of each surface the other solid covers, so both inner pieces stay. The
// boundary of a subtract b is a's skin where b did not eat it — a's outside pieces — plus the walls of
// the cavity b carved out of a.
//
// Why b's pieces are flipped in subtract. Those cavity walls come from b, and the solid a - b lies on
// the opposite side of them from b, so their outward normal is the opposite of b's outward normal.
// Flipping a piece reverses every one of its rings — the outer ring then runs anticlockwise about the
// new outward normal and the holes clockwise, which is the ring convention the rebuilt face needs — and
// gives the face detail::flipped_plane of its source plane. Only faces of b in subtract are flipped.
//
// Why the vertex ids are compacted, and in ascending order. The kept rings still hold boolean_pieces'
// global ids (a's vertices, then b's, then the crossings), and dropping the pieces leaves ids that no
// kept ring uses, which build_body refuses with unused_point. So the ids that survive are sorted
// ascending and become vertices 0, 1, ... . Ascending order fixes the vertex order by the ids
// themselves, not by which face happened to reach an id first, so the same input gives the same body in
// every build (D-004).
//
// Why the geometry is copied from the source face and never refitted. A piece is a region of one face,
// cut in that face's plane frame and lifted back out of it, so all of its points lie on that face's
// plane by construction — the source plane already is the output face's plane, and refitting one would
// add rounding where there is none to fix. The flipped plane is exact for the same reason: it changes
// only signs. An edge of the result is straight, so it gets the line through its two vertices.
//
// What phase 1 refuses, and why. The operands must be in generic position — no vertex of one body on a
// face of the other, no edge-edge contact, no crossing on a face boundary, no coplanar pair
// (docs/algorithms/booleans.md "Phase 1"); steps 1 to 4 detect those and their errors are passed on
// (BooleanError points, segments, pieces, classify). The result must also be one connected shell:
// build_body's not_connected is reported as build, so a subtract b with b strictly inside a (whose
// cavity would be a second shell) and a result in several pieces are errors, not bodies.
//
// The history record. source[f] records which face of a (which 0) or of b (which 1) output face f came
// from and whether it was flipped: the record SPEC §8.1.2 asks for, from which `naming` derives names
// such as cable_slot.floor.
//
// The order is part of the result (D-004): faces in selection order, vertices in ascending global id,
// edges in build_body's order.
//
// Cost: the sum of steps 1 to 4 plus O(P) for the rebuild, for P points in boolean_pieces' global
// table.
//
// Thread safety: reads a, b and op only, so concurrent calls on one pair of const bodies are safe.
//
// Only <algorithm>, <cmath>, <cstddef>, <cstdint>, <optional>, <vector>, "cad/geom/line.hpp",
// "cad/geom/plane.hpp", "cad/math/point3.hpp", "cad/math/vec3.hpp", "cad/ops/boolean_classify.hpp",
// "cad/ops/boolean_pieces.hpp", "cad/ops/boolean_points.hpp", "cad/ops/boolean_segments.hpp",
// "cad/topo/body.hpp" and "cad/topo/build.hpp".
#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "cad/geom/line.hpp"
#include "cad/geom/plane.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/ops/boolean_classify.hpp"
#include "cad/ops/boolean_pieces.hpp"
#include "cad/ops/boolean_points.hpp"
#include "cad/ops/boolean_segments.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/build.hpp"

namespace cad::ops {

// The operation: a unite b, a intersect b, a subtract b.
enum class BooleanOp : std::uint8_t { unite, intersect, subtract };

// Why boolean_op stopped. none on success; points .. classify pass on the error of that step (in the
// field of the same name), build passes on build_body's error.
enum class BooleanError : std::uint8_t {
  none,
  bad_tolerance,  // !(std::isfinite(tol) && tol > 0.0)
  points,         // boolean_points failed: points, which, edge, face are its error, which, edge, face
  segments,       // boolean_segments failed: segments is its error, face its fa
  pieces,         // boolean_pieces failed: pieces, which, edge, face are its error, which, edge, face
  classify,       // classify_pieces failed: classify, which, face are its error, which, face
  build,          // build_body refused the selected pieces: build is its error (e.g. no_faces when
                  // nothing is selected, not_connected when the result is in several pieces)
  short_edge,     // line_through(v0, v1, 0.0) failed for an edge of the result (edge)
};

// Where an output face came from: face `face` of a (which 0) or b (which 1); flipped when its outward
// normal is the opposite of its source's (the faces of b in subtract).
struct FaceSource {
  std::uint8_t which = 0;
  cad::topo::FaceId face{};
  bool flipped = false;
};

// On success error == none, body is the result and source[f] the source of its face f. Otherwise body is
// an empty Body, source is empty, and the other fields say why (see BooleanError).
struct BooleanResult {
  BooleanError error = BooleanError::none;
  cad::topo::Body body;
  std::vector<FaceSource> source;
  PointsError points = PointsError::none;
  SegmentsError segments = SegmentsError::none;
  PiecesError pieces = PiecesError::none;
  ClassifyError classify = ClassifyError::none;
  cad::topo::BuildError build = cad::topo::BuildError::none;
  std::uint8_t which = 0;
  cad::topo::FaceId face{};
  cad::topo::EdgeId edge{};
};

namespace detail {

// Whether a piece of body `which` (0: a, 1: b) is kept: unite keeps !inside; intersect keeps inside;
// subtract keeps !inside for which 0 and inside for which 1.
inline bool keep_piece(BooleanOp op, std::uint8_t which, bool inside) noexcept {
  switch (op) {
  case BooleanOp::unite:
    return !inside;
  case BooleanOp::intersect:
    return inside;
  case BooleanOp::subtract:
    return which == 0 ? !inside : inside;
  }
  return false;
}

// p with its normal reversed: Plane{p.origin, p.x_dir, -p.y_dir, -p.normal}. Still right-handed
// (cross(x, -y) == -n) and exact: only signs change.
inline cad::geom::Plane flipped_plane(const cad::geom::Plane& p) noexcept {
  return cad::geom::Plane{p.origin, p.x_dir, -p.y_dir, -p.normal};
}

}  // namespace detail

// a op b, for two bodies with planar faces in generic position (booleans.md "Phase 1").
// Preconditions: a and b are valid (check_topology and check_geometry empty); every live face is planar.
// Steps:
//   1. bad_tolerance check.
//   2. pr = boolean_points(a, b); sr = boolean_segments(a, b, pr.crossings); pc = boolean_pieces(a, b,
//      pr.crossings, sr.segments); cr = classify_pieces(a, b, pc). The first that fails ends the call
//      with its error passed on (see BooleanError).
//   3. Selection: for each FacePieces pc.faces[i] in order, each piece k in order, kept when
//      detail::keep_piece(op, which, cr.inside[i][k]); flip = (op == subtract && which == 1). Its rings
//      (each ring reversed with std::reverse when flip) become the next face; its source is
//      FaceSource{which, face, flip}.
//   4. Points: the global ids used by the kept rings, in ascending id order, become vertices 0, 1, ...;
//      the rings are rewritten with the new ids; points[k] = pc.points[the k-th used id].
//   5. bb = build_body(points, faces, tol); an error is build with bb.error.
//   6. Geometry: face f gets add_surface(body, its source face's plane), or detail::flipped_plane of it
//      when flipped; reversed stays false. Each edge e in index order, p = v0's point, q = v1's point:
//      line_through(p, q, 0.0) (nullopt: short_edge with e), curve = add_curve(body, line), t0 = 0.0,
//      t1 = length(q - p). Note: add_surface and add_curve append to the body's geometry vectors; take a
//      fresh reference to an entity after calling them.
//   7. Return the body and the sources.
// Every error returns at once with an empty body and no sources. The order of faces (selection order),
// vertices (ascending id) and edges (build_body's) is part of the result (D-004).
// Phase 1 refuses results that are not one connected shell (build: not_connected), including a - b when
// b is strictly inside a (a cavity is a second shell) and results in several pieces.
// Cost: the sum of the four steps plus O(P) for the rebuild. Thread safety: reads a and b only.
inline BooleanResult boolean_op(const cad::topo::Body& a, const cad::topo::Body& b, BooleanOp op,
                                double tol) {
  BooleanResult res;

  // 1. the tolerance.
  if (!(std::isfinite(tol) && tol > 0.0)) {
    res.error = BooleanError::bad_tolerance;
    return res;
  }

  // 2. steps 1 to 4 of the method; the first failure is passed on.
  const PointsResult pr = boolean_points(a, b);
  if (pr.error != PointsError::none) {
    res.error = BooleanError::points;
    res.points = pr.error;
    res.which = pr.which;
    res.edge = pr.edge;
    res.face = pr.face;
    return res;
  }
  const SegmentsResult sr = boolean_segments(a, b, pr.crossings);
  if (sr.error != SegmentsError::none) {
    res.error = BooleanError::segments;
    res.segments = sr.error;
    res.face = sr.fa;
    return res;
  }
  const PiecesResult pc = boolean_pieces(a, b, pr.crossings, sr.segments);
  if (pc.error != PiecesError::none) {
    res.error = BooleanError::pieces;
    res.pieces = pc.error;
    res.which = pc.which;
    res.edge = pc.edge;
    res.face = pc.face;
    return res;
  }
  const ClassifyResult cr = classify_pieces(a, b, pc);
  if (cr.error != ClassifyError::none) {
    res.error = BooleanError::classify;
    res.classify = cr.error;
    res.which = cr.which;
    res.face = cr.face;
    return res;
  }

  // 3. selection, in face order and then piece order; a flipped piece has every ring reversed.
  std::vector<cad::topo::FaceRings> faces;
  for (std::size_t i = 0; i < pc.faces.size(); ++i) {
    const FacePieces& fp = pc.faces[i];
    const bool flip = (op == BooleanOp::subtract && fp.which == 1);
    for (std::size_t k = 0; k < fp.pieces.size(); ++k) {
      if (!detail::keep_piece(op, fp.which, cr.inside[i][k])) continue;
      cad::topo::FaceRings fr;
      fr.rings = fp.pieces[k].rings;
      if (flip) {
        for (std::vector<std::uint32_t>& r : fr.rings) std::reverse(r.begin(), r.end());
      }
      faces.push_back(std::move(fr));
      FaceSource src;
      src.which = fp.which;
      src.face = fp.face;
      src.flipped = flip;
      res.source.push_back(src);
    }
  }

  // 4. the used global ids, ascending, become vertices 0, 1, ... (build_body refuses an unused point).
  std::vector<std::uint32_t> used;
  for (const cad::topo::FaceRings& fr : faces) {
    for (const std::vector<std::uint32_t>& r : fr.rings) used.insert(used.end(), r.begin(), r.end());
  }
  std::sort(used.begin(), used.end());
  used.erase(std::unique(used.begin(), used.end()), used.end());
  std::vector<cad::math::Point3> points;
  points.reserve(used.size());
  for (const std::uint32_t id : used) points.push_back(pc.points[id]);
  for (cad::topo::FaceRings& fr : faces) {
    for (std::vector<std::uint32_t>& r : fr.rings) {
      for (std::uint32_t& id : r) {
        id = static_cast<std::uint32_t>(
            std::lower_bound(used.begin(), used.end(), id) - used.begin());
      }
    }
  }

  // 5. the topology.
  cad::topo::BodyBuild bb = cad::topo::build_body(points, faces, tol);
  if (bb.error != cad::topo::BuildError::none) {
    res.error = BooleanError::build;
    res.build = bb.error;
    res.source.clear();
    return res;
  }
  res.body = std::move(bb.body);

  // 6. geometry: the source face's plane for each face, a line for each edge. add_surface and add_curve
  // append to the geometry vectors, so the entity is written by index afterwards.
  for (std::size_t fi = 0; fi < res.body.faces.size(); ++fi) {
    const FaceSource& src = res.source[fi];
    const cad::topo::Body& x = src.which == 0 ? a : b;
    const cad::topo::Face& xf = x.faces[src.face.index];
    cad::geom::Plane pl = x.planes[xf.surface.index];
    if (src.flipped) pl = detail::flipped_plane(pl);
    const cad::topo::SurfaceRef sref = cad::topo::add_surface(res.body, pl);
    res.body.faces[fi].surface = sref;
  }
  for (std::size_t ei = 0; ei < res.body.edges.size(); ++ei) {
    const cad::math::Point3 p = res.body.vertices[res.body.edges[ei].v0.index].point;
    const cad::math::Point3 q = res.body.vertices[res.body.edges[ei].v1.index].point;
    const std::optional<cad::geom::Line> ln = cad::geom::line_through(p, q, 0.0);
    if (!ln) {
      res.error = BooleanError::short_edge;
      res.edge = cad::topo::make_handle<cad::topo::EdgeTag>(static_cast<std::uint32_t>(ei));
      res.body = cad::topo::Body{};
      res.source.clear();
      return res;
    }
    const double t1 = cad::math::length(q - p);
    const cad::topo::CurveRef cref = cad::topo::add_curve(res.body, *ln);
    res.body.edges[ei].curve = cref;
    res.body.edges[ei].t0 = 0.0;
    res.body.edges[ei].t1 = t1;
  }
  return res;
}

}  // namespace cad::ops
