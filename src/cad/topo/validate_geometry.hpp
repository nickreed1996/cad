// validate_geometry.hpp — the geometric half of the B-rep validity checker: checks G4 (kinds),
// G1 (range), G2 (ends) and G3 (on face) (T-071, T-072, T-074).
//
// What it is for. validate.hpp checks the topology and never reads a surface or a curve; this header
// checks the geometry of a body whose topology may still be wrong. Every modeling operation's tests
// run check_topology on the body it produced and then check_geometry, so a broken reference or a bad
// parameter range is caught where it is made. The rules are in
// docs/algorithms/brep-validity-and-euler.md, section "Geometric checks".
//
// What G4 (kinds) checks and catches: every live face's SurfaceRef and every live edge's CurveRef
// names a slot this body has — in_range is false for kind none, for an index at or past the end of
// that kind's array, and for a kind byte that names no enumerator. It catches an edge an Euler
// operator left with no curve assigned, an index copied from another body, and a reference whose
// kind was never set.
//
// What G1 (range) checks and catches: every live edge's parameter range is finite and increasing
// (t0 < t1), and a closed edge (v0 == v1) on a circle or ellipse spans exactly one turn. It catches
// a t0 and t1 stored the same, a range written backwards, an unset range on a new edge, and a closed
// circular edge whose t1 came from a different formula.
//
// What G2 (ends) checks and catches: for every live edge whose curve is in range and whose range
// passed G1, the curve point at t0 lies within max(edge.tol, v0.tol) of vertex v0, and the curve
// point at t1 within max(edge.tol, v1.tol) of v1. It catches a vertex moved without its edges, an
// edge whose range was cut short, and swapped vertices.
//
// Why the tolerance is the larger of the edge's and the vertex's. A vertex is shared by the edges
// that meet at it, and those edges need not all be built to the same accuracy: the vertex must accept
// each edge's own error. An edge must equally accept a vertex an earlier step placed loosely, so it
// takes the vertex's tolerance when that is the larger. Each end is measured against its own
// vertex's tolerance: t1 against v1's, not v0's.
//
// Why the end test is inclusive and written !(d <= tol). A distance of exactly the tolerance is a
// pass, so a vertex placed exactly tol away is not a defect. The negated form is what makes a NaN a
// defect: a NaN vertex point or a NaN in the curve gives a NaN distance, a NaN compares false
// against the tolerance, and !(false) reports the edge.
//
// Why G4 runs first and G1 skips the edges G4 reports. An edge whose curve reference is out of range
// has no curve to measure its range on — reading that curve would index past the end of its array —
// and its bad reference is already a defect. So each problem comes out once: check_kinds before
// check_range, and an edge that fails G4 is never reported by G1.
//
// Why the closed-edge rule is exact. The operation that makes a closed edge writes t1 = t0 + kTwoPi,
// one fixed constant, and the check recomputes that same rounded sum and requires the same bits
// (written `t1 < s || s < t1`, since -Wfloat-equal forbids ==). No tolerance is involved because no
// measurement is: both sides are the same expression. The rule holds only after t0 < t1 passed, so an
// edge with t1 == t0 is one defect, not two. A closed edge on a line is not held to it; G2 is what
// catches its ends.
//
// Why G2 skips the edges G4 or G1 report. An edge with no curve in range has no point here to
// measure, and an edge whose range is not finite and increasing has ends no one agreed on; its bad
// reference or range is already a defect. detail::range_bad holds G1's test on a single edge so G2
// skips exactly the edges G1 reports, and each problem still comes out once.
//
// What G3 (on face) checks and catches: for every live edge whose curve is in range and whose range
// passed G1, sampled points of its curve lie within the edge's own tolerance of the surface of each of
// its two faces. It catches a face whose surface was moved or replaced without the edges on it, an
// edge given the wrong curve, and a curve that bulges off a face between its ends.
//
// Why the sample count and placement are fixed. The samples are the kOnFaceIntervals + 1 points
// t = t0 + (t1 - t0) * (j / kOnFaceIntervals) for j = 0 .. kOnFaceIntervals, and both the count and
// the formula are constants, not parameters. The defect list is part of every operation's
// reproducible result (D-004), so which points get measured is part of it too: another count samples
// other points and could flip an edge that only just leaves a face.
//
// Why both ends are among the samples. An end can be off a face's surface while its vertex sits
// exactly on the curve, and G2 never reads a face, so it passes such an edge. Interior samples are
// needed too: a circle or an ellipse can leave a face between two ends that lie on it. For a line on
// a plane the distance is linear in t and the ends would do, but one rule for every kind is simpler.
//
// What 8 intervals are and are not. Over a full turn the samples are 45 degrees apart, so G3 catches
// a construction error — a surface moved, a curve of the wrong radius — while a curve that leaves a
// face only between two adjacent samples passes. It is a test for mistakes, not a proof that every
// point of the edge is on the face.
//
// Why the tolerance is the edge's own. G3 measures an edge's curve against the surfaces of the faces
// it separates, and no vertex is involved, so neither the body's tolerance nor a vertex's is used;
// Edge::tol is what the record says about this curve's distance from those surfaces
// (cad/topo/body.hpp). As in G2 the test is written !(d <= tol), so a distance of exactly the edge's
// tolerance passes and a NaN distance is a defect; the tests put a NaN in a plane normal, a line
// direction and a cylinder radius.
//
// Why G3 skips the edges G4 or G1 report, and what it does about a face that fails G4. The same
// reasons as G2: no curve in range, or no range anyone agreed on. A face whose own surface reference
// fails G4 is skipped on its own — there is no surface here to measure against, and indexing past the
// end of that kind's array is undefined — while the edge is still checked against its other face, so
// an edge between one face with no surface and one moved face is still reported.
//
// Order of the result: G4, then G1, then G2, then G3; within G4 faces before edges; ascending index
// within a check and kind. Each (code, kind, index) appears at most once — G4 reports a face or edge
// once however many fields are wrong, G1 an edge once however many faults its range has, G2 an edge
// once however many of its ends are off, G3 an edge once however many samples or faces are off. A
// valid body gives an empty list.
//
// Precondition: b has no T1 defect. G4 and G1 read only each live face and edge record and compare
// handles, never follow one, but G2 follows each live edge's v0 and v1, and G3 its coedge, that
// coedge's partner, their loops and those loops' faces, all unchecked; on a body that fails T1 those
// may not name a live record. Call check_topology first.
//
// Complexity: one pass over the faces and four over the edges, O(F + E) with no allocation beyond the
// result; G2 evaluates two curve points for each edge it checks, G3 up to 2 × 9 curve evaluations and
// surface distances for each edge it samples (9 samples against each of its two faces, stopping at
// the first sample off). Thread safety: reads the body only, so concurrent checks of the same body
// are safe.
//
// The includes are <cmath>, <cstdint> and <vector>, cad/geom/circle.hpp for cad::geom::kTwoPi,
// cad/math/point3.hpp for cad::math::distance, cad/topo/body.hpp, cad/topo/geometry.hpp for
// in_range, curve_point and surface_distance and cad/topo/validate.hpp for Defect.
#pragma once

#include <cmath>
#include <cstdint>
#include <vector>

#include "cad/geom/circle.hpp"
#include "cad/math/point3.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/geometry.hpp"
#include "cad/topo/validate.hpp"

namespace cad::topo {

// Check G4: append Defect{kinds, face, i} for each live face i, ascending, whose surface reference is
// not in_range(b, face.surface), then Defect{kinds, edge, i} for each live edge i, ascending, whose
// curve reference is not in_range(b, edge.curve). A dead record is skipped. Appends nothing for a
// body whose every reference names a slot this body has; reads only.
inline void check_kinds(const Body& b, std::vector<Defect>& out) {
  for (std::size_t i = 0; i < b.faces.size(); ++i) {
    const Face& f = b.faces[i];
    if (!f.alive) continue;
    if (!in_range(b, f.surface))
      out.push_back(Defect{DefectCode::kinds, EntityKind::face, static_cast<std::uint32_t>(i)});
  }
  for (std::size_t i = 0; i < b.edges.size(); ++i) {
    const Edge& e = b.edges[i];
    if (!e.alive) continue;
    if (!in_range(b, e.curve))
      out.push_back(Defect{DefectCode::kinds, EntityKind::edge, static_cast<std::uint32_t>(i)});
  }
}

namespace detail {

// G1's test on one edge, moved out of check_range so G2 can skip the same edges: the range is bad
// when !(isfinite(t0) && isfinite(t1) && t0 < t1); an edge that passes that and is closed (v0 == v1)
// on a circle or an ellipse is bad when its t1 is not the exactly rounded t0 + cad::geom::kTwoPi.
// Precondition: in_range(b, e.curve) — the caller tests it, since only a curve this body has says
// which kind the closed-edge rule applies to. Reads only.
inline bool range_bad(const Edge& e) noexcept {
  bool bad = !(std::isfinite(e.t0) && std::isfinite(e.t1) && e.t0 < e.t1);
  if (!bad && e.v0 == e.v1 &&
      (e.curve.kind == CurveKind::circle || e.curve.kind == CurveKind::ellipse)) {
    const double s = e.t0 + cad::geom::kTwoPi;
    bad = (e.t1 < s || s < e.t1);
  }
  return bad;
}

}  // namespace detail

// Check G1: append Defect{range, edge, i} once for each live edge i, ascending, whose range is not
// finite and increasing — bad when !(isfinite(t0) && isfinite(t1) && t0 < t1) — or that is closed
// (v0 == v1) on a circle or an ellipse and stores a t1 other than t0 + cad::geom::kTwoPi. An edge
// whose curve is not in_range is skipped: it has no curve here and G4 already reported it. The
// comparison of a closed edge's span is exact (see the file header); a closed edge on a line is not
// held to it. Reads only.
inline void check_range(const Body& b, std::vector<Defect>& out) {
  for (std::size_t i = 0; i < b.edges.size(); ++i) {
    const Edge& e = b.edges[i];
    if (!e.alive) continue;
    if (!in_range(b, e.curve)) continue;
    if (detail::range_bad(e))
      out.push_back(Defect{DefectCode::range, EntityKind::edge, static_cast<std::uint32_t>(i)});
  }
}

// Check G2: append Defect{ends, edge, i} once for each live edge i, ascending, that passes G4 and G1
// — in_range(b, e.curve) and !detail::range_bad(e); an edge failing either is reported by that check
// only — whose curve point at t0 is more than max(e.tol, v0.tol) from vertex v0, or whose curve point
// at t1 is more than max(e.tol, v1.tol) from v1. In: b, the body, and out, appended to and not
// cleared. Each end is measured against its own vertex's tolerance, and the comparison is inclusive
// and written !(d <= tol), so a distance of exactly the tolerance passes and a NaN distance — a NaN
// vertex point or a NaN in the curve — is a defect. A dead edge is skipped. Precondition: b has no T1
// defect, since a live edge's v0 and v1 are followed unchecked. Reads only.
inline void check_ends(const Body& b, std::vector<Defect>& out) {
  for (std::size_t i = 0; i < b.edges.size(); ++i) {
    const Edge& e = b.edges[i];
    if (!e.alive) continue;
    if (!in_range(b, e.curve) || detail::range_bad(e)) continue;
    const Vertex& a = at(b, e.v0);
    const Vertex& z = at(b, e.v1);
    const double d0 = cad::math::distance(curve_point(b, e.curve, e.t0), a.point);
    const double d1 = cad::math::distance(curve_point(b, e.curve, e.t1), z.point);
    const double tol0 = (e.tol > a.tol ? e.tol : a.tol);
    const double tol1 = (e.tol > z.tol ? e.tol : z.tol);
    if (!(d0 <= tol0) || !(d1 <= tol1))
      out.push_back(Defect{DefectCode::ends, EntityKind::edge, static_cast<std::uint32_t>(i)});
  }
}

// The number of equal parameter intervals G3 samples an edge at: the samples are the
// kOnFaceIntervals + 1 points from t0 to t1 inclusive.
inline constexpr int kOnFaceIntervals = 8;

// Check G3: append Defect{on_face, edge, i} once for each live edge i, ascending, that passes G4 and
// G1 — in_range(b, e.curve) and !detail::range_bad(e); an edge failing either is reported by that
// check only — and whose curve leaves the surface of one of its two faces. The faces are
// at(b, at(b, at(b, e.coedge).loop).face) then the face of that coedge's partner's loop (the same
// face twice for a seam or a spur); a face whose surface is not in_range(b, surface) is skipped and
// the edge still checked against its other face. For each face kept, the 9 points
// t = e.t0 + (e.t1 - e.t0) * (j / kOnFaceIntervals) for j = 0 .. kOnFaceIntervals are measured with
// surface_distance(b, s, curve_point(b, e.curve, t)) against the edge's own tolerance e.tol — not the
// body's and not a vertex's — and the edge is bad when !(d <= e.tol) for any of them, so a distance
// of exactly e.tol passes and a NaN distance is a defect. Sampling stops at the first sample off. In:
// b, the body, and out, appended to and not cleared. A dead edge is skipped. Precondition: b has no
// T1 defect, since each live edge's coedge, its partner, their loops and their faces are followed
// unchecked. Reads only.
inline void check_on_face(const Body& b, std::vector<Defect>& out) {
  for (std::size_t i = 0; i < b.edges.size(); ++i) {
    const Edge& e = b.edges[i];
    if (!e.alive) continue;
    if (!in_range(b, e.curve) || detail::range_bad(e)) continue;
    const Coedge& c = at(b, e.coedge);
    const SurfaceRef surf[2] = {at(b, at(b, c.loop).face).surface,
                                at(b, at(b, at(b, c.partner).loop).face).surface};
    bool bad = false;
    for (int k = 0; k < 2 && !bad; ++k) {
      if (!in_range(b, surf[k])) continue;
      for (int j = 0; j <= kOnFaceIntervals; ++j) {
        const double t = e.t0 + (e.t1 - e.t0) * (static_cast<double>(j) /
                                                 static_cast<double>(kOnFaceIntervals));
        const double d = surface_distance(b, surf[k], curve_point(b, e.curve, t));
        if (!(d <= e.tol)) {
          bad = true;
          break;
        }
      }
    }
    if (bad)
      out.push_back(Defect{DefectCode::on_face, EntityKind::edge, static_cast<std::uint32_t>(i)});
  }
}

// The geometric checks: the empty list, then check_kinds, then check_range, then check_ends, then
// check_on_face, in that order. Does not run the topological checks — call check_topology first, and
// note this needs b to have no T1 defect, since check_ends follows each live edge's v0 and v1 and
// check_on_face its coedge, partner, loops and faces. Reads only.
inline std::vector<Defect> check_geometry(const Body& b) {
  std::vector<Defect> out;
  check_kinds(b, out);
  check_range(b, out);
  check_ends(b, out);
  check_on_face(b, out);
  return out;
}

}  // namespace cad::topo
