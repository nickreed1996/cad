// validate_geometry.hpp — the geometric half of the B-rep validity checker: checks G4 (kinds) and
// G1 (range) (T-071).
//
// What it is for. validate.hpp checks the topology and never reads a surface or a curve; this header
// checks the geometry of a body whose topology may still be wrong. Every modeling operation's tests
// run check_topology on the body it produced and then check_geometry, so a broken reference or a bad
// parameter range is caught where it is made. The rules are in
// docs/algorithms/brep-validity-and-euler.md, section "Geometric checks"; G2 (ends) and G3 (on face)
// come in a later task and append to this header.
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
// Order of the result: by check, then faces before edges for G4, then ascending index within a kind.
// Each (code, kind, index) appears at most once — G4 reports a face or edge once however many fields
// are wrong, G1 an edge once however many faults its range has. A valid body gives an empty list.
//
// Why check_geometry needs no topological check first: G4 and G1 read only each live face and edge
// record and compare handles, never follow one, so a body that fails T1 is checked the same way.
//
// Complexity: one pass over the faces and two over the edges, O(F + E) with no allocation beyond the
// result. Thread safety: reads the body only, so concurrent checks of the same body are safe.
//
// The includes are <cmath>, <cstdint> and <vector>, cad/geom/circle.hpp for cad::geom::kTwoPi,
// cad/topo/body.hpp, cad/topo/geometry.hpp for in_range and cad/topo/validate.hpp for Defect.
#pragma once

#include <cmath>
#include <cstdint>
#include <vector>

#include "cad/geom/circle.hpp"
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
    bool bad = !(std::isfinite(e.t0) && std::isfinite(e.t1) && e.t0 < e.t1);
    if (!bad && e.v0 == e.v1 &&
        (e.curve.kind == CurveKind::circle || e.curve.kind == CurveKind::ellipse)) {
      const double s = e.t0 + cad::geom::kTwoPi;
      bad = (e.t1 < s || s < e.t1);
    }
    if (bad)
      out.push_back(Defect{DefectCode::range, EntityKind::edge, static_cast<std::uint32_t>(i)});
  }
}

// The geometric checks: the empty list, then check_kinds, then check_range, in that order. Does not
// run the topological checks — call check_topology first. G2 and G3 will be appended by a later
// task. Reads only.
inline std::vector<Defect> check_geometry(const Body& b) {
  std::vector<Defect> out;
  check_kinds(b, out);
  check_range(b, out);
  return out;
}

}  // namespace cad::topo
