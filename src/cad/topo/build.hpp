// build.hpp — build_body: the topology of a closed body given as rings of vertex indices (T-108).
//
// What this is for. Step 1 of the boolean design (docs/algorithms/booleans.md, "Phase 1 data and
// tasks"): a boolean selects pieces of faces and rebuilds the result from rings over a point table
// with this builder. It also turns a closed triangle mesh into a body: one face per triangle, the
// mesh's points as the table. Topology only — surfaces and curves are left `none`, and the caller
// adds geometry (cad::topo::add_surface, cad::topo::add_curve).
//
// The input. `points` is the vertex table; `faces[f].rings[r]` is one closed ring of indices into
// it, cyclic: edge k runs from ring[k] to ring[(k + 1) % ring.size()]. rings[0] is a face's outer
// ring and the rest are its holes. Rings run anticlockwise about the face's outward normal for the
// outer ring and clockwise for holes, the convention of cad/topo/body.hpp; build_body has no
// geometry and does not check it.
//
// Why edges are matched by vertex index. Two ring uses are the same edge exactly when they use the
// same pair of indices, never because their endpoints coincide in space: the boolean design hands
// out one id per intersection point and shares it between both operands, so pieces that must meet
// already carry the same indices and fit exactly. Matching coordinates instead would need a
// tolerance and could merge or split an edge depending on it (AGENTS.md rule 4).
//
// The checks, in this order, so one input gives one reported reason and the same reason in every
// build (docs/decisions/D-004): tolerance, faces not empty, then per face and ring the ring checks
// (no ring, too short, out-of-range index, repeated index), then the edge uses (a directed edge used
// twice, an edge used only once), then an unused point, then faces not connected through shared
// edges. The first failure is returned as a BuildError naming the face, ring, edge or point, with an
// empty Body; nothing partial is handed back.
//
// Creation order is fixed (docs/decisions/D-009): vertices in point order, then lump 0 and shell 0,
// then faces in input order, each face's loops in ring order, each loop's coedges in ring order, and
// each edge at its first use. Entity index is creation order and the `next` chains follow it, so the
// same input gives a bit-identical body whatever the allocator.
//
// What is not checked, and why. Nothing geometric: no coordinates are read, so a body can pass with
// faces that coincide or fold. Vertex manifoldness and the Euler formula are check_topology's
// (cad/topo/validate.hpp): faces that pass here can still be invalid there, e.g. two cones of faces
// touching at one vertex. Callers that need a valid body run check_topology on the result.
//
// Cost: O(U log U) for U ring uses (the two edge maps), plus O(n^2) per ring for the repeated index
// check. Thread safety: builds a new Body and reads its arguments; no shared state, so calls may run
// concurrently. Not noexcept: the body and the maps allocate.
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <map>
#include <utility>
#include <vector>

#include "cad/math/point3.hpp"
#include "cad/topo/body.hpp"

namespace cad::topo {

// One face for build_body: its rings of vertex indices. rings[0] is the outer ring, the others are
// holes. Each ring is cyclic: edge k runs from ring[k] to ring[(k + 1) % ring.size()]. Rings run
// anticlockwise about the face's outward normal for the outer ring and clockwise for holes (the
// convention of cad/topo/body.hpp); build_body does not check that (it has no geometry).
struct FaceRings {
  std::vector<std::vector<std::uint32_t>> rings;
};

// Why build_body refused its input, in the order the checks run. none on success.
enum class BuildError : std::uint8_t {
  none,
  bad_tolerance,   // !(std::isfinite(tol) && tol > 0.0)
  no_faces,        // faces is empty
  no_rings,        // faces[face].rings is empty
  short_ring,      // a ring has fewer than 3 indices
  bad_index,       // an index >= points.size() (point = that index)
  repeated_vertex, // an index appears twice in one ring (point = that index)
  same_direction,  // a directed edge a -> b is used by two rings (edge = {a, b}, at the second use)
  unpaired,        // an edge is used only once (edge = {a, b} as that one use runs)
  unused_point,    // a point no ring uses (point = its index)
  not_connected,   // the faces do not form one piece through shared edges (face = the first not reached)
};

// The result. On success error == none and body is the body; otherwise body is an empty Body and
// face, ring, edge and point say where (each 0 / {0, 0} unless the error's comment above uses it;
// face and ring are set for no_rings (ring 0), short_ring, bad_index, repeated_vertex,
// same_direction and unpaired; face alone for not_connected).
struct BodyBuild {
  BuildError error = BuildError::none;
  Body body;
  std::uint32_t face = 0;
  std::uint32_t ring = 0;
  std::array<std::uint32_t, 2> edge{0, 0};
  std::uint32_t point = 0;
};

// A body with one lump and one shell whose faces are `faces`, over the vertices `points`.
// Checks, in this order, the first failure returned:
//   1. bad_tolerance; 2. no_faces;
//   3. for each face f in order, each ring r in order: no_rings (f has no ring), short_ring, then
//      bad_index for the first index in ring order that is out of range, then repeated_vertex: the
//      first index i in ring order equal to an earlier index j < i of the same ring (point = it);
//   4. edges, scanning every use (face f, ring r, k = 0 .. n-1, directed edge a = ring[k] ->
//      b = ring[(k+1) % n]) in that order: a directed edge seen before is same_direction at this use;
//      after the scan, for each undirected edge in order of first use, one with a single use is
//      unpaired (reported as that use: its face, ring and {a, b});
//   5. unused_point: the smallest point index no ring uses;
//   6. not_connected: faces are connected when they share an edge; every face must be reachable from
//      face 0; the smallest unreachable face index is reported.
// (So after step 4 every undirected edge is used exactly twice, once in each direction.)
// The body, built in this order (D-009: creation order is entity order):
//   - one vertex per point, in point order: point, tol = tol, alive.
//   - lump 0 (first_shell = shell 0), shell 0 (lump = lump 0, first_face = face 0); body.first_lump =
//     lump 0; body.tol = tol.
//   - for each face f in order: face f (shell 0, surface none, reversed false; next = face f+1, invalid
//     for the last). For each ring r in order: a loop (face f; first = its first coedge; vertex
//     invalid; next = the face's next loop, invalid for the last); face.first_loop = the loop of ring 0.
//     For each k = 0 .. n-1: a coedge (loop; next = the coedge of k+1, prev = the coedge of k-1, both
//     mod n within the ring). If its undirected edge has no edge yet, a new edge is added: v0 = a,
//     v1 = b, coedge = this coedge, tol = tol, curve none, t0 = t1 = 0; the coedge has reversed =
//     false. Otherwise it uses that edge with reversed = true, and it and the edge's first coedge
//     become each other's partner.
// Topology only: surfaces and curves are left none; the caller adds geometry. build_body does not
// check that vertices are manifold or the Euler formula; a body that passes these checks can still
// have check_topology defects (e.g. two cones of faces touching at one vertex), so callers that need
// a valid body run check_topology.
// Cost: O(U log U) for U ring uses (the edge maps), plus O(n^2) per ring for repeated_vertex.
// Not noexcept: allocates.
inline BodyBuild build_body(const std::vector<cad::math::Point3>& points,
                            const std::vector<FaceRings>& faces, double tol);

// --- Implementation -----------------------------------------------------------------------------
//
// Kept in one header-only inline definition so a caller pays nothing for the two maps it does not
// reach: a failed build stops before the maps and before the body is touched.

inline BodyBuild build_body(const std::vector<cad::math::Point3>& points,
                            const std::vector<FaceRings>& faces, double tol) {
  // The failure value: an empty Body plus where the check stopped. `fail` is the only way a check
  // returns, so a refused input never carries part of a body.
  const auto fail = [](BuildError err, std::uint32_t f, std::uint32_t r,
                       std::array<std::uint32_t, 2> ed, std::uint32_t p) -> BodyBuild {
    BodyBuild bad;
    bad.error = err;
    bad.face = f;
    bad.ring = r;
    bad.edge = ed;
    bad.point = p;
    return bad;
  };

  // 1 and 2: the tolerance and a non-empty face list.
  if (!(std::isfinite(tol) && tol > 0.0)) {
    return fail(BuildError::bad_tolerance, 0, 0, {0, 0}, 0);
  }
  if (faces.empty()) {
    return fail(BuildError::no_faces, 0, 0, {0, 0}, 0);
  }

  // 3: every ring of every face, in face then ring order. A NaN in tol fails step 1 before any of
  // these run, so a failure below never depends on tol.
  for (std::size_t f = 0; f < faces.size(); ++f) {
    const std::uint32_t fi = static_cast<std::uint32_t>(f);
    if (faces[f].rings.empty()) {
      return fail(BuildError::no_rings, fi, 0, {0, 0}, 0);
    }
    for (std::size_t r = 0; r < faces[f].rings.size(); ++r) {
      const std::uint32_t ri = static_cast<std::uint32_t>(r);
      const std::vector<std::uint32_t>& ring = faces[f].rings[r];
      if (ring.size() < 3) {
        return fail(BuildError::short_ring, fi, ri, {0, 0}, 0);
      }
      for (const std::uint32_t v : ring) {
        if (static_cast<std::size_t>(v) >= points.size()) {
          return fail(BuildError::bad_index, fi, ri, {0, 0}, v);
        }
      }
      for (std::size_t i = 1; i < ring.size(); ++i) {
        for (std::size_t j = 0; j < i; ++j) {
          if (ring[i] == ring[j]) {
            return fail(BuildError::repeated_vertex, fi, ri, {0, 0}, ring[i]);
          }
        }
      }
    }
  }

  // 4: the edge uses, in (face, ring, k) order. A use is the directed pair {a, b}; its undirected
  // key is the pair sorted by index. `first_use` keeps, per undirected edge, its first use (for
  // unpaired) and how many uses it has.
  struct FirstUse {
    std::uint32_t seq = 0;     // position of this edge in order of first use
    std::uint32_t count = 0;   // uses seen, at most 2 once no directed edge repeats
    std::uint32_t face = 0;    // first use
    std::uint32_t ring = 0;    // first use
    std::array<std::uint32_t, 2> at{0, 0};  // {a, b} as the first use runs
    std::uint32_t other = 0;   // face of the second use
  };
  std::map<std::pair<std::uint32_t, std::uint32_t>, std::uint32_t> directed;
  std::map<std::pair<std::uint32_t, std::uint32_t>, FirstUse> first_use;
  std::vector<char> used(points.size(), 0);
  for (std::size_t f = 0; f < faces.size(); ++f) {
    const std::uint32_t fi = static_cast<std::uint32_t>(f);
    for (std::size_t r = 0; r < faces[f].rings.size(); ++r) {
      const std::uint32_t ri = static_cast<std::uint32_t>(r);
      const std::vector<std::uint32_t>& ring = faces[f].rings[r];
      const std::size_t n = ring.size();
      for (std::size_t k = 0; k < n; ++k) {
        const std::uint32_t a = ring[k];
        const std::uint32_t b = ring[(k + 1) % n];
        used[a] = 1;
        used[b] = 1;
        if (!directed.emplace(std::make_pair(a, b), 0).second) {
          return fail(BuildError::same_direction, fi, ri, {a, b}, 0);
        }
        const std::uint32_t lo = a < b ? a : b;
        const std::uint32_t hi = a < b ? b : a;
        const auto it = first_use.find(std::make_pair(lo, hi));
        if (it == first_use.end()) {
          FirstUse fresh;
          fresh.seq = static_cast<std::uint32_t>(first_use.size());
          fresh.count = 1;
          fresh.face = fi;
          fresh.ring = ri;
          fresh.at = {a, b};
          first_use.emplace(std::make_pair(lo, hi), fresh);
        } else {
          if (it->second.count == 1u) {
            it->second.other = fi;
          }
          ++it->second.count;
        }
      }
    }
  }
  // An edge with one use: the first such edge in order of first use, reported at that use. A use of
  // a pair is one of its two directions and both directions together are a repeat, so a count is 1
  // or 2 here.
  const FirstUse* lone = nullptr;
  for (const auto& kv : first_use) {
    if (kv.second.count == 1u && (lone == nullptr || kv.second.seq < lone->seq)) {
      lone = &kv.second;
    }
  }
  if (lone != nullptr) {
    return fail(BuildError::unpaired, lone->face, lone->ring, lone->at, 0);
  }

  // 5: the smallest point no ring uses.
  for (std::size_t p = 0; p < used.size(); ++p) {
    if (used[p] == 0) {
      return fail(BuildError::unused_point, 0, 0, {0, 0}, static_cast<std::uint32_t>(p));
    }
  }

  // 6: the faces must be one piece through shared edges. Faces merge into the component of the
  // edge they share; the smallest face not in face 0's component is reported.
  std::vector<std::uint32_t> parent(faces.size());
  for (std::size_t i = 0; i < parent.size(); ++i) {
    parent[i] = static_cast<std::uint32_t>(i);
  }
  const auto root = [&parent](std::uint32_t x) {
    std::uint32_t r = x;
    while (parent[r] != r) {
      r = parent[r];
    }
    return r;
  };
  for (const auto& kv : first_use) {
    const std::uint32_t ra = root(kv.second.face);
    const std::uint32_t rb = root(kv.second.other);
    if (ra != rb) {
      if (ra < rb) {
        parent[rb] = ra;
      } else {
        parent[ra] = rb;
      }
    }
  }
  const std::uint32_t root0 = root(0);
  for (std::size_t f = 1; f < faces.size(); ++f) {
    if (root(static_cast<std::uint32_t>(f)) != root0) {
      return fail(BuildError::not_connected, static_cast<std::uint32_t>(f), 0, {0, 0}, 0);
    }
  }

  // The body, in the fixed creation order. Vertices first, in point order, then the lump and shell,
  // then faces, their loops and their coedges; an edge is created at its first use.
  BodyBuild out;
  Body& b = out.body;
  b.tol = tol;
  for (const cad::math::Point3& p : points) {
    Vertex vr;
    vr.point = p;
    vr.tol = tol;
    add(b, vr);
  }
  Lump lump_rec;
  lump_rec.first_shell = ShellId{0};
  const LumpId lump = add(b, lump_rec);
  b.first_lump = lump;
  Shell shell_rec;
  shell_rec.lump = lump;
  shell_rec.first_face = FaceId{0};
  const ShellId shell = add(b, shell_rec);

  // Each undirected key maps to its edge and that edge's first coedge, the partner of the next use.
  struct EdgeOf {
    EdgeId edge{};
    CoedgeId first{};
  };
  std::map<std::pair<std::uint32_t, std::uint32_t>, EdgeOf> edge_of;
  for (std::size_t f = 0; f < faces.size(); ++f) {
    Face face_rec;
    face_rec.shell = shell;
    face_rec.next = (f + 1 < faces.size()) ? FaceId{static_cast<std::uint32_t>(f + 1)} : FaceId{};
    const FaceId fh = add(b, face_rec);
    LoopId prev_loop{};
    for (std::size_t r = 0; r < faces[f].rings.size(); ++r) {
      const std::vector<std::uint32_t>& ring = faces[f].rings[r];
      const std::size_t n = ring.size();
      const std::size_t base = b.coedges.size();
      Loop loop_rec;
      loop_rec.face = fh;
      const LoopId lh = add(b, loop_rec);
      if (r == 0) {
        at(b, fh).first_loop = lh;
      } else {
        at(b, prev_loop).next = lh;
      }
      prev_loop = lh;
      for (std::size_t k = 0; k < n; ++k) {
        const std::uint32_t a = ring[k];
        const std::uint32_t bnd = ring[(k + 1) % n];
        const std::uint32_t lo = a < bnd ? a : bnd;
        const std::uint32_t hi = a < bnd ? bnd : a;
        Coedge co;
        co.loop = lh;
        co.next = make_handle<CoedgeTag>(base + (k + 1) % n);
        co.prev = make_handle<CoedgeTag>(base + (k + n - 1) % n);
        const auto it = edge_of.find(std::make_pair(lo, hi));
        if (it == edge_of.end()) {
          const CoedgeId ch = add(b, co);
          Edge edge_rec;
          edge_rec.v0 = VertexId{a};
          edge_rec.v1 = VertexId{bnd};
          edge_rec.coedge = ch;
          edge_rec.tol = tol;
          const EdgeId eh = add(b, edge_rec);
          at(b, ch).edge = eh;
          edge_of.emplace(std::make_pair(lo, hi), EdgeOf{eh, ch});
        } else {
          co.edge = it->second.edge;
          co.reversed = true;
          co.partner = it->second.first;
          const CoedgeId ch = add(b, co);
          at(b, it->second.first).partner = ch;
        }
      }
      at(b, lh).first = make_handle<CoedgeTag>(base);
    }
  }
  return out;
}

}  // namespace cad::topo
