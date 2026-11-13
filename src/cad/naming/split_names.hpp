// split_names.hpp — the final names of one op's result faces: the rule that tells apart the pieces a
// split face breaks into (SPEC §3.2.1 canonical identity and §3.2.2 display order;
// docs/algorithms/naming.md "Splits").
//
// What this header adds to carry_names. carry_names (face_names.hpp) gives every face of a result the
// name of its source, so the pieces of one split face all arrive carrying the same name. split_names
// takes those carried names, where each face came from, and the face adjacency before and after the
// op, and returns one name per result face.
//
// The canonical rule (SPEC §3.2.1). A piece is named for the faces that bound it and did not bound its
// parent: `<name>{<gained>}`, the carried names of its neighbours in the new body that were not names
// of its parent's neighbours in the old body, sorted by byte order and without repeats. A slot cut
// right across a bracket's top splits `top_face.floor` into `top_face.floor{slot.wall[+X]}` and
// `top_face.floor{slot.wall[-X]}`: the two pieces gained different walls, so the names differ with no
// tie-breaking. A face whose neighbours all had names its parent's neighbours already had kept its
// name even though it lost part of itself — a strip removed from an edge or a hole cut in the middle
// was not split — which is why a name unique in the result is never touched.
//
// Why the names in the braces are the carried ones. A gained set is built from what carry_names gave
// the neighbours, never from the neighbours' own canonical names. No piece's braces depend on another
// piece already having been renamed, so the result does not depend on the order faces are named in
// (SPEC §3.2.1 "doesn't depend on the order fragments are produced in").
//
// Why a tool face gains all of its neighbours. A face that came from the tool had no neighbours before
// the op — it was not a face of the old body at all — so every neighbour it has in the result is one
// its parent did not have, and all of them count as gained. Its carried name is already the full role
// name the op gave that tool face; braces only appear when a second result face carries it too.
//
// The #n fallback (SPEC §3.2.2). Two pieces can gain the same set — a U-shaped face cut into three,
// where the two outer pieces each gain the same wall — and their canonical names are then still equal.
// Those pieces get `#1`, `#2`, ... in the order of detail::face_key. That key is the average of the
// start points of one loop's coedges, not the area centroid SPEC §3.2.2 proposes: it is a deterministic
// key that orders the pieces the same way every time, not a geometric reading anyone is asked to
// interpret, and the display aliases of §3.2.2 are not built here. SPEC §3's open questions ask whether
// the bounding-set rule stays stable when a piece changes which faces bound it; what is implemented
// here is the rule as written.
//
// Determinism (D-004). The gained names are sorted with std::sort on std::string, so byte order, and
// repeats are removed with std::unique; no hash table is involved, so no iteration order leaks into the
// result. The #n groups are taken in order of their lowest face index, and detail::face_key is built
// from + - / and dot alone, so its two coordinates are bit-identical in every build and the ordering
// comparison between them is reproducible.
//
// Cost: O(n^2) name comparisons plus the neighbour lists, for n result faces. Both functions read
// their inputs only and keep no state, so they are safe to call concurrently.
#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include "cad/geom/plane.hpp"
#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/naming/face_names.hpp"
#include "cad/topo/body.hpp"

namespace cad::naming {

namespace detail {

// The display key of planar face f (SPEC §3.2.2): m = the average of the start points of the coedges of
// its first loop (from loop.first along next until back at first; the start of a coedge is its edge's
// v0, or v1 when reversed), summed in that order in x, y and z and each sum divided by the count; then
// {dot(m - plane.origin, plane.x_dir), dot(m - plane.origin, plane.y_dir)} with the face's plane
// (body.planes[face.surface.index]).
// Precondition: f is a live planar face with a first loop of at least one coedge.
inline std::pair<double, double> face_key(const cad::topo::Body& body, std::uint32_t f) {
  const cad::topo::Face& face = body.faces[f];
  // The coedges of the first loop, from loop.first along next until back at first.
  const std::uint32_t first = body.loops[face.first_loop.index].first.index;
  double sx = 0.0, sy = 0.0, sz = 0.0;
  std::size_t count = 0;
  std::uint32_t c = first;
  do {
    const cad::topo::Coedge& co = body.coedges[c];
    const cad::topo::Edge& e = body.edges[co.edge.index];
    // The start of a coedge is its edge's v0, or v1 when reversed.
    const cad::math::Point3 p =
        co.reversed ? body.vertices[e.v1.index].point : body.vertices[e.v0.index].point;
    sx += p.x;
    sy += p.y;
    sz += p.z;
    ++count;
    c = body.coedges[c].next.index;
  } while (c != first);
  const double k = static_cast<double>(count);
  const cad::math::Point3 m{sx / k, sy / k, sz / k};
  const cad::geom::Plane& plane = body.planes[face.surface.index];
  const cad::math::Vec3 d = m - plane.origin;
  return {cad::math::dot(d, plane.x_dir), cad::math::dot(d, plane.y_dir)};
}

}  // namespace detail

// The final names of an op's result faces.
//   old_names, old_adj: the names and face_neighbours of the body before the op;
//   origins: where each result face came from (as given to carry_names);
//   body, base, adj: the result body, the names carry_names gave it, and its face_neighbours.
// Steps (n = base.size(); out starts as a copy of base):
//   1. A face f is shared when some other face g != f has base[g] == base[f].
//   2. For each shared f: before = { old_names[h] : h in old_adj[origins[f].face] } when
//      origins[f].which == 0, else empty. gained = { base[g] : g in adj[f] } minus before (as strings),
//      sorted by byte order (std::sort on std::string), repeats removed. out[f] = base[f] + "{" +
//      gained joined by ", " + "}" (so "{}" when nothing was gained).
//   3. Among the shared faces, for each group of two or more faces with the same out (taking groups in
//      order of their lowest face index): sort the group by (detail::face_key(body, f), f) with
//      std::pair's ordering, and append "#1", "#2", ... in that order.
//   Faces that are not shared keep base[f].
// Preconditions: sizes agree (origins, base and adj have n entries; old_adj has old_names.size()
// entries); origins[f].face indexes old_adj when which == 0; body's faces with a #-group are planar.
// Not checked: carry_names already checked origins.
// Cost: O(n^2) name comparisons plus the neighbour lists. Reads its inputs only.
inline std::vector<std::string> split_names(std::span<const std::string> old_names,
                                            const std::vector<std::vector<std::uint32_t>>& old_adj,
                                            std::span<const FaceOrigin> origins, const cad::topo::Body& body,
                                            std::span<const std::string> base,
                                            const std::vector<std::vector<std::uint32_t>>& adj) {
  const std::size_t n = base.size();
  std::vector<std::string> out(base.begin(), base.end());

  // Step 1: a face is shared when another face carries the same name.
  std::vector<char> shared(n, 0);
  for (std::size_t f = 0; f < n; ++f) {
    for (std::size_t g = 0; g < n; ++g) {
      if (g != f && base[g] == base[f]) {
        shared[f] = 1;
        break;
      }
    }
  }

  // Step 2: a shared face is named by the neighbour names it gained.
  for (std::size_t f = 0; f < n; ++f) {
    if (!shared[f]) {
      continue;
    }
    std::vector<std::string> gained;
    gained.reserve(adj[f].size());
    for (std::uint32_t g : adj[f]) {
      gained.push_back(base[g]);
    }
    std::sort(gained.begin(), gained.end());
    gained.erase(std::unique(gained.begin(), gained.end()), gained.end());
    if (origins[f].which == 0) {
      // The names its parent's neighbours had before the op are not gained.
      const std::vector<std::uint32_t>& parent = old_adj[origins[f].face];
      gained.erase(std::remove_if(gained.begin(), gained.end(),
                                  [&](const std::string& name) {
                                    for (std::uint32_t h : parent) {
                                      if (old_names[h] == name) {
                                        return true;
                                      }
                                    }
                                    return false;
                                  }),
                   gained.end());
    }
    std::string name = base[f];
    name += '{';
    for (std::size_t k = 0; k < gained.size(); ++k) {
      if (k != 0) {
        name += ", ";
      }
      name += gained[k];
    }
    name += '}';
    out[f] = std::move(name);
  }

  // Step 3: canonical names still equal get #1, #2, ... in face_key order.
  std::vector<char> grouped(n, 0);
  for (std::size_t f = 0; f < n; ++f) {
    if (!shared[f] || grouped[f]) {
      continue;
    }
    std::vector<std::pair<std::pair<double, double>, std::uint32_t>> keys;
    for (std::size_t g = f; g < n; ++g) {
      if (shared[g] && !grouped[g] && out[g] == out[f]) {
        grouped[g] = 1;
        keys.emplace_back(detail::face_key(body, static_cast<std::uint32_t>(g)),
                          static_cast<std::uint32_t>(g));
      }
    }
    if (keys.size() < 2) {
      continue;
    }
    std::sort(keys.begin(), keys.end());
    for (std::size_t k = 0; k < keys.size(); ++k) {
      out[keys[k].second] += "#" + std::to_string(k + 1);
    }
  }

  return out;
}

}  // namespace cad::naming
