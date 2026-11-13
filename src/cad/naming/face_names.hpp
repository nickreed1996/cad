// face_names.hpp — the naming module's first header: the names of a body's faces after one boolean
// op, and which faces of a body share an edge.
//
// What the naming module is for. Every face, edge and vertex of a model gets a stable, readable name
// built from the operation that generated it (SPEC §3), and SPEC §8.1.2 makes that name come from the
// history record a kernel operation returns with its result rather than from a reconstruction
// afterwards. docs/algorithms/naming.md is the design note; this header is its "Phase 1 tasks" item 1
// and the adjacency of item 2.
//
// The carry rule, and why it is all generated names need. Every operation is a boolean with a tool,
// and boolean_op (T-117) records the source of every face of its result, so carrying the names
// through that record is enough: a face that came from the body before the op (which 0) keeps that
// face's name, and a face that came from the tool (which 1) gets the full name the op gives that tool
// face (`top_face.floor`, `cable_slot.wall[+X]`) — naming.md "Where names come from". SPEC §3.1.1
// requires an operation to document the roles of every face it can generate, so a tool face with no
// name is an error rather than a face left unnamed: a face with no role would have no name.
//
// Why FaceOrigin and not the FaceSource of ops. naming is rank 4 and ops rank 5
// (docs/architecture.md), and a module includes only lower-ranked modules, so this header defines the
// same plain record itself and the build (a later model task) copies one into the other.
//
// Why duplicates are allowed. Several faces of the result can carry the same name: the pieces a split
// face breaks into all come from that one source face. A later step tells them apart (SPEC §3.2,
// naming.md "Splits"), so carry_names only carries.
//
// What face_neighbours is for. That split rule names a piece by the neighbours it gained, so each
// piece needs the faces it shares an edge with. An edge whose two coedges are both on the same face —
// a seam or a dangling edge — separates no two faces and adds nothing, and a face is never its own
// neighbour.
//
// Cost: carry_names is O(faces + total name length), face_neighbours O(E + F log F). Both read their
// inputs only and keep no state, so they are safe to call concurrently. Output order is by face and
// edge index and neither uses floating point, so the same input gives the same result in every build
// (docs/decisions/D-004).
#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

#include "cad/topo/body.hpp"

namespace cad::naming {

// Where a face of an op's result came from: which 0 the body before the op, which 1 the op's tool;
// face the index of the source face in that body.
struct FaceOrigin {
  std::uint8_t which = 0;
  std::uint32_t face = 0;
};

// Why carry_names failed. none on success.
enum class CarryError : std::uint8_t {
  none,
  bad_which,
  old_face,
  tool_face,
  no_role,
};

// On success error == none, names[f] the name of face f of the result, face 0. On failure names is
// empty and face is the first face of the result with the error.
struct CarryResult {
  CarryError error = CarryError::none;
  std::vector<std::string> names;
  std::uint32_t face = 0;
};

// The names of the faces of one op's result, from the names of the faces before the op and the source
// of each new face.
// In: old_names[f] the name of face f of the body before the op; origins[f] the source of face f of
// the result, in the result's face order; tool_names[f] the name the op gives face f of its tool, empty
// for a tool face the op gives no name.
// Out: for f = 0, 1, ... in order, with o = origins[f]:
//   o.which == 0: old_face unless o.face < old_names.size(); names[f] = old_names[o.face].
//   o.which == 1: tool_face unless o.face < tool_names.size(); no_role if tool_names[o.face] is
//                 empty; names[f] = tool_names[o.face].
//   otherwise:    bad_which.
// The first failure ends the call: names is then empty and face is that f. Names are copied as they
// are, so several faces may get the same name (the pieces of a split face; a later task tells them
// apart). An empty origins gives an empty names and no error. Cost: O(faces + total name length).
// Reads its inputs only, so it is safe to call concurrently.
inline CarryResult carry_names(std::span<const std::string> old_names, std::span<const FaceOrigin> origins,
                               std::span<const std::string> tool_names) {
  CarryResult result;
  result.names.reserve(origins.size());
  for (std::size_t f = 0; f < origins.size(); ++f) {
    const FaceOrigin& o = origins[f];
    if (o.which == 0) {
      if (o.face >= old_names.size()) {
        result.error = CarryError::old_face;
        result.face = static_cast<std::uint32_t>(f);
        result.names.clear();
        return result;
      }
      result.names.push_back(old_names[o.face]);
    } else if (o.which == 1) {
      if (o.face >= tool_names.size()) {
        result.error = CarryError::tool_face;
        result.face = static_cast<std::uint32_t>(f);
        result.names.clear();
        return result;
      }
      if (tool_names[o.face].empty()) {
        result.error = CarryError::no_role;
        result.face = static_cast<std::uint32_t>(f);
        result.names.clear();
        return result;
      }
      result.names.push_back(tool_names[o.face]);
    } else {
      result.error = CarryError::bad_which;
      result.face = static_cast<std::uint32_t>(f);
      result.names.clear();
      return result;
    }
  }
  return result;
}

// For each face index f of a body, the indices of the other faces that share a live edge with it,
// ascending, each once.
// In: body, live or not — the result always has body.faces.size() entries, one per face slot. For each
// live edge e in index order: c = body.coedges[e.coedge.index] and p = body.coedges[c.partner.index]
// are its two coedges, a and b the faces of their loops; if a != b then b is added to a's list and a to
// b's, and each list is then sorted with repeats removed. An edge with both coedges on one face (a seam
// or a dangling edge) adds nothing, and a face is never its own neighbour.
// Precondition: every live edge's coedge, that coedge's partner and both their loops index into body
// (check_topology empty). Cost: O(E + F log F). Reads its input only, so it is safe to call
// concurrently.
inline std::vector<std::vector<std::uint32_t>> face_neighbours(const cad::topo::Body& body) {
  std::vector<std::vector<std::uint32_t>> result(body.faces.size());
  for (const cad::topo::Edge& e : body.edges) {
    if (!e.alive) {
      continue;
    }
    const cad::topo::Coedge& c = body.coedges[e.coedge.index];
    const cad::topo::Coedge& p = body.coedges[c.partner.index];
    const std::uint32_t a = body.loops[c.loop.index].face.index;
    const std::uint32_t b = body.loops[p.loop.index].face.index;
    if (a == b) {
      continue;
    }
    result[a].push_back(b);
    result[b].push_back(a);
  }
  for (std::vector<std::uint32_t>& n : result) {
    std::sort(n.begin(), n.end());
    n.erase(std::unique(n.begin(), n.end()), n.end());
  }
  return result;
}

}  // namespace cad::naming
