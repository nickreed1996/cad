// edge_ref.hpp — the lookup behind an edge reference (SPEC §3.1, D-027). An edge is written as the
// two faces it separates: `mount[1].bore & top_face.floor`. T-309 stores that as an Expr of kind
// Binary with op '&' and the two face references as its children; this file finds the edge they name.
//
// A side becomes a name by face_ref_text: format_expr(exprs, side) with every space character
// removed. Spaces are removed because `cable_slot.corner[+X + Y]` parses as an index whose argument
// is the sum +X + Y, while the name that face is stored under — what `cad names` prints — has no
// spaces in it. The comparison is by text: a face's name IS its identity (SPEC §3.1), so nothing
// about the face's position or index is consulted and a reference survives any edit that keeps the
// names.
//
// resolve_edge returns one of six outcomes (EdgeRefError): none for the single edge the reference
// names; not_edge for an expression that is not `a & b`; unknown_face for a side that is not the
// name of a live face; same_face for both sides naming one face; no_edge for two faces that share
// none; many_edges for more than one and no way to say which.
//
// The order the two sides are written in does not change which edge is found (D-027 item 2); face_a
// and face_b keep the order written so a message can quote the reference as the user wrote it.
//
// Cost: one pass over the names per side and one pass over the edges. Thread safety: reads its
// arguments only.
#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

#include "cad/lang/ast.hpp"
#include "cad/lang/expr_format.hpp"
#include "cad/topo/body.hpp"

namespace cad::model {

// Why resolve_edge found no single edge. none on success.
// not_edge, same_face, no_edge and many_edges report expr = the whole expression; unknown_face
// reports expr = the side that failed, the left one checked first. many_edges also reports edge =
// the first of them so a caller can say where; it must not be used silently.
enum class EdgeRefError : std::uint8_t {
  none,
  not_edge,
  unknown_face,
  same_face,
  no_edge,
  many_edges,
};

// The outcome of resolving one edge reference.
struct EdgeRef {
  EdgeRefError error = EdgeRefError::none;  // why it failed, none on success
  cad::lang::ExprId expr = 0;               // see EdgeRefError; the expression itself on success
  std::uint32_t face_a = 0;                 // the face the left side names (index into names / faces)
  std::uint32_t face_b = 0;                 // the face the right side names
  cad::topo::EdgeId edge{};                 // the edge between them; invalid unless one was found
};

// The text of a face reference as a face's name is spelled: format_expr(exprs, id) with every space
// character (' ') removed. `cable_slot.corner[+X + Y]` parses as an index whose argument is the sum
// +X + Y; the face's name has no spaces.
inline std::string face_ref_text(const std::vector<cad::lang::Expr>& exprs, cad::lang::ExprId id) {
  const std::string spaced = cad::lang::format_expr(exprs, id);
  std::string text;
  text.reserve(spaced.size());
  for (const char c : spaced) {
    if (c != ' ') {
      text.push_back(c);
    }
  }
  return text;
}

// Find the edge that the edge reference `id` names in `body`.
// In: exprs, the tree that holds the reference; id, a node of it; names, where names[f] is the name
// of face f of body (as `cad names` prints them; PartState::names); body, the built part.
// Out: an EdgeRef, in this order —
//   1. not_edge (expr = id) unless exprs[id] is a Binary node whose op is '&'.
//   2. For the left child, then the right: the face is the FIRST index f, with f < names.size() and
//      f < body.faces.size(), whose face is alive and whose name equals face_ref_text of that child
//      exactly. None: unknown_face with expr = that child.
//   3. same_face (expr = id) if both sides found the same index.
//   4. The edges in index order, skipping the ones that are not alive. An edge is between the two
//      faces when the faces of its two coedges' loops — at(body, at(body, c).loop).face.index for
//      c = edge.coedge and for c's partner — are the two indices, either way round.
//   5. None found: no_edge (expr = id).
//   6. Otherwise face_a and face_b are the two sides' indices in the order written, edge the first
//      found, expr = id, and error many_edges if there was more than one, else none.
// On not_edge, unknown_face, same_face and no_edge the other fields stay default: face_a = face_b =
// 0 and an invalid edge.
// Guards, for input a built part does not produce: an id or a child id outside exprs, and a node
// whose children are fewer than two, are answered as not_edge (expr = id) or unknown_face (expr =
// that child). An edge whose own coedge, or that coedge's partner, does not lead to a face of this
// body cannot be matched and is skipped — the seam of a cylinder has the same face on both sides,
// which is why same_face is answered before any edge is looked at.
// Reads its arguments only.
inline EdgeRef resolve_edge(const std::vector<cad::lang::Expr>& exprs, cad::lang::ExprId id,
                            std::span<const std::string> names, const cad::topo::Body& body) {
  EdgeRef fail;
  if (id >= exprs.size()) {
    fail.error = EdgeRefError::not_edge;
    fail.expr = id;
    return fail;
  }
  const cad::lang::Expr& node = exprs[id];
  if (node.kind != cad::lang::ExprKind::Binary || node.op != '&' || node.children.size() < 2) {
    fail.error = EdgeRefError::not_edge;
    fail.expr = id;
    return fail;
  }

  // The face a side names, or false when no live face carries that name.
  const auto find_face = [&exprs, &names, &body](cad::lang::ExprId side, std::uint32_t& found) {
    if (side >= exprs.size()) {
      return false;
    }
    const std::string text = face_ref_text(exprs, side);
    for (std::size_t f = 0; f < names.size() && f < body.faces.size(); ++f) {
      if (body.faces[f].alive && names[f] == text) {
        found = static_cast<std::uint32_t>(f);
        return true;
      }
    }
    return false;
  };

  std::uint32_t left_face = 0;
  std::uint32_t right_face = 0;
  const cad::lang::ExprId left = node.children[0];
  const cad::lang::ExprId right = node.children[1];
  if (!find_face(left, left_face)) {
    fail.error = EdgeRefError::unknown_face;
    fail.expr = left;
    return fail;
  }
  if (!find_face(right, right_face)) {
    fail.error = EdgeRefError::unknown_face;
    fail.expr = right;
    return fail;
  }
  if (left_face == right_face) {
    fail.error = EdgeRefError::same_face;
    fail.expr = id;
    return fail;
  }

  // The face a coedge's loop belongs to, or kInvalidIndex when it leads nowhere in this body.
  const auto face_of = [&body](cad::topo::CoedgeId c) {
    if (!c.valid() || static_cast<std::size_t>(c.index) >= body.coedges.size()) {
      return cad::topo::kInvalidIndex;
    }
    const cad::topo::LoopId loop = cad::topo::at(body, c).loop;
    if (!loop.valid() || static_cast<std::size_t>(loop.index) >= body.loops.size()) {
      return cad::topo::kInvalidIndex;
    }
    const cad::topo::FaceId face = cad::topo::at(body, loop).face;
    if (!face.valid() || static_cast<std::size_t>(face.index) >= body.faces.size()) {
      return cad::topo::kInvalidIndex;
    }
    return face.index;
  };

  std::uint32_t count = 0;
  std::uint32_t first_edge = 0;
  for (std::size_t e = 0; e < body.edges.size(); ++e) {
    if (!body.edges[e].alive) {
      continue;
    }
    const cad::topo::CoedgeId coedge = body.edges[e].coedge;
    const std::uint32_t face_1 = face_of(coedge);
    if (face_1 == cad::topo::kInvalidIndex) {
      continue;
    }
    const std::uint32_t face_2 = face_of(cad::topo::at(body, coedge).partner);
    if (face_2 == cad::topo::kInvalidIndex) {
      continue;
    }
    const bool between = (face_1 == left_face && face_2 == right_face) ||
                         (face_1 == right_face && face_2 == left_face);
    if (!between) {
      continue;
    }
    if (count == 0) {
      first_edge = static_cast<std::uint32_t>(e);
    }
    ++count;
  }
  if (count == 0) {
    fail.error = EdgeRefError::no_edge;
    fail.expr = id;
    return fail;
  }

  EdgeRef found;
  found.error = (count > 1) ? EdgeRefError::many_edges : EdgeRefError::none;
  found.expr = id;
  found.face_a = left_face;
  found.face_b = right_face;
  found.edge = cad::topo::make_handle<cad::topo::EdgeTag>(first_edge);
  return found;
}

}  // namespace cad::model
