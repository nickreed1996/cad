// Which statements an op block may hold: op_takes and unknown_statement.
//
// An op block reads its statements by keyword. A keyword the op does not know was silently ignored —
// a typo, or a statement that belongs to another op, built the part as if it were not there. This
// header answers, for one op kind, which keywords it reads and which statement (if any) in its block
// it does not know. The build reports what this finds.
//
//   op pocket "cable_slot" {
//     setup top
//     profile rect(center: (50, 30), size: (40, 12))
//     depth 8
//     skip [2]            <- unknown_statement finds this one
//   }
//
// Keywords per kind (compared exactly, case-sensitively):
//   face_mill: setup, depth, was
//   pocket:    setup, profile, depth, corner_radius, was
//   hole:      setup, type, diameter, depth, counterbore_diameter, counterbore_depth,
//              countersink_diameter, countersink_angle, pattern, skip, was
//              (counterbore_diameter and counterbore_depth belong to `type counterbored`, D-025;
//              countersink_diameter and countersink_angle belong to `type countersunk`, D-026)
//   extrude:   plane, offset, profile, height, corner_radius, was
//   contour:   setup, profile, corner_radius, was
//   revolve:   axis, profile, was
//   edge_break: setup, edge, size, was
//   chamfer:   edge, size, was
//   fillet:    edge, radius, was
//   slot:      setup, start, end, width, depth, was
//   sketch:    point, line, fix, coincident, horizontal, vertical, distance, was,
//              parallel, perpendicular, equal, angle
//   any other kind: any keyword
// `was "old_name"` is the rename record `cad mv` writes into an op (docs/algorithms/rename.md); no
// runner reads it — the naming commands do — but it belongs in every op, so every kind takes it.
// A contour takes no `depth`: this version of the op cuts through the whole part (D-019).
// A revolve takes no `angle`: this version of the op turns a full circle (D-021).
// A chamfer takes no `setup`: the op says what shape the part has, not how it is made (D-033), and a
// setup statement in it would look checked and is not.
// A fillet takes no `setup` either: a neutral op has no setup (D-048), so one in its block is refused
// before any op runs and nobody can believe a setup is being checked. Its size is a `radius`; `size` is
// the chamfer's word and would be a silent no-op here.
// A kind with no runner is not limited: the build refuses the whole op, so nothing about its
// statements is known and nothing is called unknown.
// A sketch takes its own statements and nothing else, even though it has no runner yet: `setup`, `depth`
// and `profile` in a sketch are refused before anything runs, so nobody believes a sketch is cut
// somewhere. Arcs join this list when a reader for them exists; until then they are refused, not
// ignored — a constraint nobody applies would look applied.
//
// Each kind gets its own list rather than sharing one, because a keyword means something to one op
// and nothing to another — `skip` to a hole, `corner_radius` to a pocket — and a statement this op
// never reads must not pass just because some other op reads it. The table lives here, next to the op
// kinds, rather than inside the runners: a runner looks statements up by keyword and never sees the
// ones it does not ask for, so only a single table can say what a kind reads. A new statement read by
// a runner must be added to that runner's list here.
//
// Cost: O(direct children of the op block), a few string comparisons each. Reads its inputs only, so
// it is safe to call concurrently on shared read-only trees.
#pragma once

#include <string_view>

#include "cad/lang/ast.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/op_list.hpp"

namespace cad::model {

// May an op block of this kind hold a statement with this keyword?
inline bool op_takes(OpKind kind, std::string_view keyword) noexcept {
  switch (kind) {
    case OpKind::face_mill: {
      static constexpr std::string_view kFaceMill[] = {"setup", "depth", "was"};
      for (std::string_view known : kFaceMill) {
        if (known == keyword) return true;
      }
      return false;
    }
    case OpKind::pocket: {
      static constexpr std::string_view kPocket[] = {"setup", "profile", "depth", "corner_radius",
                                                     "was"};
      for (std::string_view known : kPocket) {
        if (known == keyword) return true;
      }
      return false;
    }
    case OpKind::hole: {
      static constexpr std::string_view kHole[] = {"setup",
                                                   "type",
                                                   "diameter",
                                                   "depth",
                                                   "counterbore_diameter",
                                                   "counterbore_depth",
                                                   "countersink_diameter",
                                                   "countersink_angle",
                                                   "pattern",
                                                   "skip",
                                                   "was"};
      for (std::string_view known : kHole) {
        if (known == keyword) return true;
      }
      return false;
    }
    case OpKind::extrude: {
      static constexpr std::string_view kExtrude[] = {"plane", "offset", "profile", "height",
                                                      "corner_radius", "was"};
      for (std::string_view known : kExtrude) {
        if (known == keyword) return true;
      }
      return false;
    }
    case OpKind::contour: {
      static constexpr std::string_view kContour[] = {"setup", "profile", "corner_radius", "was"};
      for (std::string_view known : kContour) {
        if (known == keyword) return true;
      }
      return false;
    }
    case OpKind::revolve: {
      static constexpr std::string_view kRevolve[] = {"axis", "profile", "was"};
      for (std::string_view known : kRevolve) {
        if (known == keyword) return true;
      }
      return false;
    }
    case OpKind::edge_break: {
      static constexpr std::string_view kEdgeBreak[] = {"setup", "edge", "size", "was"};
      for (std::string_view known : kEdgeBreak) {
        if (known == keyword) return true;
      }
      return false;
    }
    case OpKind::slot: {
      static constexpr std::string_view kSlot[] = {"setup", "start", "end", "width", "depth", "was"};
      for (std::string_view known : kSlot) {
        if (known == keyword) return true;
      }
      return false;
    }
    case OpKind::chamfer: {
      static constexpr std::string_view kChamfer[] = {"edge", "size", "was"};
      for (std::string_view known : kChamfer) {
        if (known == keyword) return true;
      }
      return false;
    }
    case OpKind::fillet: {
      static constexpr std::string_view kFillet[] = {"edge", "radius", "was"};
      for (std::string_view known : kFillet) {
        if (known == keyword) return true;
      }
      return false;
    }
    case OpKind::sketch: {
      static constexpr std::string_view kSketch[] = {
          "point", "line", "fix", "coincident", "horizontal", "vertical",
          "distance", "was", "parallel", "perpendicular", "equal", "angle",
          "arc", "radius", "tangent"};
      for (std::string_view known : kSketch) {
        if (known == keyword) return true;
      }
      return false;
    }
    default:
      return true;
  }
}

// The statement unknown_statement found: none when found is false and stmt is 0.
struct UnknownStmt {
  bool found = false;
  cad::lang::StmtId stmt = 0;  // the statement when found, 0 otherwise
};

// The first direct child of the op block, in file order, whose keyword the kind does not take. Nested
// blocks are not searched — what a known statement's block holds is that statement's business — and a
// known statement's form is not judged here; its runner reports that. `op` indexes tree.statements.
inline UnknownStmt unknown_statement(const cad::lang::SyntaxTree& tree, cad::lang::StmtId op,
                                     OpKind kind) {
  for (const cad::lang::StmtId id : tree.statements[op].body) {
    if (!op_takes(kind, tree.statements[id].keyword)) return {true, id};
  }
  return {};
}

}  // namespace cad::model
