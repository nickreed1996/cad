// merge3_test.cpp — acceptance tests for T-197: merge_trees (cad/diff/merge3.hpp;
// docs/algorithms/merge.md; SPEC §7.2).
//
// The plan is checked through a one-line rendering: "A:<label>" / "B:<label>" a statement taken whole
// from ours / theirs, "A[<label>]{...}" one merged inside with its head from ours. A conflict is
// "<kind>|<where>|<keyword>|<base>|<ours>|<theirs>", "-" for a version that lacks the statement.
//
// - nothing changed, one side changed, both made the same change: whole statements, no conflict;
// - changes in different statements and in different lines of one op merge (adjacent lines too);
// - head changed on both sides: parameter conflict, structural for an op; a block gained counts;
// - deleted on one side: gone when the other left it alone, structural conflict when it changed it;
// - added on both sides: once when equal, structural conflict when not;
// - a rename with its record merges with an edit of the same op; two different renames conflict;
// - order: additions in different gaps, ops at the same point (order conflict, ours first), lines
//   inside an op at the same point (no conflict), a move on one side, two different moves;
// - the conflicts' where and order; the root keyword.
#include "cad/diff/merge3.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <string>
#include <vector>

#include "cad/diff/stmt_text.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"

namespace d = cad::diff;

namespace {

cad::lang::SyntaxTree parse(const std::string& src) {
  const std::vector<cad::lang::Token> tokens = cad::lang::tokenize(src);
  cad::lang::SyntaxTree tree;
  std::vector<cad::lang::Diagnostic> diags;
  CAD_CHECK(cad::lang::parse_file(tokens, tree, diags));
  return tree;
}

std::string render(const cad::lang::SyntaxTree& a, const cad::lang::SyntaxTree& b, const d::MergeNode& n) {
  const bool ours = n.side == d::Side::ours;
  const std::string label = ours ? d::stmt_label(a, n.ours) : d::stmt_label(b, n.theirs);
  if (n.whole) {
    CAD_CHECK(n.children.empty());
    return std::string(ours ? "A:" : "B:") + label;
  }
  std::string out = std::string(ours ? "A[" : "B[") + label + "]{";
  for (std::size_t i = 0; i < n.children.size(); ++i) {
    if (i != 0) out += ", ";
    out += render(a, b, n.children[i]);
  }
  return out + "}";
}

std::string render(const d::Conflict& c) {
  const char* kind = c.kind == d::ConflictKind::parameter    ? "parameter"
                     : c.kind == d::ConflictKind::structural ? "structural"
                                                             : "order";
  return std::string(kind) + "|" + c.where + "|" + c.keyword + "|" + (c.in_base ? c.base : "-") + "|" +
         (c.in_ours ? c.ours : "-") + "|" + (c.in_theirs ? c.theirs : "-");
}

struct Got {
  std::string plan;
  std::vector<std::string> conflicts;
};

Got merge_src(const std::string& base, const std::string& ours, const std::string& theirs) {
  const cad::lang::SyntaxTree o = parse(base);
  const cad::lang::SyntaxTree a = parse(ours);
  const cad::lang::SyntaxTree b = parse(theirs);
  const d::Merge m = d::merge_trees(o, a, b);
  Got g;
  g.plan = render(a, b, m.root);
  for (const d::Conflict& c : m.conflicts) g.conflicts.push_back(render(c));
  return g;
}

std::string part(const std::string& body) { return "part \"p\" {\n" + body + "}\n"; }

Got merge(const std::string& base, const std::string& ours, const std::string& theirs) {
  return merge_src(part(base), part(ours), part(theirs));
}

using Lines = std::vector<std::string>;

const std::string kUnits = "  units mm\n";
const std::string kFace = "  op face_mill \"top\" { depth 1 }\n";
const std::string kSlot = "  op pocket \"slot\" {\n    setup top\n    depth 8\n    corner_radius 3\n  }\n";
const std::string kHole = "  op hole \"mount\" { depth 10 }\n";
const std::string kRib = "  op pocket \"rib\" { depth 2 }\n";
const std::string kPad = "  op pocket \"pad\" { depth 4 }\n";

std::string slot(const std::string& depth, const std::string& radius) {
  return "  op pocket \"slot\" {\n    setup top\n    depth " + depth + "\n    corner_radius " + radius + "\n  }\n";
}

}  // namespace

CAD_TEST(unchanged_and_one_side) {
  const std::string base = kUnits + kFace + kSlot;
  Got g = merge(base, base, base);
  CAD_CHECK(g.plan == "A:part \"p\"" && g.conflicts.empty());
  // Layout and comments are not changes: ours reformatted, theirs changed a depth; theirs' is taken.
  g = merge(base, "  units mm   # millimetres\n\n" + kFace + kSlot, kUnits + kFace + slot("10", "3"));
  CAD_CHECK(g.plan == "B:part \"p\"" && g.conflicts.empty());
  g = merge(base, kUnits + kFace + slot("10", "3"), base);
  CAD_CHECK(g.plan == "A:part \"p\"" && g.conflicts.empty());
  // Both made the same change.
  g = merge(base, kUnits + kFace + slot("10", "3"), kUnits + kFace + slot("10.0", "3"));
  CAD_CHECK(g.plan == "A:part \"p\"" && g.conflicts.empty());
}

CAD_TEST(changes_that_do_not_overlap) {
  const std::string base = kUnits + kFace + kSlot + kHole;
  // Two different ops, adjacent.
  Got g = merge(base, kUnits + "  op face_mill \"top\" { depth 2 }\n" + kSlot + kHole,
                kUnits + kFace + slot("10", "3") + kHole);
  CAD_CHECK(g.plan == "A[part \"p\"]{A:units mm, A:op face_mill \"top\", B:op pocket \"slot\", A:op hole \"mount\"}");
  CAD_CHECK(g.conflicts.empty());
  // Two adjacent lines of one op (SPEC §7.2.3).
  g = merge(base, kUnits + kFace + slot("10", "3") + kHole, kUnits + kFace + slot("8", "4") + kHole);
  CAD_CHECK(g.plan == "A[part \"p\"]{A:units mm, A:op face_mill \"top\", "
                      "A[op pocket \"slot\"]{A:setup top, A:depth 10, B:corner_radius 4}, A:op hole \"mount\"}");
  CAD_CHECK(g.conflicts.empty());
  // The head on one side, the block on the other: the head comes from the side that changed it.
  g = merge(base, kUnits + kFace + slot("10", "3") + kHole,
            kUnits + kFace + "  op pocket \"slot[1..2]\" {\n    setup top\n    depth 8\n    corner_radius 3\n  }\n" + kHole);
  CAD_CHECK(g.plan == "A[part \"p\"]{A:units mm, A:op face_mill \"top\", "
                      "B[op pocket \"slot[1..2]\"]{A:setup top, A:depth 10, A:corner_radius 3}, A:op hole \"mount\"}");
  CAD_CHECK(g.conflicts.empty());
  g = merge(base, "  units inch\n" + kFace + kSlot + kHole, "  units mm\n" + kFace + kSlot + "  op hole \"mount\" { depth 12 }\n");
  CAD_CHECK(g.plan == "A[part \"p\"]{A:units inch, A:op face_mill \"top\", A:op pocket \"slot\", B:op hole \"mount\"}");
  // The root's own head.
  const Got r = merge_src(part(base), "part \"q\" {\n" + base + "}\n", part(kUnits + kFace + kSlot));
  CAD_CHECK(r.plan == "A[part \"q\"]{A:units mm, A:op face_mill \"top\", A:op pocket \"slot\"}");
  CAD_CHECK(r.conflicts.empty());
}

CAD_TEST(head_conflicts) {
  const std::string base = kUnits + "  param wall = 2mm\n" + kFace + kSlot;
  // The same parameter, two values: ours is kept, the conflict is at the top level.
  Got g = merge(base, kUnits + "  param wall = 3mm\n" + kFace + kSlot, kUnits + "  param wall = 4mm\n" + kFace + kSlot);
  CAD_CHECK(g.plan == "A[part \"p\"]{A:units mm, A[param wall = 3mm]{}, A:op face_mill \"top\", A:op pocket \"slot\"}");
  CAD_CHECK(g.conflicts == Lines({"parameter||param|wall = 2mm|wall = 3mm|wall = 4mm"}));
  // A line of an op: where names the op as ours has it; the rest of the op still merges.
  g = merge(base, kUnits + "  param wall = 2mm\n" + kFace + slot("10", "3"),
            kUnits + "  param wall = 2mm\n" + kFace + slot("12", "4"));
  CAD_CHECK(g.plan == "A[part \"p\"]{A:units mm, A:param wall = 2mm, A:op face_mill \"top\", "
                      "A[op pocket \"slot\"]{A:setup top, A[depth 10]{}, B:corner_radius 4}}");
  CAD_CHECK(g.conflicts == Lines({"parameter|op pocket \"slot\"|depth|8|10|12"}));
  // An op's head (its kind here) changed two ways: structural. The blocks are merged all the same.
  g = merge(kUnits + kSlot,
            kUnits + "  op slot_mill \"slot\" {\n    setup top\n    depth 8\n    corner_radius 3\n  }\n",
            kUnits + "  op drill \"slot\" {\n    setup top\n    depth 9\n    corner_radius 3\n  }\n");
  CAD_CHECK(g.plan == "A[part \"p\"]{A:units mm, A[op slot_mill \"slot\"]{A:setup top, B:depth 9, A:corner_radius 3}}");
  CAD_CHECK(g.conflicts == Lines({"structural||op|pocket \"slot\"|slot_mill \"slot\"|drill \"slot\""}));
  // A block gained is a change of the head: ours gave `finish fine` a block, theirs changed its word.
  g = merge("  finish fine\n", "  finish fine { passes 2 }\n", "  finish rough\n");
  CAD_CHECK(g.plan == "A[part \"p\"]{A[finish fine]{A:passes 2}}");
  CAD_CHECK(g.conflicts == Lines({"parameter||finish|fine|fine|rough"}));
  // Only one side changed the head that way: no conflict, and the block comes with it.
  g = merge("  units mm\n  finish fine\n", "  units mm\n  finish fine { passes 2 }\n", "  units inch\n  finish fine\n");
  CAD_CHECK(g.plan == "A[part \"p\"]{B:units inch, A:finish fine}" && g.conflicts.empty());
  // Both changed the head the same way and different lines below it: no conflict.
  g = merge("  finish fine { passes 1; step 2 }\n", "  finish rough { passes 2; step 2 }\n",
            "  finish rough { passes 1; step 3 }\n");
  CAD_CHECK(g.plan == "A[part \"p\"]{A[finish rough]{A:passes 2, B:step 3}}" && g.conflicts.empty());
  // where is the label ours has: ours renamed the op, and both changed its depth.
  g = merge(kSlot, "  op pocket \"wire\" {\n    was \"slot\"\n    setup top\n    depth 10\n    corner_radius 3\n  }\n",
            slot("12", "3"));
  CAD_CHECK(g.conflicts == Lines({"parameter|op pocket \"wire\"|depth|8|10|12"}));
  // Two levels down: where joins the labels with " / ".
  g = merge("  process mill_3axis { stock block(100, 60, 20) { margin 1 } }\n",
            "  process mill_3axis { stock block(100, 60, 20) { margin 2 } }\n",
            "  process mill_3axis { stock block(100, 60, 20) { margin 3 } }\n");
  CAD_CHECK(g.conflicts == Lines({"parameter|process mill_3axis / stock block(100, 60, 20)|margin|1|2|3"}));
}

CAD_TEST(deleted_on_one_side) {
  const std::string base = kUnits + kFace + kSlot + kHole;
  // Theirs deleted the slot, ours left it alone (and changed something else): gone.
  Got g = merge(base, "  units inch\n" + kFace + kSlot + kHole, kUnits + kFace + kHole);
  CAD_CHECK(g.plan == "A[part \"p\"]{A:units inch, A:op face_mill \"top\", A:op hole \"mount\"}");
  CAD_CHECK(g.conflicts.empty());
  // Ours deleted it, theirs left it alone.
  g = merge(base, kUnits + kFace + kHole, kUnits + kFace + kSlot + "  op hole \"mount\" { depth 12 }\n");
  CAD_CHECK(g.plan == "A[part \"p\"]{A:units mm, A:op face_mill \"top\", B:op hole \"mount\"}");
  CAD_CHECK(g.conflicts.empty());
  // Both deleted it.
  g = merge(base, kUnits + kFace + kHole, kUnits + kFace + "  op hole \"mount\" { depth 12 }\n");
  CAD_CHECK(g.plan == "A[part \"p\"]{A:units mm, A:op face_mill \"top\", B:op hole \"mount\"}");
  CAD_CHECK(g.conflicts.empty());
  // Theirs deleted it, ours edited it: structural, the edited op is kept.
  g = merge(base, kUnits + kFace + slot("10", "3") + kHole, kUnits + kFace + kHole);
  CAD_CHECK(g.plan == "A[part \"p\"]{A:units mm, A:op face_mill \"top\", A:op pocket \"slot\", A:op hole \"mount\"}");
  CAD_CHECK(g.conflicts == Lines({"structural||op|pocket \"slot\"|pocket \"slot\"|-"}));
  // Ours deleted it, theirs edited it: kept from theirs, at theirs' place.
  g = merge(base, kUnits + kFace + kHole, kUnits + kFace + slot("8", "4") + kHole);
  CAD_CHECK(g.plan == "A[part \"p\"]{A:units mm, A:op face_mill \"top\", B:op pocket \"slot\", A:op hole \"mount\"}");
  CAD_CHECK(g.conflicts == Lines({"structural||op|pocket \"slot\"|-|pocket \"slot\""}));
  // Inside an op: a line deleted by one side and changed by the other.
  g = merge(kSlot, "  op pocket \"slot\" {\n    setup top\n    depth 8\n  }\n", slot("9", "4"));
  CAD_CHECK(g.plan == "A[part \"p\"]{A[op pocket \"slot\"]{A:setup top, B:depth 9, B:corner_radius 4}}");
  CAD_CHECK(g.conflicts == Lines({"structural|op pocket \"slot\"|corner_radius|3|-|4"}));
}

CAD_TEST(added_on_both_sides) {
  const std::string base = kUnits + kFace;
  // The same op, equal: once.
  Got g = merge(base, kUnits + kFace + kRib, kUnits + kFace + "  op pocket \"rib\" {\n    depth 2.0\n  }\n");
  CAD_CHECK(g.plan == "A:part \"p\"" && g.conflicts.empty());
  g = merge(base, "  units inch\n" + kFace + kRib, kUnits + "  op face_mill \"top\" { depth 2 }\n" + kRib);
  CAD_CHECK(g.plan == "A[part \"p\"]{A:units inch, B:op face_mill \"top\", A:op pocket \"rib\"}");
  CAD_CHECK(g.conflicts.empty());
  // The same name, two different ops: structural, ours kept, theirs' left out.
  g = merge(base, kUnits + kFace + kRib, kUnits + kFace + "  op pocket \"rib\" { depth 3 }\n");
  CAD_CHECK(g.plan == "A[part \"p\"]{A:units mm, A:op face_mill \"top\", A:op pocket \"rib\"}");
  CAD_CHECK(g.conflicts == Lines({"structural||op|-|pocket \"rib\"|pocket \"rib\""}));
  // A parameter added twice with two values.
  g = merge(base, "  param w = 1\n" + base, "  param w = 2\n" + base);
  CAD_CHECK(g.plan == "A[part \"p\"]{A:param w = 1, A:units mm, A:op face_mill \"top\"}");
  CAD_CHECK(g.conflicts == Lines({"structural||param|-|w = 1|w = 2"}));
  // Two different ops added in different gaps: both kept, no conflict.
  g = merge(base, kUnits + kRib + kFace, kUnits + kFace + kPad);
  CAD_CHECK(g.plan == "A[part \"p\"]{A:units mm, A:op pocket \"rib\", A:op face_mill \"top\", B:op pocket \"pad\"}");
  CAD_CHECK(g.conflicts.empty());
}

CAD_TEST(renames) {
  const std::string base = kUnits + kFace + kSlot;
  const std::string wire = "  op pocket \"wire\" {\n    was \"slot\"\n    setup top\n    depth 8\n    corner_radius 3\n  }\n";
  // Ours renamed the op (with the record), theirs changed its depth: both, with the `was` line.
  Got g = merge(base, kUnits + kFace + wire, kUnits + kFace + slot("10", "3"));
  CAD_CHECK(g.plan == "A[part \"p\"]{A:units mm, A:op face_mill \"top\", "
                      "A[op pocket \"wire\"]{A:was \"slot\", A:setup top, B:depth 10, A:corner_radius 3}}");
  CAD_CHECK(g.conflicts.empty());
  // The other way round.
  g = merge(base, kUnits + kFace + slot("10", "3"), kUnits + kFace + wire);
  CAD_CHECK(g.plan == "A[part \"p\"]{A:units mm, A:op face_mill \"top\", "
                      "B[op pocket \"wire\"]{B:was \"slot\", A:setup top, A:depth 10, A:corner_radius 3}}");
  CAD_CHECK(g.conflicts.empty());
  // Both renamed it the same way: once.
  g = merge(base, kUnits + kFace + wire, "  units inch\n" + kFace + wire);
  CAD_CHECK(g.plan == "A[part \"p\"]{B:units inch, A:op face_mill \"top\", A:op pocket \"wire\"}");
  CAD_CHECK(g.conflicts.empty());
  // Two different renames: structural; the two records are the same line, taken once.
  const std::string duct = "  op pocket \"duct\" {\n    was \"slot\"\n    setup top\n    depth 8\n    corner_radius 3\n  }\n";
  g = merge(base, kUnits + kFace + wire, kUnits + kFace + duct);
  CAD_CHECK(g.plan == "A[part \"p\"]{A:units mm, A:op face_mill \"top\", "
                      "A[op pocket \"wire\"]{A:was \"slot\", A:setup top, A:depth 8, A:corner_radius 3}}");
  CAD_CHECK(g.conflicts == Lines({"structural||op|pocket \"slot\"|pocket \"wire\"|pocket \"duct\""}));
  // Ours renamed it, theirs deleted it: structural.
  g = merge(base, kUnits + kFace + wire, kUnits + kFace);
  CAD_CHECK(g.plan == "A[part \"p\"]{A:units mm, A:op face_mill \"top\", A:op pocket \"wire\"}");
  CAD_CHECK(g.conflicts == Lines({"structural||op|pocket \"slot\"|pocket \"wire\"|-"}));
  // Theirs renamed slot to rib, ours added another op called rib: not this merge's conflict (ours'
  // rib is new, theirs' is the slot); two ops with one name are for the build to refuse.
  g = merge(base, kUnits + kFace + kSlot + kRib,
            kUnits + kFace + "  op pocket \"rib\" {\n    was \"slot\"\n    setup top\n    depth 8\n    corner_radius 3\n  }\n");
  CAD_CHECK(g.plan == "A[part \"p\"]{A:units mm, A:op face_mill \"top\", B:op pocket \"rib\", A:op pocket \"rib\"}");
  CAD_CHECK(g.conflicts.empty());
  // A rename without the record is a deletion and an addition: theirs' edit conflicts with it.
  g = merge(base, kUnits + kFace + "  op pocket \"wire\" {\n    setup top\n    depth 8\n    corner_radius 3\n  }\n",
            kUnits + kFace + slot("10", "3"));
  CAD_CHECK(g.plan == "A[part \"p\"]{A:units mm, A:op face_mill \"top\", A:op pocket \"wire\", B:op pocket \"slot\"}");
  CAD_CHECK(g.conflicts == Lines({"structural||op|pocket \"slot\"|-|pocket \"slot\"", "order||op|-|pocket \"wire\"|pocket \"slot\""}));
}

CAD_TEST(order) {
  const std::string base = kUnits + kFace + kHole;
  // Ops added at the same point: order conflict, ours first.
  Got g = merge(base, kUnits + kFace + kRib + kHole, kUnits + kFace + kPad + kHole);
  CAD_CHECK(g.plan == "A[part \"p\"]{A:units mm, A:op face_mill \"top\", A:op pocket \"rib\", B:op pocket \"pad\", A:op hole \"mount\"}");
  CAD_CHECK(g.conflicts == Lines({"order||op|-|pocket \"rib\"|pocket \"pad\""}));
  // An op both added, and theirs added another before it: theirs' order, no conflict.
  g = merge(base, kUnits + kFace + kRib + kHole, kUnits + kFace + kPad + kRib + kHole);
  CAD_CHECK(g.plan == "A[part \"p\"]{A:units mm, A:op face_mill \"top\", B:op pocket \"pad\", A:op pocket \"rib\", A:op hole \"mount\"}");
  CAD_CHECK(g.conflicts.empty());
  // An op ours moved and an op theirs added, at the same point.
  g = merge(kFace + kSlot + kHole, kHole + kFace + kSlot, kPad + kFace + kSlot + kHole);
  CAD_CHECK(g.plan == "A[part \"p\"]{A:op hole \"mount\", B:op pocket \"pad\", A:op face_mill \"top\", A:op pocket \"slot\"}");
  CAD_CHECK(g.conflicts == Lines({"order||op|-|hole \"mount\"|pocket \"pad\""}));
  // An op ours edited and theirs deleted, where theirs added another: both conflicts.
  g = merge(kFace + kSlot, kFace + slot("10", "3"), kFace + kPad);
  CAD_CHECK(g.plan == "A[part \"p\"]{A:op face_mill \"top\", A:op pocket \"slot\", B:op pocket \"pad\"}");
  CAD_CHECK(g.conflicts == Lines({"structural||op|pocket \"slot\"|pocket \"slot\"|-", "order||op|-|pocket \"slot\"|pocket \"pad\""}));
  // Ops inside a block: the order conflict's where is that block's statement.
  g = merge("  group \"g\" {\n  " + kFace + "  }\n", "  group \"g\" {\n  " + kFace + kRib + "  }\n",
            "  group \"g\" {\n  " + kFace + kPad + "  }\n");
  CAD_CHECK(g.conflicts == Lines({"order|group \"g\"|op|-|pocket \"rib\"|pocket \"pad\""}));
  // A parameter and an op at the same point: no conflict.
  g = merge(base, kUnits + "  param w = 1\n" + kFace + kHole, kUnits + kPad + kFace + kHole);
  CAD_CHECK(g.plan == "A[part \"p\"]{A:units mm, A:param w = 1, B:op pocket \"pad\", A:op face_mill \"top\", A:op hole \"mount\"}");
  CAD_CHECK(g.conflicts.empty());
  // Lines added inside an op at the same point: no conflict, ours first.
  g = merge(kSlot, "  op pocket \"slot\" {\n    setup top\n    depth 8\n    corner_radius 3\n    finish fine\n  }\n",
            "  op pocket \"slot\" {\n    setup top\n    depth 8\n    corner_radius 3\n    note \"x\"\n  }\n");
  CAD_CHECK(g.plan == "A[part \"p\"]{A[op pocket \"slot\"]{A:setup top, A:depth 8, A:corner_radius 3, A:finish fine, B:note \"x\"}}");
  CAD_CHECK(g.conflicts.empty());
  // Theirs moved the hole to the front; ours added an op at the end: theirs' place for the hole.
  const std::string three = kFace + kSlot + kHole;
  g = merge(three, kFace + kSlot + kHole + kRib, kHole + kFace + kSlot);
  CAD_CHECK(g.plan == "A[part \"p\"]{A:op hole \"mount\", A:op face_mill \"top\", A:op pocket \"slot\", A:op pocket \"rib\"}");
  CAD_CHECK(g.conflicts.empty());
  // Ours moved the face to the end, theirs changed it: the change at the new place.
  g = merge(three, kSlot + kHole + kFace, "  op face_mill \"top\" { depth 2 }\n" + kSlot + kHole);
  CAD_CHECK(g.plan == "A[part \"p\"]{A:op pocket \"slot\", A:op hole \"mount\", B:op face_mill \"top\"}");
  CAD_CHECK(g.conflicts.empty());
  // Both moved the face, to two places: order conflict naming it, ours' place kept.
  const std::string four = kFace + kSlot + kHole + kRib;
  g = merge(four, kSlot + kFace + kHole + kRib, kSlot + kHole + kRib + kFace);
  CAD_CHECK(g.plan == "A[part \"p\"]{A:op pocket \"slot\", A:op face_mill \"top\", A:op hole \"mount\", A:op pocket \"rib\"}");
  CAD_CHECK(g.conflicts == Lines({"order||op|-|face_mill \"top\"|face_mill \"top\""}));
  // Both moved it to the same place: fine.
  g = merge(four, kSlot + kHole + kRib + kFace, "  units mm\n" + kSlot + kHole + kRib + kFace);
  CAD_CHECK(g.plan == "A[part \"p\"]{B:units mm, A:op pocket \"slot\", A:op hole \"mount\", A:op pocket \"rib\", A:op face_mill \"top\"}");
  CAD_CHECK(g.conflicts.empty());
}

CAD_TEST(conflict_order_and_root) {
  // In one block: the statements of the base in order (each with what is inside it), then the ones
  // added twice, then the order conflicts.
  const std::string base = "  param a = 1\n" + kSlot + kHole;
  const Got g = merge(base, "  param a = 2\n" + slot("10", "3") + kRib + kHole + "  param z = 1\n",
                      "  param a = 3\n" + slot("12", "3") + kPad + kHole + "  param z = 2\n");
  CAD_CHECK(g.conflicts == Lines({"parameter||param|a = 1|a = 2|a = 3",
                                  "parameter|op pocket \"slot\"|depth|8|10|12",
                                  "structural||param|-|z = 1|z = 2",
                                  "order||op|-|pocket \"rib\"|pocket \"pad\""}));
  // A part on one side and an assembly on the other: one structural conflict, ours whole.
  const Got r = merge_src("part \"p\" {\n  units mm\n}\n", "part \"p\" {\n  units inch\n}\n", "asm \"p\" {\n  units mm\n}\n");
  CAD_CHECK(r.plan == "A:part \"p\"");
  CAD_CHECK(r.conflicts == Lines({"structural||part|\"p\"|\"p\"|\"p\""}));
  const Got q = merge_src("part \"p\" {\n  units mm\n}\n", "asm \"p2\" {\n  units mm\n}\n", "part \"p3\" {\n  units inch\n}\n");
  CAD_CHECK(q.plan == "A:asm \"p2\"");
  CAD_CHECK(q.conflicts == Lines({"structural||asm|\"p\"|\"p2\"|\"p3\""}));
}
