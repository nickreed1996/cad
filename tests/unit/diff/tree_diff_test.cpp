// tree_diff_test.cpp — acceptance tests for T-150: diff_trees and detail::kept_in_order in
// cad/diff/tree_diff.hpp (docs/algorithms/diff.md).
//
// - the same part laid out differently (spacing, comments, 8.0 for 8): no changes;
// - SPEC §7.1's example: cable_slot's depth 8 → 10 is one change inside `op pocket "cable_slot"`;
// - params changed, added and removed; a pattern range changed (same op, changed head); an op's kind
//   changed (same name: changed head); nested blocks (a setup's access);
// - moves: the longest increasing run of matched statements stays, the others are moved; a moved op
//   that also changed gives both entries; an added op's block is not listed;
// - the exact output order: removed (old order), then the new block in order;
// - the root: renamed part (changed head), different keyword (removed and added);
// - kept_in_order on its own, including its tie rules.
#include "cad/diff/tree_diff.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"

namespace l = cad::lang;
namespace df = cad::diff;
using Lines = std::vector<std::string>;

namespace {

// Each change as "K|where|keyword|old|new|path" (K one of R A M C, path joined by ",").
Lines diff(std::string_view old_src, std::string_view new_src) {
  l::SyntaxTree a;
  l::SyntaxTree b;
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(old_src), a, d) || !l::parse_file(l::tokenize(new_src), b, d)) return {"PARSE"};
  Lines out;
  for (const df::Change& c : df::diff_trees(a, b)) {
    const char* k = c.kind == df::ChangeKind::removed ? "R"
                    : c.kind == df::ChangeKind::added ? "A"
                    : c.kind == df::ChangeKind::moved ? "M"
                                                      : "C";
    std::string path;
    for (std::size_t i = 0; i < c.path.size(); ++i) path += (i ? "," : "") + c.path[i];
    out.push_back(std::string(k) + "|" + c.where + "|" + c.keyword + "|" + c.old_head + "|" + c.new_head + "|" + path);
  }
  return out;
}

std::vector<bool> kept(const std::vector<std::size_t>& j) { return df::detail::kept_in_order(j); }

const char* kBracket =
    "part \"bracket\" {\n"
    "  units mm\n"
    "  material \"6061-T6\"\n"
    "  process mill_3axis { stock block(100, 60, 20) }\n"
    "  setup top { access +Z }\n"
    "  op face_mill \"top_face\" {\n"
    "    setup top\n"
    "    depth 1\n"
    "  }\n"
    "  op pocket \"cable_slot\" {\n"
    "    setup top\n"
    "    profile rect(center: (50, 30), size: (40, 12))\n"
    "    depth 8\n"
    "    corner_radius 3\n"
    "  }\n"
    "  op hole \"mount[1..4]\" {\n"
    "    setup top\n"
    "    type tapped \"M5x0.8\"\n"
    "    depth 10\n"
    "    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))\n"
    "  }\n"
    "}\n";

std::string edit(std::string text, std::string_view from, std::string_view to) {
  const std::size_t at = text.find(from);
  if (at == std::string::npos) return "NOT FOUND";
  text.replace(at, from.size(), to);
  return text;
}

}  // namespace

CAD_TEST(same_meaning) {
  CAD_CHECK(diff(kBracket, kBracket).empty());
  const std::string relaid = edit(edit(edit(kBracket, "    depth 8\n", "    depth   8.0    # eight\n\n"),
                                       "size: (40, 12)", "size:(40,12.000)"),
                                  "units mm\n", "units mm   # millimetres\n");
  CAD_CHECK(diff(kBracket, relaid).empty());
}

CAD_TEST(spec_example) {
  CAD_CHECK((diff(kBracket, edit(kBracket, "    depth 8\n", "    depth 10\n")) ==
             Lines{"C|op pocket \"cable_slot\"|depth|8|10|part,op cable_slot,depth"}));
}

CAD_TEST(edits) {
  // A pattern range and a thread changed; a material removed; a param added.
  std::string b = edit(kBracket, "mount[1..4]", "mount[1..6]");
  b = edit(b, "\"M5x0.8\"", "\"M6\"");
  b = edit(b, "  material \"6061-T6\"\n", "  param wall = 2mm\n");
  CAD_CHECK((diff(kBracket, b) ==
             Lines{"R||material|\"6061-T6\"||part,material",
                   "A||param||wall = 2mm|part,param wall",
                   "C||op|hole \"mount[1..4]\"|hole \"mount[1..6]\"|part,op mount",
                   "C|op hole \"mount[1..6]\"|type|tapped \"M5x0.8\"|tapped \"M6\"|part,op mount,type"}));
  // Nested: the setup's access; an op's kind; a statement added inside an op.
  std::string c = edit(kBracket, "access +Z", "access -Z");
  c = edit(c, "op pocket \"cable_slot\"", "op slot \"cable_slot\"");
  c = edit(c, "    corner_radius 3\n", "    corner_radius 3\n    finish fine\n");
  CAD_CHECK((diff(kBracket, c) ==
             Lines{"C|setup top|access|+Z|-Z|part,setup top,access",
                   "C||op|pocket \"cable_slot\"|slot \"cable_slot\"|part,op cable_slot",
                   "A|op slot \"cable_slot\"|finish||fine|part,op cable_slot,finish"}));
  // Two levels below the root: where joins the enclosing labels with " / ".
  CAD_CHECK((diff("part \"p\" {\n  op contour \"c\" {\n    tool { diameter 6 }\n  }\n}\n",
                  "part \"p\" {\n  op contour \"c\" {\n    tool { diameter 8 }\n  }\n}\n") ==
             Lines{"C|op contour \"c\" / tool|diameter|6|8|part,op c,tool,diameter"}));
  // A param's value.
  CAD_CHECK((diff("part \"p\" {\n  param a = 1\n  param b = a * 2\n}\n", "part \"p\" {\n  param a = 1\n  param b = a * 3\n}\n") ==
             Lines{"C||param|b = a * 2|b = a * 3|part,param b"}));
}

CAD_TEST(moves) {
  const char* abc = "part \"p\" {\n  op face_mill \"a\" {\n  }\n  op pocket \"b\" {\n  }\n  op hole \"c\" {\n  }\n}\n";
  // a moved to the end: one move, not two.
  CAD_CHECK((diff(abc, "part \"p\" {\n  op pocket \"b\" {\n  }\n  op hole \"c\" {\n  }\n  op face_mill \"a\" {\n  }\n}\n") ==
             Lines{"M||op|face_mill \"a\"|face_mill \"a\"|part,op a"}));
  // Two swapped: the first of the pair (in old order) is the one moved.
  CAD_CHECK((diff(abc, "part \"p\" {\n  op pocket \"b\" {\n  }\n  op face_mill \"a\" {\n  }\n  op hole \"c\" {\n  }\n}\n") ==
             Lines{"M||op|face_mill \"a\"|face_mill \"a\"|part,op a"}));
  // Moved and changed, plus a removal and an addition: removed first, then the new order.
  CAD_CHECK((diff(abc, "part \"p\" {\n  op hole \"c\" {\n    depth 3\n  }\n  op slot \"d\" {\n    depth 1\n  }\n"
                       "  op pocket \"b\" {\n    depth 2\n  }\n}\n") ==
             Lines{"R||op|face_mill \"a\"||part,op a",
                   "A|op hole \"c\"|depth||3|part,op c,depth",
                   "A||op||slot \"d\"|part,op d",
                   "M||op|pocket \"b\"|pocket \"b\"|part,op b",
                   "A|op pocket \"b\"|depth||2|part,op b,depth"}));
  // Repeated keywords are matched by occurrence.
  CAD_CHECK((diff("part \"p\" {\n  note \"x\"\n  note \"y\"\n}\n", "part \"p\" {\n  note \"x\"\n  note \"z\"\n  note \"w\"\n}\n") ==
             Lines{"C||note|\"y\"|\"z\"|part,note#2", "A||note||\"w\"|part,note#3"}));
}

CAD_TEST(root) {
  CAD_CHECK((diff("part \"p\" {\n  units mm\n}\n", "part \"q\" {\n  units in\n}\n") ==
             Lines{"C||part|\"p\"|\"q\"|part", "C||units|mm|in|part,units"}));
  CAD_CHECK((diff("part \"p\" {\n  units mm\n}\n", "assembly \"p\" {\n  units mm\n}\n") ==
             Lines{"R||part|\"p\"||part", "A||assembly||\"p\"|assembly"}));
}

CAD_TEST(kept_in_order) {
  CAD_CHECK(kept({}).empty());
  CAD_CHECK((kept({0, 1, 2}) == std::vector<bool>{true, true, true}));
  CAD_CHECK((kept({2, 0, 1}) == std::vector<bool>{false, true, true}));
  CAD_CHECK((kept({1, 0}) == std::vector<bool>{false, true}));
  CAD_CHECK((kept({3, 1, 2, 0}) == std::vector<bool>{false, true, true, false}));
  CAD_CHECK((kept({0, 2, 1}) == std::vector<bool>{true, false, true}));
  // prev is the largest k: {1, 0, 2} keeps 0 and 2 (indices 1 and 2), not 1 and 2 (indices 0 and 2).
  CAD_CHECK((kept({1, 0, 2}) == std::vector<bool>{false, true, true}));
  CAD_CHECK((kept({4, 0, 1, 2, 3}) == std::vector<bool>{false, true, true, true, true}));
}
