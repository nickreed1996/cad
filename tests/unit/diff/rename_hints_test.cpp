// rename_hints_test.cpp — acceptance tests for T-203: rename_hints and its text
// (cad/diff/rename_hints.hpp; SPEC §3.5.2: a rename found without its record SHOULD be offered as a
// "possible rename" (same type, same parameters) and MUST NOT be assumed).
//
// - an op that disappeared and one that appeared with the same kind and the same block: one hint;
// - not offered: a different kind, a different block (a value, a line more, a line less, another
//   order), a recorded rename (`was`), an op that kept its name, statements that are not named ops,
//   ops inside another block;
// - several: each old op takes the first new op still free, in file order; a pattern op;
// - the text.
#include "cad/diff/rename_hints.hpp"
#include "cad_test.hpp"

#include <string>
#include <vector>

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

std::string part(const std::string& body) { return "part \"p\" {\n  units mm\n" + body + "}\n"; }

// "old head>new head" per hint, joined by "; ".
std::string hints(const std::string& old_body, const std::string& new_body) {
  const std::vector<d::RenameHint> h = d::rename_hints(parse(part(old_body)), parse(part(new_body)));
  std::string out;
  for (std::size_t i = 0; i < h.size(); ++i) {
    if (i != 0) out += "; ";
    out += h[i].old_head + ">" + h[i].new_head;
  }
  return out;
}

std::string pocket(const std::string& name, const std::string& depth = "8") {
  return "  op pocket \"" + name + "\" {\n    setup top\n    depth " + depth + "\n  }\n";
}

const std::string kFace = "  op face_mill \"top\" {\n    depth 1\n  }\n";
const std::string kArrow = " \xE2\x86\x92 ";

}  // namespace

CAD_TEST(one_hint) {
  CAD_CHECK(hints(kFace + pocket("slot"), kFace + pocket("wire")) == "pocket \"slot\">pocket \"wire\"");
  // Layout, comments, number spelling and the op's place do not matter.
  CAD_CHECK(hints(kFace + pocket("slot"), "  op pocket \"wire\" { setup top; depth 8.0 }  # renamed\n" + kFace) ==
            "pocket \"slot\">pocket \"wire\"");
  // A pattern op: the whole name as written.
  CAD_CHECK(hints("  op hole \"mount[1..4]\" {\n    depth 10\n  }\n", "  op hole \"m5[1..4]\" {\n    depth 10\n  }\n") ==
            "hole \"mount[1..4]\">hole \"m5[1..4]\"");
  // Ops with no block at all, and with an empty one.
  CAD_CHECK(hints("  op mark \"a\"\n", "  op mark \"b\"\n") == "mark \"a\">mark \"b\"");
  CAD_CHECK(hints("  op mark \"a\" {}\n", "  op mark \"b\" {}\n") == "mark \"a\">mark \"b\"");
}

CAD_TEST(not_offered) {
  CAD_CHECK(hints(kFace + pocket("slot"), kFace + pocket("slot")).empty());
  CAD_CHECK(hints(kFace + pocket("slot"), kFace + pocket("slot", "10")).empty());  // kept its name
  // Another kind; another depth; a line more; a line less; another order of the lines.
  CAD_CHECK(hints(pocket("slot"), "  op slot_mill \"wire\" {\n    setup top\n    depth 8\n  }\n").empty());
  CAD_CHECK(hints(pocket("slot"), pocket("wire", "9")).empty());
  CAD_CHECK(hints(pocket("slot"), "  op pocket \"wire\" {\n    setup top\n    depth 8\n    corner_radius 3\n  }\n").empty());
  CAD_CHECK(hints(pocket("slot"), "  op pocket \"wire\" {\n    setup top\n  }\n").empty());
  CAD_CHECK(hints(pocket("slot"), "  op pocket \"wire\" {\n    depth 8\n    setup top\n  }\n").empty());
  // A block gained or lost; a third argument that differs; one more argument.
  CAD_CHECK(hints("  op mark \"a\"\n", "  op mark \"b\" {}\n").empty());
  CAD_CHECK(hints("  op mark \"a\" {}\n", "  op mark \"b\"\n").empty());
  CAD_CHECK(hints("  op mark \"a\" fine\n", "  op mark \"b\" rough\n").empty());
  CAD_CHECK(hints("  op mark \"a\"\n", "  op mark \"b\" fine\n").empty());
  CAD_CHECK(hints("  op mark \"a\" fine\n", "  op mark \"b\" fine\n") == "mark \"a\" fine>mark \"b\" fine");
  // A value that differs, and one only one side has.
  CAD_CHECK(hints("  op mark \"a\" = 1\n", "  op mark \"b\" = 2\n").empty());
  CAD_CHECK(hints("  op mark \"a\" = 1\n", "  op mark \"b\"\n").empty());
  CAD_CHECK(hints("  op mark \"a\" = 1\n", "  op mark \"b\" = 1.0\n") == "mark \"a\" = 1>mark \"b\" = 1");
  CAD_CHECK(hints("  op mark \"a\"\n", "  op mark \"b\" = 1\n").empty());
  // A copy of an op that is still there is an addition, not a rename.
  CAD_CHECK(hints(pocket("slot"), pocket("slot") + pocket("wire")).empty());
  // The name must be a string on both sides.
  CAD_CHECK(hints("  op mark \"a\"\n", "  op mark b\n").empty());
  CAD_CHECK(hints("  op mark a\n", "  op mark \"b\"\n").empty());
  // A recorded rename is a rename, not a hint.
  CAD_CHECK(hints(pocket("slot"), "  op pocket \"wire\" {\n    was \"slot\"\n    setup top\n    depth 8\n  }\n").empty());
  // Only removed and added: an op removed with nothing added, and the other way round.
  CAD_CHECK(hints(kFace + pocket("slot"), kFace).empty());
  CAD_CHECK(hints(kFace, kFace + pocket("slot")).empty());
  // Not named ops: a parameter, a setup, an op whose name is not a string.
  CAD_CHECK(hints("  param a = 1\n", "  param b = 1\n").empty());
  CAD_CHECK(hints("  setup top {\n    access +Z\n  }\n", "  setup up {\n    access +Z\n  }\n").empty());
  CAD_CHECK(hints("  op pocket slot {\n    depth 8\n  }\n", "  op pocket wire {\n    depth 8\n  }\n").empty());
  CAD_CHECK(hints("  op \"a\"\n", "  op \"b\"\n").empty());
  // Ops inside another statement's block are not looked at (ops live in the part's own block).
  CAD_CHECK(hints("  group \"g\" {\n  " + pocket("slot") + "  }\n", "  group \"g\" {\n  " + pocket("wire") + "  }\n").empty());
}

CAD_TEST(several) {
  // Two pockets alike, both renamed: paired in file order, each new op used once.
  CAD_CHECK(hints(pocket("a") + pocket("b"), pocket("c") + pocket("d")) ==
            "pocket \"a\">pocket \"c\"; pocket \"b\">pocket \"d\"");
  // One old op, two candidates: the first.
  CAD_CHECK(hints(pocket("a"), pocket("d") + pocket("c")) == "pocket \"a\">pocket \"d\"");
  // Two old ops, one candidate: the first old op gets it.
  CAD_CHECK(hints(pocket("a") + pocket("b"), pocket("c")) == "pocket \"a\">pocket \"c\"");
  // The first new op does not fit the first old one; it stays free for the second.
  CAD_CHECK(hints(pocket("a", "5") + pocket("b"), pocket("c") + pocket("d", "5")) ==
            "pocket \"a\">pocket \"d\"; pocket \"b\">pocket \"c\"");
  // A new op that took over an old name is not free: slot's name is still there, so nothing for it;
  // the op that lost its name `rib` gets no candidate either.
  CAD_CHECK(hints(pocket("slot") + pocket("rib"), pocket("slot")).empty());
  // An op matched by its `was` record is not a candidate for another old op.
  CAD_CHECK(hints(pocket("a") + pocket("b"),
                  "  op pocket \"c\" {\n    was \"b\"\n    setup top\n    depth 8\n  }\n").empty());
}

CAD_TEST(text) {
  const d::RenameHint h{"pocket \"cable_slot\"", "pocket \"wire_slot\""};
  CAD_CHECK(d::rename_hint_line(h) == "? op pocket \"cable_slot\"" + kArrow + "pocket \"wire_slot\" (possible rename)");
  CAD_CHECK(d::rename_hints_text(std::vector<d::RenameHint>{}).empty());
  const std::vector<d::RenameHint> two = {h, {"hole \"a\"", "hole \"b\""}};
  CAD_CHECK(d::rename_hints_text(two) == "? op pocket \"cable_slot\"" + kArrow + "pocket \"wire_slot\" (possible rename)\n"
                                         "? op hole \"a\"" + kArrow + "hole \"b\" (possible rename)\n");
}
