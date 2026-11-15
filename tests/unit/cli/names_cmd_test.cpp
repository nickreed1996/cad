// names_cmd_test.cpp — acceptance tests for T-179: name_rows, names_table and run_names in
// cad/cli/names_cmd.hpp, the decisions of `cad names` (SPEC §10: every generated name with its
// creating op).
//
// - run_names on SPEC §0's bracket: the exact table (23 rows; stock faces from the process
//   statement, the others from their op, the line of each); the same text on a second run;
// - name_rows on a parsed tree and a list of names: the op part of a name (before '.' or '['), the op
//   matched by its name without the "[...]" pattern, the first matching op, the process statement for
//   "stock", "(unknown)" with line 0 when nothing matches, a name with neither '.' nor '[';
// - names_table: padding to the longest name plus two spaces, no "(line" for line 0, empty for none;
// - run_names failures: does not parse, not a part, does not build — status 1 and the one line.
#include "cad/cli/names_cmd.hpp"
#include "cad_test.hpp"

#include <string>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"

namespace c = cad::cli;

namespace {

const char* kSpec =
    "part \"bracket\" {\n"
    "  units mm\n"
    "  material \"6061-T6\"\n"
    "  process mill_3axis { stock block(100, 60, 20) }\n"
    "\n"
    "  setup top { access +Z }\n"
    "\n"
    "  op face_mill \"top_face\" {\n"
    "    setup top\n"
    "    depth 1\n"
    "  }\n"
    "  op pocket    \"cable_slot\" {\n"
    "    setup top\n"
    "    profile rect(center: (50, 30), size: (40, 12))\n"
    "    depth 8\n"
    "    corner_radius 3        # >= 6mm endmill radius; checked by mill_3axis rules\n"
    "  }\n"
    "  op hole \"mount[1..4]\" {\n"
    "    setup top\n"
    "    type tapped \"M5x0.8\"\n"
    "    depth 10\n"
    "    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))\n"
    "  }\n"
    "}\n";

std::string row(const std::string& name, const std::string& origin) {
  return name + std::string(25 - name.size(), ' ') + origin + "\n";
}

cad::lang::SyntaxTree parse(const std::string& src) {
  const std::vector<cad::lang::Token> tokens = cad::lang::tokenize(src);
  cad::lang::SyntaxTree tree;
  std::vector<cad::lang::Diagnostic> diags;
  CAD_CHECK(cad::lang::parse_file(tokens, tree, diags));
  return tree;
}

}  // namespace

CAD_TEST(bracket) {
  const std::string pr = "process mill_3axis (line 4)";
  const std::string fm = "op face_mill \"top_face\" (line 8)";
  const std::string pk = "op pocket \"cable_slot\" (line 12)";
  const std::string ho = "op hole \"mount[1..4]\" (line 18)";
  std::string want = row("stock.bottom", pr) + row("stock.side[-Y]", pr) + row("stock.side[+X]", pr) +
                     row("stock.side[+Y]", pr) + row("stock.side[-X]", pr) + row("top_face.floor", fm) +
                     row("cable_slot.floor", pk) + row("cable_slot.wall[-Y]", pk) +
                     row("cable_slot.corner[+X-Y]", pk) + row("cable_slot.wall[+X]", pk) +
                     row("cable_slot.corner[+X+Y]", pk) + row("cable_slot.wall[+Y]", pk) +
                     row("cable_slot.corner[-X+Y]", pk) + row("cable_slot.wall[-X]", pk) +
                     row("cable_slot.corner[-X-Y]", pk);
  for (int i = 1; i <= 4; ++i) {
    want += row("mount[" + std::to_string(i) + "].bore", ho) + row("mount[" + std::to_string(i) + "].floor", ho);
  }
  const c::NamesRun r = c::run_names(kSpec, "bracket.part");
  CAD_CHECK(r.status == 0 && r.err.empty());
  CAD_CHECK(r.out == want);
  CAD_CHECK(c::run_names(kSpec, "other.part").out == want);
}

CAD_TEST(rows) {
  const cad::lang::SyntaxTree tree = parse(
      "part \"p\" {\n  units mm\n  process mill_3axis { stock block(10, 10, 10) }\n"
      "  op pocket \"slot2\" {\n  }\n  op pocket \"slot\" {\n  }\n  op hole \"vent[1..3]\" {\n  }\n"
      "  op hole \"slot\" {\n  }\n  op face_mill \"plain\" {\n  }\n}\n");
  const std::vector<std::string> names = {"slot.floor", "slot2.wall[+X]", "vent[2].bore", "stock.side[-X]",
                                          "ghost.floor", "plain", "slot[3]", "vent"};
  const std::vector<c::NameRow> rows = c::name_rows(tree, names);
  CAD_REQUIRE(rows.size() == names.size());
  CAD_CHECK(rows[0].name == "slot.floor" && rows[0].origin == "op pocket \"slot\"" && rows[0].line == 6);
  CAD_CHECK(rows[1].origin == "op pocket \"slot2\"" && rows[1].line == 4);
  CAD_CHECK(rows[2].origin == "op hole \"vent[1..3]\"" && rows[2].line == 8);
  CAD_CHECK(rows[3].origin == "process mill_3axis" && rows[3].line == 3);
  CAD_CHECK(rows[4].origin == "(unknown)" && rows[4].line == 0);
  CAD_CHECK(rows[5].origin == "op face_mill \"plain\"" && rows[5].line == 12);
  CAD_CHECK(rows[6].origin == "op pocket \"slot\"" && rows[6].line == 6);  // first match wins
  CAD_CHECK(rows[7].origin == "op hole \"vent[1..3]\"" && rows[7].line == 8);
  const cad::lang::SyntaxTree no_process = parse("part \"p\" {\n  units mm\n}\n");
  const std::vector<std::string> stock = {"stock.bottom"};
  const std::vector<c::NameRow> s = c::name_rows(no_process, stock);
  CAD_CHECK(s.size() == 1 && s[0].origin == "(unknown)" && s[0].line == 0);
  // "stock" names come from the process statement, never from an op that happens to be called stock.
  const cad::lang::SyntaxTree op_stock =
      parse("part \"p\" {\n  op pocket \"stock\" {\n  }\n  process mill_3axis { stock block(1, 1, 1) }\n}\n");
  const std::vector<c::NameRow> t = c::name_rows(op_stock, stock);
  CAD_CHECK(t.size() == 1 && t[0].origin == "process mill_3axis" && t[0].line == 4);
}

CAD_TEST(table) {
  CAD_CHECK(c::names_table(std::vector<c::NameRow>{}).empty());
  const std::vector<c::NameRow> rows = {{"a", "op x \"a\"", 3}, {"longer.name", "(unknown)", 0}, {"bb", "process m", 12}};
  CAD_CHECK(c::names_table(rows) ==
            "a            op x \"a\" (line 3)\n"
            "longer.name  (unknown)\n"
            "bb           process m (line 12)\n");
}

CAD_TEST(failures) {
  c::NamesRun r = c::run_names("part \"p\" {\n  units mm\n  process {\n}\n", "x.part");
  CAD_CHECK(r.status == 1 && r.out.empty() && r.err == "x.part:5:1: error: expected '}'\n");
  r = c::run_names("assembly \"a\" {\n}\n", "a.asm");
  CAD_CHECK(r.status == 1 && r.out.empty() &&
            r.err == "a.asm:1:1: error: not a part: cad names lists the faces of `part` files\n");
  r = c::run_names("part \"p\" {\n  units mm\n  process mill_3axis { stock block(100, 60, 20) }\n"
                   "  setup top { access +Z }\n  op face_mill \"f\" {\n    setup top\n    depth 30\n  }\n}\n",
                   "p.part");
  CAD_CHECK(r.status == 1 && r.out.empty() && r.err == "p.part:5:3: error: op \"f\": op: too_deep\n");
}
