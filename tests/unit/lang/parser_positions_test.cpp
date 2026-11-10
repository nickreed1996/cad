// parser_positions_test.cpp — acceptance tests for T-029: Statement::end_line/end_column and
// open_line/open_column, recorded by parse_file.
//
// A position is a token's first byte (line, column), as everywhere in the lexer. Positions are
// checked exactly on the grammar's example, on statements that end at an argument,
// a bracket on a later line, a keyword or a '}', and with comments and separators around them.
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad_test.hpp"

#include <cstdint>
#include <string>
#include <vector>

using namespace cad::lang;

namespace {

struct Parsed {
  bool ok = false;
  SyntaxTree tree;
};

Parsed parse(const std::string& src) {
  Parsed p;
  const std::vector<Token> tokens = tokenize(src);
  std::vector<Diagnostic> diags;
  p.ok = parse_file(tokens, p.tree, diags);
  return p;
}

bool pos_is(const Statement& s, std::uint32_t end_line, std::uint32_t end_column,
            std::uint32_t open_line, std::uint32_t open_column) {
  return s.end_line == end_line && s.end_column == end_column && s.open_line == open_line &&
         s.open_column == open_column;
}

}  // namespace

CAD_TEST(defaults) {
  const Statement s;
  CAD_CHECK(pos_is(s, 1, 1, 0, 0));
}

CAD_TEST(the_grammar_example) {
  const std::string src =
      "part \"bracket\" {\n"                                   // 1
      "  units mm\n"                                           // 2
      "  material \"6061-T6\"\n"                               // 3
      "  process mill_3axis { stock block(100, 60, 20) }\n"    // 4
      "\n"                                                     // 5
      "  setup top { access +Z }\n"                            // 6
      "\n"                                                     // 7
      "  op pocket \"cable_slot\" {\n"                         // 8
      "    setup top\n"                                        // 9
      "    profile rect(center: (50, 30), size: (40, 12))\n"   // 10
      "    depth 8\n"                                          // 11
      "    corner_radius 3        # >= 6mm endmill radius\n"   // 12
      "  }\n"                                                  // 13
      "}\n";                                                   // 14
  const Parsed p = parse(src);
  CAD_CHECK(p.ok);
  const std::vector<Statement>& st = p.tree.statements;
  CAD_CHECK(st.size() == 12);
  if (st.size() != 12) return;
  // Pre-order: part, units, material, process, stock, setup, access, op, setup, profile, depth,
  // corner_radius.
  CAD_CHECK(pos_is(st[0], 14, 1, 1, 16));    // part ... { on line 1 col 16, } on line 14
  CAD_CHECK(pos_is(st[1], 2, 9, 0, 0));      // units mm: "mm" at col 9
  CAD_CHECK(pos_is(st[2], 3, 12, 0, 0));     // material "6061-T6": string at col 12
  CAD_CHECK(pos_is(st[3], 4, 49, 4, 22));    // process mill_3axis { ... }: { col 22, } col 49
  CAD_CHECK(pos_is(st[4], 4, 47, 0, 0));     // stock block(100, 60, 20): ")" col 47
  CAD_CHECK(pos_is(st[5], 6, 25, 6, 13));    // setup top { access +Z }: } col 25
  CAD_CHECK(pos_is(st[6], 6, 23, 0, 0));     // access +Z: "Z" col 23
  CAD_CHECK(pos_is(st[7], 13, 3, 8, 26));    // op pocket "cable_slot" { ... }
  CAD_CHECK(pos_is(st[8], 9, 11, 0, 0));     // setup top
  CAD_CHECK(pos_is(st[9], 10, 50, 0, 0));    // profile rect(...): last ")" col 50
  CAD_CHECK(pos_is(st[10], 11, 11, 0, 0));   // depth 8
  CAD_CHECK(pos_is(st[11], 12, 19, 0, 0));   // corner_radius 3, not the comment
}

CAD_TEST(end_without_arguments_is_the_keyword) {
  const Parsed p = parse("part {\n  stop\n  go;halt\n}");
  CAD_CHECK(p.ok);
  const std::vector<Statement>& st = p.tree.statements;
  CAD_CHECK(st.size() == 4);
  if (st.size() != 4) return;
  CAD_CHECK(pos_is(st[1], 2, 3, 0, 0));  // stop
  CAD_CHECK(pos_is(st[2], 3, 3, 0, 0));  // go
  CAD_CHECK(pos_is(st[3], 3, 6, 0, 0));  // halt, after the ';'
  CAD_CHECK(pos_is(st[0], 4, 1, 1, 6));
}

CAD_TEST(argument_spanning_lines) {
  // The argument's last token is the ")" on line 3; the statement ends there.
  const Parsed p = parse("part {\n  profile rect(center: (50, 30),\n      size: (40, 12))\n}\n");
  CAD_CHECK(p.ok);
  const std::vector<Statement>& st = p.tree.statements;
  CAD_CHECK(st.size() == 2);
  if (st.size() != 2) return;
  CAD_CHECK(pos_is(st[1], 3, 21, 0, 0));
  // A comment and newline inside the brackets do not move the end past the ")".
  const Parsed q = parse("p f(1, # one\n 2\n) # after\n");
  CAD_CHECK(q.ok && q.tree.statements.size() == 1);
  if (q.ok && q.tree.statements.size() == 1) CAD_CHECK(pos_is(q.tree.statements[0], 3, 1, 0, 0));
}

CAD_TEST(blocks) {
  const Parsed p = parse("part {}");
  CAD_CHECK(p.ok && p.tree.statements.size() == 1);
  if (p.ok) CAD_CHECK(pos_is(p.tree.statements[0], 1, 7, 1, 6));

  // The '{' can be on the statement's line only (a Newline would end the statement), but the '}'
  // can be anywhere; comments after it are not part of the statement.
  const Parsed q = parse("a \"x\" {\n\n  b 1 { }\n} # done\n");
  CAD_CHECK(q.ok && q.tree.statements.size() == 2);
  if (q.ok && q.tree.statements.size() == 2) {
    CAD_CHECK(pos_is(q.tree.statements[0], 4, 1, 1, 7));
    CAD_CHECK(pos_is(q.tree.statements[1], 3, 9, 3, 7));
  }

  // Nested blocks closing on one line: "a { b { c } }".
  const Parsed r = parse("a { b { c } }");
  CAD_CHECK(r.ok && r.tree.statements.size() == 3);
  if (r.ok && r.tree.statements.size() == 3) {
    CAD_CHECK(pos_is(r.tree.statements[0], 1, 13, 1, 3));
    CAD_CHECK(pos_is(r.tree.statements[1], 1, 11, 1, 7));
    CAD_CHECK(pos_is(r.tree.statements[2], 1, 9, 0, 0));
  }
}

CAD_TEST(arguments_then_block) {
  // Several juxtaposed arguments, the last a call: the end is the block's '}', and the open
  // position is the '{' after the arguments.
  const Parsed p = parse("op hole \"m[1..4]\" grid(2, 2) {\n  depth 10\n  }");
  CAD_CHECK(p.ok && p.tree.statements.size() == 2);
  if (p.ok && p.tree.statements.size() == 2) {
    CAD_CHECK(pos_is(p.tree.statements[0], 3, 3, 1, 30));
    CAD_CHECK(pos_is(p.tree.statements[1], 2, 9, 0, 0));  // "10" starts at col 9
  }
}

CAD_TEST(open_brace_after_a_multiline_argument) {
  // The '{' follows an argument that spans lines, so it is on line 2, not the keyword's line.
  const Parsed p = parse("p f(1,\n2) {\n}");
  CAD_CHECK(p.ok && p.tree.statements.size() == 1);
  if (p.ok && p.tree.statements.size() == 1) CAD_CHECK(pos_is(p.tree.statements[0], 3, 1, 2, 4));
}

CAD_TEST(positions_with_crlf_and_tabs) {
  // Columns count bytes; a tab is one column. "\r\n" ends a line like "\n".
  const Parsed p = parse("part\t{\r\n\tdepth\t8\r\n}\r\n");
  CAD_CHECK(p.ok && p.tree.statements.size() == 2);
  if (p.ok && p.tree.statements.size() == 2) {
    CAD_CHECK(pos_is(p.tree.statements[0], 3, 1, 1, 6));
    CAD_CHECK(pos_is(p.tree.statements[1], 2, 8, 0, 0));
  }
}
