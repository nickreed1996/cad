// parser_test.cpp — acceptance tests for T-023: parse_file in cad/lang/parser.hpp.
//
// Source text goes through tokenize() and parse_file(). A tree is compared as a string built by the
// helper below: a statement prints as "(keyword arg arg ...)", with its block, if any, as
// " {child child}" before the closing parenthesis, and arguments in to_sexpr() form (T-017).
// Errors are compared as "error L:C message".
#include "cad/lang/ast.hpp"
#include "cad/lang/expr_parser.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

using cad::lang::Diagnostic;
using cad::lang::StmtId;
using cad::lang::SyntaxTree;
using cad::lang::Token;
namespace l = cad::lang;

namespace {

std::string print(const SyntaxTree& t, StmtId id) {
  const l::Statement& s = t.statements[id];
  std::string out = "(" + s.keyword;
  for (const l::ExprId a : s.args) {
    out += " " + l::to_sexpr(t.exprs, a);
  }
  if (s.has_block) {
    out += " {";
    for (std::size_t i = 0; i < s.body.size(); ++i) {
      out += (i == 0 ? "" : " ") + print(t, s.body[i]);
    }
    out += "}";
  }
  return out + ")";
}

struct Result {
  bool ok = false;
  SyntaxTree tree;
  std::vector<Diagnostic> diags;
};

Result run(std::string_view src) {
  Result r;
  const std::vector<Token> tokens = l::tokenize(src);
  r.ok = l::parse_file(tokens, r.tree, r.diags);
  return r;
}

// The tree, or "error L:C message"; "BAD: ..." when the result breaks the contract.
std::string parse(std::string_view src) {
  const Result r = run(src);
  if (!r.ok) {
    if (r.diags.size() != 1) return "BAD: " + std::to_string(r.diags.size()) + " diagnostics";
    const Diagnostic& d = r.diags[0];
    return "error " + std::to_string(d.line) + ":" + std::to_string(d.column) + " " + d.message;
  }
  if (!r.diags.empty()) return "BAD: diagnostics on success";
  return print(r.tree, r.tree.root);
}

}  // namespace

CAD_TEST(single_statements) {
  CAD_CHECK(parse("part") == "(part)");
  CAD_CHECK(parse("part \"bracket\"") == "(part \"bracket\")");
  CAD_CHECK(parse("part {}") == "(part {})");
  CAD_CHECK(parse("part \"x\" { }") == "(part \"x\" {})");
  CAD_CHECK(parse("type tapped \"M5x0.8\"") == "(type tapped \"M5x0.8\")");  // juxtaposed: 2 args
  CAD_CHECK(parse("depth 8 + 2 * w") == "(depth (+ 8 (* 2 w)))");
  CAD_CHECK(parse("access +Z") == "(access (+ Z))");
  CAD_CHECK(parse("move -3 4") == "(move (- 3) 4)");  // a sign starts a new argument here
  CAD_CHECK(parse("at mount[3].bore 2mm") == "(at (. ([] mount 3) bore) 2mm)");
}

CAD_TEST(the_grammar_example) {
  const char* src =
      "part \"bracket\" {\n"
      "  units mm\n"
      "  material \"6061-T6\"\n"
      "  process mill_3axis { stock block(100, 60, 20) }\n"
      "\n"
      "  setup top { access +Z }\n"
      "\n"
      "  op pocket \"cable_slot\" {\n"
      "    setup top\n"
      "    profile rect(center: (50, 30), size: (40, 12))\n"
      "    depth 8\n"
      "    corner_radius 3        # >= 6mm endmill radius\n"
      "  }\n"
      "}\n";
  CAD_CHECK(parse(src) ==
            "(part \"bracket\" {(units mm) (material \"6061-T6\") "
            "(process mill_3axis {(stock (call block 100 60 20))}) (setup top {(access (+ Z))}) "
            "(op pocket \"cable_slot\" {(setup top) "
            "(profile (call rect center:(tuple 50 30) size:(tuple 40 12))) (depth 8) "
            "(corner_radius 3)})})");
}

CAD_TEST(separators) {
  CAD_CHECK(parse("\n\n;part\n;\n") == "(part)");
  CAD_CHECK(parse("part { a b; c }") == "(part {(a b) (c)})");
  CAD_CHECK(parse("part {\n\n a\n;\n b \n}") == "(part {(a) (b)})");
  CAD_CHECK(parse("part {;;;}") == "(part {})");
  CAD_CHECK(parse("part { depth 8 }") == "(part {(depth 8)})");  // ends directly at }
  CAD_CHECK(parse("part { a {b {c}} }") == "(part {(a {(b {(c)})})})");
  CAD_CHECK(parse("part { a {} ; b {} }") == "(part {(a {}) (b {})})");
  CAD_CHECK(parse("part {}\n") == "(part {})");
  CAD_CHECK(parse("part {\r\n a\r\n}\r\n") == "(part {(a)})");  // CRLF is a newline
  // A block must open on the statement's line: after "part" and a newline, "{" starts nothing.
  CAD_CHECK(parse("part\n{ a }") == "error 2:1 expected end of file");
}

CAD_TEST(arguments_wrap_inside_brackets) {
  CAD_CHECK(parse("profile rect(center: (50, 30),\n        size: (40, 12))") ==
            "(profile (call rect center:(tuple 50 30) size:(tuple 40 12)))");
  CAD_CHECK(parse("part {\n  pattern grid(\n    2, # columns\n    3\n  )\n}") ==
            "(part {(pattern (call grid 2 3))})");
  // Outside brackets a newline ends the statement.
  CAD_CHECK(parse("part {\n depth 8\n + 2\n}") == "error 3:2 expected a statement keyword");
}

CAD_TEST(comments_are_collected_and_ignored) {
  const char* src =
      "# header comment\n"
      "part \"x\" { # after brace\n"
      "  depth 8 # clears the head\n"
      "  # own line\n"
      "  pattern grid(2, # inside brackets\n"
      "               3)\n"
      "}  # last";
  const Result r = run(src);
  CAD_REQUIRE(r.ok);
  CAD_CHECK(print(r.tree, r.tree.root) == "(part \"x\" {(depth 8) (pattern (call grid 2 3))})");
  CAD_REQUIRE(r.tree.comments.size() == 6);
  CAD_CHECK(r.tree.comments[0].text == "# header comment");
  CAD_CHECK(r.tree.comments[0].line == 1 && r.tree.comments[0].column == 1);
  CAD_CHECK(r.tree.comments[1].text == "# after brace");
  CAD_CHECK(r.tree.comments[1].line == 2 && r.tree.comments[1].column == 12);
  CAD_CHECK(r.tree.comments[2].text == "# clears the head");
  CAD_CHECK(r.tree.comments[2].line == 3 && r.tree.comments[2].column == 11);
  CAD_CHECK(r.tree.comments[3].text == "# own line");
  CAD_CHECK(r.tree.comments[3].line == 4 && r.tree.comments[3].column == 3);
  CAD_CHECK(r.tree.comments[4].text == "# inside brackets");
  CAD_CHECK(r.tree.comments[4].line == 5 && r.tree.comments[4].column == 19);
  CAD_CHECK(r.tree.comments[5].text == "# last");
  CAD_CHECK(r.tree.comments[5].line == 7 && r.tree.comments[5].column == 4);
  CAD_CHECK(run("part").tree.comments.empty());
  CAD_CHECK(parse("part # c\n") == "(part)");
  CAD_CHECK(parse("part { a # c\n b }") == "(part {(a) (b)})");
}

CAD_TEST(statement_records) {
  const Result r = run("part \"p\" {\n  a 1 2\n  b {\n    c x\n  }\n  d\n}");
  CAD_REQUIRE(r.ok);
  const auto& st = r.tree.statements;
  CAD_REQUIRE(st.size() == 5);
  CAD_CHECK(r.tree.root == 0);
  // Pre-order: part, a, b, c, d.
  CAD_CHECK(st[0].keyword == "part" && st[1].keyword == "a" && st[2].keyword == "b" &&
            st[3].keyword == "c" && st[4].keyword == "d");
  CAD_CHECK(st[0].body == (std::vector<StmtId>{1, 2, 4}));
  CAD_CHECK(st[2].body == (std::vector<StmtId>{3}));
  CAD_CHECK(st[0].has_block && st[2].has_block);
  CAD_CHECK(!st[1].has_block && st[1].body.empty() && !st[3].has_block && !st[4].has_block);
  CAD_CHECK(st[0].line == 1 && st[0].column == 1);
  CAD_CHECK(st[1].line == 2 && st[1].column == 3);
  CAD_CHECK(st[3].line == 4 && st[3].column == 5);
  CAD_CHECK(st[4].line == 6 && st[4].column == 3);
  // Arguments index the shared expression vector, in order.
  CAD_REQUIRE(st[0].args.size() == 1 && st[1].args.size() == 2 && st[3].args.size() == 1);
  CAD_CHECK(l::to_sexpr(r.tree.exprs, st[0].args[0]) == "\"p\"");
  CAD_CHECK(l::to_sexpr(r.tree.exprs, st[1].args[0]) == "1");
  CAD_CHECK(l::to_sexpr(r.tree.exprs, st[1].args[1]) == "2");
  CAD_CHECK(l::to_sexpr(r.tree.exprs, st[3].args[0]) == "x");
  CAD_CHECK(r.tree.exprs.size() == 4);
  CAD_CHECK(st[1].args[0] < st[1].args[1] && st[1].args[1] < st[3].args[0]);
  CAD_CHECK(r.tree.exprs[st[3].args[0]].line == 4 && r.tree.exprs[st[3].args[0]].column == 7);
}

CAD_TEST(file_level_errors) {
  CAD_CHECK(parse("") == "error 1:1 expected a statement keyword");
  CAD_CHECK(parse("\n\n  ;") == "error 3:4 expected a statement keyword");
  CAD_CHECK(parse("# only a comment\n") == "error 2:1 expected a statement keyword");
  CAD_CHECK(parse("3 x") == "error 1:1 expected a statement keyword");
  CAD_CHECK(parse("}") == "error 1:1 expected a statement keyword");
  CAD_CHECK(parse("part\npart") == "error 2:1 expected end of file");
  CAD_CHECK(parse("part {}\n\nfoo {}") == "error 3:1 expected end of file");
  CAD_CHECK(parse("part {}\n}") == "error 2:1 expected end of file");
  CAD_CHECK(parse("part }") == "error 1:6 expected a newline or ';'");
  CAD_CHECK(parse("part {} }") == "error 1:9 expected a newline or ';'");
  CAD_CHECK(parse("part {} x") == "error 1:9 expected a newline or ';'");
}

CAD_TEST(block_errors) {
  CAD_CHECK(parse("part {") == "error 1:7 expected '}'");
  CAD_CHECK(parse("part {\n  a b c") == "error 2:8 expected '}'");
  CAD_CHECK(parse("part {\n  a {\n") == "error 3:1 expected '}'");
  CAD_CHECK(parse("part { a } b }") == "error 1:12 expected a newline or ';'");
  CAD_CHECK(parse("part { a {} b }") == "error 1:13 expected a newline or ';'");
  CAD_CHECK(parse("part { 3 }") == "error 1:8 expected a statement keyword");
  CAD_CHECK(parse("part { \"s\" }") == "error 1:8 expected a statement keyword");
  CAD_CHECK(parse("part { ( }") == "error 1:8 expected a statement keyword");
}

CAD_TEST(argument_errors) {
  CAD_CHECK(parse("edges a & b") == "error 1:9 '&' is reserved for later use");
  CAD_CHECK(parse("width = 3") == "error 1:7 '=' is reserved for later use");
  CAD_CHECK(parse("part { x & }") == "error 1:10 '&' is reserved for later use");
  CAD_CHECK(parse("depth 8)") == "error 1:8 expected an expression");
  CAD_CHECK(parse("depth 8,") == "error 1:8 expected an expression");
  CAD_CHECK(parse("depth f(1).x") == "error 1:11 expected an expression");
  CAD_CHECK(parse("depth (1, 2") == "error 1:12 expected ',' or ')'");
  CAD_CHECK(parse("depth a.") == "error 1:9 expected a name after '.'");
  CAD_CHECK(parse("depth - - 3") == "error 1:9 expected an expression");
  CAD_CHECK(parse("part { f(a & b) }") == "error 1:12 expected ',' or ')'");  // inside: parser's job
}

CAD_TEST(error_tokens_report_their_own_message) {
  CAD_CHECK(parse("@") == "error 1:1 unexpected character");
  CAD_CHECK(parse("part \"abc") == "error 1:6 unterminated string");          // via parse_expression
  CAD_CHECK(parse("part { @ }") == "error 1:8 unexpected character");         // statement start
  CAD_CHECK(parse("part {} @") == "error 1:9 unexpected character");          // after the root
  CAD_CHECK(parse("part {}\n@") == "error 2:1 unexpected character");         // file end check
  CAD_CHECK(parse("part { a {} @ }") == "error 1:13 unexpected character");   // after a statement
  CAD_CHECK(parse("part \"a\\q\"") == "error 1:6 invalid escape");
}

CAD_TEST(nesting_limit) {
  // 64 nested blocks are allowed; opening a 65th is refused at its "{".
  std::string ok = "a";
  std::string bad = "a";
  for (int i = 0; i < 64; ++i) {
    ok += " {a";
  }
  for (int i = 0; i < 64; ++i) {
    ok += "}";
  }
  for (int i = 0; i < 65; ++i) {
    bad += " {a";
  }
  for (int i = 0; i < 65; ++i) {
    bad += "}";
  }
  const Result r = run(ok);
  CAD_CHECK(r.ok && r.tree.statements.size() == 65);
  // "a {a {a ...": the i-th "{" is at column 3i, so the 65th is at column 195.
  CAD_CHECK(parse(bad) == "error 1:195 statements nested too deeply");
  // The limit is on depth, not on the number of blocks: 100 sibling blocks are fine.
  std::string wide = "part {";
  for (int i = 0; i < 100; ++i) {
    wide += " a {};";
  }
  wide += " }";
  const Result w = run(wide);
  CAD_CHECK(w.ok && w.tree.statements.size() == 101);
  // Very deep input fails cleanly instead of overflowing the stack.
  std::string deep = "a";
  for (int i = 0; i < 100000; ++i) {
    deep += "{a";
  }
  CAD_CHECK(parse(deep).rfind("error 1:", 0) == 0);
}

CAD_TEST(diagnostics_are_appended_never_replaced) {
  const std::vector<Token> good = l::tokenize("part { a }");
  SyntaxTree t1;
  std::vector<Diagnostic> d1{Diagnostic{9, 9, "earlier"}};
  CAD_CHECK(l::parse_file(good, t1, d1));
  CAD_CHECK(d1.size() == 1 && d1[0].message == "earlier");
  const std::vector<Token> badt = l::tokenize("part {");
  SyntaxTree t2;
  std::vector<Diagnostic> d2{Diagnostic{9, 9, "earlier"}};
  CAD_CHECK(!l::parse_file(badt, t2, d2));
  CAD_REQUIRE(d2.size() == 2);
  CAD_CHECK(d2[0].message == "earlier" && d2[1].message == "expected '}'");
}

CAD_TEST(random_token_soup_never_breaks_the_contract) {
  // Random sequences of fragments: every result is either a success with no diagnostic or a failure
  // with exactly one. Under the asan preset this also checks for out-of-bounds reads.
  const char* frags[] = {"part", " ", "\n", ";", "{", "}", "(", ")", "[", "]", ",", ":", ".", "&",
                         "=", "+", "-", "*", "/", "x", "8", "2mm", "\"s\"", "# c\n", "@", "\"",
                         "f(", "a.b", "n:", "\t"};
  constexpr std::size_t kFrags = sizeof(frags) / sizeof(frags[0]);
  std::uint64_t s = 99;
  int broken = 0;
  int ok = 0;
  for (int i = 0; i < 20000; ++i) {
    std::string src;
    s = s * 6364136223846793005ULL + 1442695040888963407ULL;
    const int len = static_cast<int>((s >> 33) % 24);
    for (int k = 0; k < len; ++k) {
      s = s * 6364136223846793005ULL + 1442695040888963407ULL;
      src += frags[(s >> 33) % kFrags];
    }
    const Result r = run(src);
    if (r.ok) {
      ++ok;
      broken += r.diags.empty() ? 0 : 1;
      broken += r.tree.statements.empty() ? 1 : 0;
    } else {
      broken += (r.diags.size() == 1) ? 0 : 1;
    }
  }
  CAD_CHECK(broken == 0);
  CAD_CHECK(ok > 0);
}
