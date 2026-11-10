// expr_limits_test.cpp — acceptance tests for T-028: at most 4096 nodes per parse_expression call.
//
// - the limit is exact for operator chains, member chains, call arguments and index chains: 4096
//   nodes parse, 4097 fail with "expression too long" at the token the task names;
// - nodes already in the vector do not count;
// - the largest accepted trees are walked by to_sexpr and format_expr without exhausting the stack
//   (the reason for the limit; this test runs under asan in CI, where frames are largest);
// - parse_file passes the diagnostic through.
#include "cad/lang/ast.hpp"
#include "cad/lang/expr_format.hpp"
#include "cad/lang/expr_parser.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

using namespace cad::lang;

namespace {

struct Result {
  bool ok = false;
  std::vector<Expr> nodes;
  ExprId root = 0;
  std::vector<Diagnostic> diags;
  bool at_end = false;
};

Result parse(const std::string& src, std::size_t prefill = 0) {
  Result r;
  r.nodes.resize(prefill);
  const std::vector<Token> tokens = tokenize(src);
  std::size_t pos = 0;
  const std::optional<ExprId> root = parse_expression(tokens, pos, r.nodes, r.diags);
  r.ok = root.has_value();
  if (root) {
    r.root = *root;
    r.at_end = tokens[pos].kind == TokenKind::End;
  }
  return r;
}

std::string sum_of_ones(int terms) {  // "1+1+...+1": 2 * terms - 1 nodes
  std::string s = "1";
  for (int i = 1; i < terms; ++i) s += "+1";
  return s;
}

std::string member_chain(int dots) {  // "a.b.b...": dots + 1 nodes
  std::string s = "a";
  for (int i = 0; i < dots; ++i) s += ".b";
  return s;
}

bool failed_with(const Result& r, std::uint32_t line, std::uint32_t column) {
  return !r.ok && r.diags.size() == 1 && r.diags[0].message == "expression too long" &&
         r.diags[0].line == line && r.diags[0].column == column;
}

}  // namespace

CAD_TEST(operator_chain_limit_is_exact) {
  const Result ok = parse(sum_of_ones(2048));  // 4095 nodes
  CAD_CHECK(ok.ok && ok.at_end && ok.nodes.size() == 4095 && ok.diags.empty());
  // 2049 terms: 4097 nodes. The 4097th is the last Binary, appended after the last "1" (token 4096,
  // column 4097) is parsed, so the error is at End, column 4098.
  CAD_CHECK(failed_with(parse(sum_of_ones(2049)), 1, 4098));
  // With more terms the error is at the same place: the "+" at column 4098.
  CAD_CHECK(failed_with(parse(sum_of_ones(3000)), 1, 4098));
  CAD_CHECK(failed_with(parse(sum_of_ones(1000000)), 1, 4098));  // the crash case from review
  // Products count the same way: "2*2*...": 2049 factors fail at column 4098.
  std::string prod = "2";
  for (int i = 1; i < 2049; ++i) prod += "*2";
  CAD_CHECK(failed_with(parse(prod), 1, 4098));
}

CAD_TEST(exactly_4096_nodes_parse) {
  // "1+1+...+1" makes odd counts, so add a unary sign: "-1+1+...": 2048 terms + 1 Unary = 4096.
  const Result r = parse("-" + sum_of_ones(2048));
  CAD_CHECK(r.ok && r.at_end && r.nodes.size() == 4096);
  // One more node (a second unary on the last term) fails: the 4097th node is that Unary, appended
  // after its operand "1" (last token before End) is parsed: End is at column 1 + 4096 + 1 + 1.
  // Text: "-" (col 1) then "1+1+...+1" with the last "1" preceded by "-": "-1+...+-1".
  std::string s = "-" + sum_of_ones(2047) + "+-1";  // 2048 Numbers, 2047 Binary, 2 Unary = 4097
  // Order of appends: ..., the last "1" (Number, node 4094), its Unary (node 4095), then the last
  // Binary (node 4096, the 4097th): appended after the operand, at End.
  // Columns: "-" 1, then 2047 terms "1+...+1" use 4093 columns (2..4094), "+" 4095, "-" 4096,
  // "1" 4097, End 4098.
  CAD_CHECK(failed_with(parse(s), 1, 4098));
}

CAD_TEST(unary_node_counts) {
  // "-a.b.b..." with 4095 dots: a and 4095 Members are 4096 nodes; the Unary is the 4097th,
  // appended after its operand: "-" 1, "a" 2, each ".b" 2 columns, last "b" 8192, End 8193.
  CAD_CHECK(failed_with(parse("-" + member_chain(4095)), 1, 8193));
  const Result ok = parse("-" + member_chain(4094));
  CAD_CHECK(ok.ok && ok.at_end && ok.nodes.size() == 4096);
}

CAD_TEST(member_chain_limit_is_exact) {
  const Result ok = parse(member_chain(4095));  // 4096 nodes
  CAD_CHECK(ok.ok && ok.at_end && ok.nodes.size() == 4096);
  // 4096 dots: the 4097th node is the Member for the last ".b"; "a" is column 1 and each ".b" takes
  // two columns, so the last "b" is column 8193 and End column 8194.
  CAD_CHECK(failed_with(parse(member_chain(4096)), 1, 8194));
  CAD_CHECK(failed_with(parse(member_chain(100000)), 1, 8194));  // then the next "." at 8194
}

CAD_TEST(call_and_index_nodes_count) {
  // f(1, 1, ..., 1) with k arguments: f, k Numbers, 1 Call = k + 2 nodes. k = 4094: 4096 nodes.
  std::string call = "f(1";
  for (int i = 1; i < 4094; ++i) call += ",1";
  const Result ok = parse(call + ")");
  CAD_CHECK(ok.ok && ok.at_end && ok.nodes.size() == 4096);
  // k = 4095: the 4097th node is the Call, appended after the ")" is consumed: at End.
  // Columns: "f(" 1-2, "1" 3, then 4094 times ",1" (columns 4..8191), ")" 8192, End 8193.
  std::string call2 = "f(1";
  for (int i = 1; i < 4095; ++i) call2 += ",1";
  CAD_CHECK(failed_with(parse(call2 + ")"), 1, 8193));
  // Index chain a[0][0]...: "a" then each "[0]" adds a Number and an Index (2 nodes).
  // 2047 indexes: 1 + 4094 = 4095 nodes; 2048 indexes: 4097, failing at the last Index, appended
  // after its "]" is consumed: "a" 1, each "[0]" 3 columns, last "]" at 1 + 3 * 2048, End after it.
  std::string idx = "a";
  for (int i = 0; i < 2047; ++i) idx += "[0]";
  const Result iok = parse(idx);
  CAD_CHECK(iok.ok && iok.at_end && iok.nodes.size() == 4095);
  CAD_CHECK(failed_with(parse(idx + "[0]"), 1, 1 + 3 * 2048 + 1));
}

CAD_TEST(tuple_node_counts) {
  // (1, 1, ..., 1) with k elements: k Numbers and one Tuple. k = 4095: 4096 nodes.
  std::string t = "(1";
  for (int i = 1; i < 4095; ++i) t += ",1";
  const Result ok = parse(t + ")");
  CAD_CHECK(ok.ok && ok.at_end && ok.nodes.size() == 4096);
  // k = 4096: the Tuple is the 4097th, appended after the ")": "(" 1, "1" 2, 4095 times ",1"
  // (columns 3..8192), ")" 8193, End 8194.
  CAD_CHECK(failed_with(parse(t + ",1)"), 1, 8194));
}

CAD_TEST(error_inside_brackets_skips_newlines) {
  // The failing token is found with peek(), so inside brackets a Newline before it is skipped:
  // "(1+1+...+1\n)" with 2049 terms fails at the ")" on line 2, column 1.
  CAD_CHECK(failed_with(parse("(" + sum_of_ones(2049) + "\n)"), 2, 1));
  // A Member is appended right after its name is consumed, before anything looks further, so
  // here the token at pos is the Newline itself; peek() must skip it: the error is at the ")".
  CAD_CHECK(failed_with(parse("(" + member_chain(4096) + "\n)"), 2, 1));
}

CAD_TEST(existing_nodes_do_not_count) {
  const Result r = parse(sum_of_ones(2048), 10000);  // 10000 nodes already present
  CAD_CHECK(r.ok && r.at_end && r.nodes.size() == 10000 + 4095);
  CAD_CHECK(failed_with(parse(sum_of_ones(2049), 10000), 1, 4098));
}

CAD_TEST(largest_trees_are_safe_to_walk) {
  // The deepest trees the limit allows: chains of 4096 nodes, depth about 4096 (operator chain
  // 2048 levels, member chain 4096). Walking them recursively must not overflow the stack.
  const Result a = parse(sum_of_ones(2048));
  const Result b = parse(member_chain(4095));
  CAD_CHECK(a.ok && b.ok);
  CAD_CHECK(format_expr(a.nodes, a.root) == [] {
    std::string s = "1";
    for (int i = 1; i < 2048; ++i) s += " + 1";
    return s;
  }());
  CAD_CHECK(format_expr(b.nodes, b.root) == member_chain(4095));
  // Left-nested: "(+ (+ ... (+ 1 1) ... 1) 1)" = 2047 "(+ ", one "1", 2047 " 1)".
  std::string sa;
  for (int i = 0; i < 2047; ++i) sa += "(+ ";
  sa += "1";
  for (int i = 0; i < 2047; ++i) sa += " 1)";
  CAD_CHECK(to_sexpr(a.nodes, a.root) == sa);
  // "(. (. ... (. a b) ... b) b)" = 4095 "(. ", "a", 4095 " b)".
  std::string sb;
  for (int i = 0; i < 4095; ++i) sb += "(. ";
  sb += "a";
  for (int i = 0; i < 4095; ++i) sb += " b)";
  CAD_CHECK(to_sexpr(b.nodes, b.root) == sb);
}

CAD_TEST(parse_file_reports_it) {
  const std::string src = "depth " + sum_of_ones(2049) + "\n";
  const std::vector<Token> tokens = tokenize(src);
  SyntaxTree tree;
  std::vector<Diagnostic> diags;
  CAD_CHECK(!parse_file(tokens, tree, diags));
  // "depth " is 6 columns; the expression starts at column 7, so its End-equivalent (the Newline
  // after the last "1") is at column 6 + 4098 = 4104.
  CAD_CHECK(diags.size() == 1 && diags[0].message == "expression too long" && diags[0].line == 1 &&
            diags[0].column == 4104);
}
