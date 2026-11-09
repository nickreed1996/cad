// lexer_test.cpp — acceptance tests for T-012: the part-file lexer in cad/lang/lexer.hpp.
//
// Follows docs/lang/grammar.md "Lexical structure": token kinds and exact source text, 1-based
// line/column positions, number values (parsed with std::from_chars, so exact) and units, string
// escapes, comments, CRLF newlines, and every error case.
#include "cad/lang/lexer.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

using cad::lang::Token;
using cad::lang::TokenKind;
namespace l = cad::lang;

namespace {

std::vector<TokenKind> kinds(const std::vector<Token>& tokens) {
  std::vector<TokenKind> out;
  for (const Token& t : tokens) out.push_back(t.kind);
  return out;
}

bool same(const std::vector<TokenKind>& a, const std::vector<TokenKind>& b) { return a == b; }

}  // namespace

CAD_TEST(empty_input_is_just_end) {
  const std::vector<Token> t = l::tokenize("");
  CAD_REQUIRE(t.size() == 1);
  CAD_CHECK(t[0].kind == TokenKind::End);
  CAD_CHECK(t[0].text.empty());
  CAD_CHECK(t[0].line == 1 && t[0].column == 1);
}

CAD_TEST(statement_tokens_and_text) {
  const std::vector<Token> t = l::tokenize("op pocket \"cable_slot\" {\n  depth 8\n}\n");
  CAD_REQUIRE(same(kinds(t), {TokenKind::Identifier, TokenKind::Identifier, TokenKind::String,
                              TokenKind::LBrace, TokenKind::Newline, TokenKind::Identifier,
                              TokenKind::Number, TokenKind::Newline, TokenKind::RBrace,
                              TokenKind::Newline, TokenKind::End}));
  CAD_CHECK(t[0].text == "op");
  CAD_CHECK(t[1].text == "pocket");
  CAD_CHECK(t[2].text == "\"cable_slot\"");  // string text includes the quotes
  CAD_CHECK(t[5].text == "depth");
  CAD_CHECK(t[6].text == "8");
}

CAD_TEST(every_punctuation_kind) {
  const std::vector<Token> t = l::tokenize("{}()[],;:.&=+-*/");
  CAD_REQUIRE(same(kinds(t), {TokenKind::LBrace, TokenKind::RBrace, TokenKind::LParen,
                              TokenKind::RParen, TokenKind::LBracket, TokenKind::RBracket,
                              TokenKind::Comma, TokenKind::Semicolon, TokenKind::Colon,
                              TokenKind::Dot, TokenKind::Ampersand, TokenKind::Equals,
                              TokenKind::Plus, TokenKind::Minus, TokenKind::Star, TokenKind::Slash,
                              TokenKind::End}));
  for (std::size_t i = 0; i + 1 < t.size(); ++i) CAD_CHECK(t[i].text.size() == 1);
}

CAD_TEST(positions_are_one_based_line_and_byte_column) {
  const std::vector<Token> t = l::tokenize("a  bc\n\tdef \"x\"\n");
  // a(1,1) bc(1,4) NL(1,6) def(2,2) "x"(2,6) NL(2,9) End(3,1)
  CAD_REQUIRE(t.size() == 7);
  CAD_CHECK(t[0].line == 1 && t[0].column == 1);
  CAD_CHECK(t[1].line == 1 && t[1].column == 4);
  CAD_CHECK(t[2].line == 1 && t[2].column == 6);
  CAD_CHECK(t[3].line == 2 && t[3].column == 2);  // a tab is one byte
  CAD_CHECK(t[4].line == 2 && t[4].column == 6);
  CAD_CHECK(t[5].line == 2 && t[5].column == 9);
  CAD_CHECK(t[6].kind == TokenKind::End);
  CAD_CHECK(t[6].line == 3 && t[6].column == 1);
}

CAD_TEST(identifiers) {
  const std::vector<Token> t = l::tokenize("mill_3axis _x Z corner_radius M5x0");
  CAD_REQUIRE(t.size() == 6);
  for (std::size_t i = 0; i < 5; ++i) CAD_CHECK(t[i].kind == TokenKind::Identifier);
  CAD_CHECK(t[0].text == "mill_3axis");
  CAD_CHECK(t[1].text == "_x");
  CAD_CHECK(t[4].text == "M5x0");
}

CAD_TEST(numbers_values_and_units) {
  const std::vector<Token> t = l::tokenize("8 0.5 1e-3 2.5E+2 10mm 30deg 0.1in 7e");
  CAD_REQUIRE(t.size() == 9);
  for (std::size_t i = 0; i < 8; ++i) CAD_CHECK(t[i].kind == TokenKind::Number);
  CAD_CHECK_EXACT(t[0].number, 8.0);
  CAD_CHECK(t[0].unit.empty());
  CAD_CHECK_EXACT(t[1].number, 0.5);
  CAD_CHECK_EXACT(t[2].number, 1e-3);
  CAD_CHECK_EXACT(t[3].number, 250.0);
  CAD_CHECK_EXACT(t[4].number, 10.0);
  CAD_CHECK(t[4].unit == "mm");
  CAD_CHECK(t[4].text == "10mm");  // text covers number and unit
  CAD_CHECK_EXACT(t[5].number, 30.0);
  CAD_CHECK(t[5].unit == "deg");
  CAD_CHECK_EXACT(t[6].number, 0.1);  // from_chars: the correctly rounded double for 0.1
  CAD_CHECK(t[6].unit == "in");
  // 'e' not followed by digits is not an exponent: it is the unit "e".
  CAD_CHECK_EXACT(t[7].number, 7.0);
  CAD_CHECK(t[7].unit == "e");
}

CAD_TEST(number_boundaries) {
  // "1." is the number 1 then a dot; ".5" is a dot then the number 5; signs are separate tokens.
  std::vector<Token> t = l::tokenize("1. .5 -3");
  CAD_REQUIRE(same(kinds(t), {TokenKind::Number, TokenKind::Dot, TokenKind::Dot, TokenKind::Number,
                              TokenKind::Minus, TokenKind::Number, TokenKind::End}));
  CAD_CHECK_EXACT(t[0].number, 1.0);
  CAD_CHECK_EXACT(t[3].number, 5.0);
  CAD_CHECK_EXACT(t[5].number, 3.0);
  // An uppercase letter after a number is not a unit: it starts an identifier.
  t = l::tokenize("4Z");
  CAD_REQUIRE(same(kinds(t), {TokenKind::Number, TokenKind::Identifier, TokenKind::End}));
  CAD_CHECK(t[0].unit.empty());
  CAD_CHECK(t[1].text == "Z");
  // A unit stops at the first non-lowercase character.
  t = l::tokenize("3mm2");
  CAD_REQUIRE(same(kinds(t), {TokenKind::Number, TokenKind::Number, TokenKind::End}));
  CAD_CHECK(t[0].unit == "mm");
  CAD_CHECK_EXACT(t[1].number, 2.0);
}

CAD_TEST(strings_and_escapes) {
  const std::vector<Token> t = l::tokenize(R"("a\"b" "x\\y" "tab\there" "nl\n" "")");
  CAD_REQUIRE(t.size() == 6);
  for (std::size_t i = 0; i < 5; ++i) CAD_CHECK(t[i].kind == TokenKind::String);
  CAD_CHECK(t[0].text == R"("a\"b")");
  const std::optional<std::string> a = l::decode_string(t[0].text);
  const std::optional<std::string> b = l::decode_string(t[1].text);
  const std::optional<std::string> c = l::decode_string(t[2].text);
  const std::optional<std::string> d = l::decode_string(t[3].text);
  const std::optional<std::string> e = l::decode_string(t[4].text);
  CAD_REQUIRE(a && b && c && d && e);
  CAD_CHECK(*a == "a\"b");
  CAD_CHECK(*b == "x\\y");
  CAD_CHECK(*c == "tab\there");
  CAD_CHECK(*d == "nl\n");
  CAD_CHECK(e->empty());
  // UTF-8 inside strings is passed through untouched.
  const std::vector<Token> u = l::tokenize("\"\xC3\xA9t\xC3\xA9\"");
  CAD_REQUIRE(u.size() == 2 && u[0].kind == TokenKind::String);
  CAD_CHECK(*l::decode_string(u[0].text) == "\xC3\xA9t\xC3\xA9");
}

CAD_TEST(decode_string_rejects_bad_input) {
  CAD_CHECK(!l::decode_string("abc").has_value());      // no quotes
  CAD_CHECK(!l::decode_string("\"abc").has_value());    // no closing quote
  CAD_CHECK(!l::decode_string("\"a\\qb\"").has_value());  // unknown escape
  CAD_CHECK(!l::decode_string("").has_value());
}

CAD_TEST(comments_are_tokens_without_the_newline) {
  const std::vector<Token> t = l::tokenize("depth 8  # clears the head\nx");
  CAD_REQUIRE(same(kinds(t), {TokenKind::Identifier, TokenKind::Number, TokenKind::Comment,
                              TokenKind::Newline, TokenKind::Identifier, TokenKind::End}));
  CAD_CHECK(t[2].text == "# clears the head");
  CAD_CHECK(t[2].column == 10);
  // A comment at end of input, and characters inside a comment that are not tokens.
  const std::vector<Token> e = l::tokenize("# é \"unterminated @");
  CAD_REQUIRE(same(kinds(e), {TokenKind::Comment, TokenKind::End}));
}

CAD_TEST(crlf_is_one_newline) {
  const std::vector<Token> t = l::tokenize("a\r\nb");
  CAD_REQUIRE(same(kinds(t), {TokenKind::Identifier, TokenKind::Newline, TokenKind::Identifier,
                              TokenKind::End}));
  CAD_CHECK(t[1].text == "\r\n");
  CAD_CHECK(t[2].line == 2 && t[2].column == 1);
}

CAD_TEST(errors_are_tokens_and_lexing_continues) {
  // Unexpected character.
  std::vector<Token> t = l::tokenize("a @ b");
  CAD_REQUIRE(same(kinds(t), {TokenKind::Identifier, TokenKind::Error, TokenKind::Identifier,
                              TokenKind::End}));
  CAD_CHECK(t[1].text == "@");
  CAD_CHECK(!t[1].message.empty());
  CAD_CHECK(t[1].column == 3);
  // A lone carriage return is an unexpected character.
  t = l::tokenize("a\rb");
  CAD_REQUIRE(same(kinds(t), {TokenKind::Identifier, TokenKind::Error, TokenKind::Identifier,
                              TokenKind::End}));
  // Unterminated string: runs to the end of the line, then lexing continues on the next line.
  t = l::tokenize("x \"abc\ny");
  CAD_REQUIRE(same(kinds(t), {TokenKind::Identifier, TokenKind::Error, TokenKind::Newline,
                              TokenKind::Identifier, TokenKind::End}));
  CAD_CHECK(t[1].text == "\"abc");
  // Invalid escape: the whole string becomes one error token.
  t = l::tokenize(R"("a\qb" z)");
  CAD_REQUIRE(same(kinds(t), {TokenKind::Error, TokenKind::Identifier, TokenKind::End}));
  CAD_CHECK(t[0].text == R"("a\qb")");
  // A run of non-ASCII bytes outside strings and comments is one error token.
  t = l::tokenize("a \xC3\xA9\xC3\xA9 b");
  CAD_REQUIRE(same(kinds(t), {TokenKind::Identifier, TokenKind::Error, TokenKind::Identifier,
                              TokenKind::End}));
  CAD_CHECK(t[1].text.size() == 4);
  // A number too large for a double.
  t = l::tokenize("1e999");
  CAD_REQUIRE(same(kinds(t), {TokenKind::Error, TokenKind::End}));
  CAD_CHECK(t[0].text == "1e999");
}

CAD_TEST(whole_example_file) {
  const std::string_view src =
      "part \"bracket\" {\n"
      "  units mm\n"
      "  process mill_3axis { stock block(100, 60, 20) }\n"
      "  setup top { access +Z }\n"
      "  op pocket \"cable_slot\" {\n"
      "    profile rect(center: (50, 30), size: (40, 12))\n"
      "    corner_radius 3        # >= 6mm endmill radius\n"
      "  }\n"
      "}\n";
  const std::vector<Token> t = l::tokenize(src);
  int errors = 0;
  int numbers = 0;
  int comments = 0;
  for (const Token& tok : t) {
    if (tok.kind == TokenKind::Error) ++errors;
    if (tok.kind == TokenKind::Number) ++numbers;
    if (tok.kind == TokenKind::Comment) ++comments;
  }
  CAD_CHECK(errors == 0);
  CAD_CHECK(numbers == 8);
  CAD_CHECK(comments == 1);
  CAD_CHECK(t.back().kind == TokenKind::End);
  CAD_CHECK(t.back().line == 10);
  // Every token's text is a view into the source at its reported position.
  for (const Token& tok : t) {
    if (tok.kind == TokenKind::End) continue;
    CAD_CHECK(tok.text.data() >= src.data() && tok.text.data() + tok.text.size() <= src.data() + src.size());
  }
}

CAD_TEST(lone_carriage_return_inside_strings_and_comments_is_kept) {
  // A newline is "\n" or "\r\n". A "\r" not followed by "\n" ends neither a string nor a comment:
  // inside them it is an ordinary byte. Only outside them is it an Error.
  {
    const std::vector<Token> t = l::tokenize("\"a\rb\" x");
    CAD_REQUIRE(same(kinds(t), {TokenKind::String, TokenKind::Identifier, TokenKind::End}));
    CAD_CHECK(t[0].text == "\"a\rb\"");
    CAD_CHECK(l::decode_string(t[0].text) == std::optional<std::string>("a\rb"));
  }
  {
    const std::vector<Token> t = l::tokenize("# one\rtwo\nx");
    CAD_REQUIRE(same(kinds(t), {TokenKind::Comment, TokenKind::Newline, TokenKind::Identifier,
                                TokenKind::End}));
    CAD_CHECK(t[0].text == "# one\rtwo");
  }
  {
    // "\r\n" still ends a comment and an unterminated string, and is not part of their text.
    const std::vector<Token> t = l::tokenize("# c\r\n\"open\r\n");
    CAD_REQUIRE(same(kinds(t), {TokenKind::Comment, TokenKind::Newline, TokenKind::Error,
                                TokenKind::Newline, TokenKind::End}));
    CAD_CHECK(t[0].text == "# c");
    CAD_CHECK(t[2].text == "\"open");
    CAD_CHECK(t[2].message == "unterminated string");
    CAD_CHECK(t[3].text == "\r\n");
  }
  {
    // An unterminated string runs past a lone "\r" to the real newline (or the end of input).
    const std::vector<Token> t = l::tokenize("\"ab\rcd\nx");
    CAD_REQUIRE(same(kinds(t), {TokenKind::Error, TokenKind::Newline, TokenKind::Identifier,
                                TokenKind::End}));
    CAD_CHECK(t[0].text == "\"ab\rcd");
    const std::vector<Token> u = l::tokenize("\"ab\r");
    CAD_REQUIRE(same(kinds(u), {TokenKind::Error, TokenKind::End}));
    CAD_CHECK(u[0].text == "\"ab\r");
  }
}
