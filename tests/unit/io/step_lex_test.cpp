// step_lex_test.cpp — acceptance tests for T-439: lex_step in cad/io/step_lex.hpp (D-066 layer 1).
//
// - every token kind, with its exact text, line and column;
// - whitespace, comments (also across lines) and CRLF between tokens; positions after them;
// - the number rules: signs, "3.", exponents in either case, "1E5" as an integer and a keyword;
// - strings with doubled quotes, backslashes and line breaks inside; binaries; enumerations;
// - the end token: always last, empty text, at the position after the last character;
// - every error with the line and column where its token starts, and no tokens on an error;
// - random token streams joined with random gaps read back as the same tokens;
// - a whole file from our own writer (step_part_text of a stock block): no error, one `#n=` per
//   instance line.
#include "cad/io/step_lex.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "cad/io/step_part.hpp"
#include "cad/ops/stock.hpp"

namespace io = cad::io;
using K = io::StepTokenKind;
using E = io::StepLexError;

namespace {

struct Want {
  K kind;
  std::string_view text;
  std::uint32_t line;
  std::uint32_t column;
};

bool lexes_to(std::string_view src, const std::vector<Want>& want) {
  const io::StepLex r = io::lex_step(src);
  if (r.error != E::none || r.line != 0u || r.column != 0u) return false;
  if (r.tokens.size() != want.size()) return false;
  for (std::size_t i = 0; i < want.size(); ++i) {
    const io::StepToken& t = r.tokens[i];
    if (t.kind != want[i].kind || t.text != want[i].text || t.line != want[i].line ||
        t.column != want[i].column)
      return false;
  }
  return true;
}

bool fails(std::string_view src, E e, std::uint32_t line, std::uint32_t column) {
  const io::StepLex r = io::lex_step(src);
  return r.error == e && r.line == line && r.column == column && r.tokens.empty();
}

std::uint64_t rng_state = 0x57E9AB1EULL;
std::uint64_t rnd64() {
  rng_state = rng_state * 6364136223846793005ULL + 1442695040888963407ULL;
  return rng_state >> 17;
}

}  // namespace

CAD_TEST(every_kind) {
  CAD_CHECK(lexes_to("KEY !USER 12 -3 +4 3. -0.5 1.E-06 2.5e+15 'it''s' \"0AF9\" #17 .T. ( ) , ; = $ *",
                     {{K::keyword, "KEY", 1, 1},          {K::user_keyword, "!USER", 1, 5},
                      {K::integer, "12", 1, 11},          {K::integer, "-3", 1, 14},
                      {K::integer, "+4", 1, 17},          {K::real, "3.", 1, 20},
                      {K::real, "-0.5", 1, 23},           {K::real, "1.E-06", 1, 28},
                      {K::real, "2.5e+15", 1, 35},        {K::string, "'it''s'", 1, 43},
                      {K::binary, "\"0AF9\"", 1, 51},     {K::entity, "#17", 1, 58},
                      {K::enumeration, ".T.", 1, 62},     {K::lparen, "(", 1, 66},
                      {K::rparen, ")", 1, 68},            {K::comma, ",", 1, 70},
                      {K::semicolon, ";", 1, 72},         {K::equals, "=", 1, 74},
                      {K::dollar, "$", 1, 76},            {K::star, "*", 1, 78},
                      {K::end, "", 1, 79}}));
}

CAD_TEST(instances_without_spaces) {
  CAD_CHECK(lexes_to("#1=CARTESIAN_POINT('',(0.,-1.5,2.));",
                     {{K::entity, "#1", 1, 1},          {K::equals, "=", 1, 3},
                      {K::keyword, "CARTESIAN_POINT", 1, 4},
                      {K::lparen, "(", 1, 19},          {K::string, "''", 1, 20},
                      {K::comma, ",", 1, 22},           {K::lparen, "(", 1, 23},
                      {K::real, "0.", 1, 24},           {K::comma, ",", 1, 26},
                      {K::real, "-1.5", 1, 27},         {K::comma, ",", 1, 31},
                      {K::real, "2.", 1, 32},           {K::rparen, ")", 1, 34},
                      {K::rparen, ")", 1, 35},          {K::semicolon, ";", 1, 36},
                      {K::end, "", 1, 37}}));
  // The standard's own keywords carry '-' and digits; lower case is kept as written.
  CAD_CHECK(lexes_to("ISO-10303-21;END-ISO-10303-21;cartesian_Point2",
                     {{K::keyword, "ISO-10303-21", 1, 1},
                      {K::semicolon, ";", 1, 13},
                      {K::keyword, "END-ISO-10303-21", 1, 14},
                      {K::semicolon, ";", 1, 30},
                      {K::keyword, "cartesian_Point2", 1, 31},
                      {K::end, "", 1, 47}}));
  // A keyword may start with '_'.
  CAD_CHECK(lexes_to("_X", {{K::keyword, "_X", 1, 1}, {K::end, "", 1, 3}}));
}

CAD_TEST(gaps_comments_and_positions) {
  // Comments between tokens, one across lines; CRLF line ends; tabs. A column counts bytes, and
  // '\r' is a byte like any other.
  const std::string src =
      "/* head */ DATA;\r\n"
      "\t#2 = /* a\nlong\ncomment */ X ;\n"
      "\n"
      "  ENDSEC;";
  CAD_CHECK(lexes_to(src, {{K::keyword, "DATA", 1, 12},
                           {K::semicolon, ";", 1, 16},
                           {K::entity, "#2", 2, 2},
                           {K::equals, "=", 2, 5},
                           {K::keyword, "X", 4, 12},
                           {K::semicolon, ";", 4, 14},
                           {K::keyword, "ENDSEC", 6, 3},
                           {K::semicolon, ";", 6, 9},
                           {K::end, "", 6, 10}}));
  // The end token follows a final line end on the next line; a comment's '*' and '/' inside do not
  // end it early; an empty text and a text of only gaps give the end token alone.
  CAD_CHECK(lexes_to("A\n", {{K::keyword, "A", 1, 1}, {K::end, "", 2, 1}}));
  CAD_CHECK(lexes_to("/* a * b / c **/B", {{K::keyword, "B", 1, 17}, {K::end, "", 1, 18}}));
  CAD_CHECK(lexes_to("", {{K::end, "", 1, 1}}));
  CAD_CHECK(lexes_to(" \t\r\n/**/\n", {{K::end, "", 3, 1}}));
  // The end token's text is the empty span at the end of the source, not some other empty view.
  const std::string_view s = "AB  ";
  const io::StepLex r = io::lex_step(s);
  CAD_REQUIRE(r.error == E::none && r.tokens.size() == 2u);
  CAD_CHECK(r.tokens[1].text.data() == s.data() + s.size());
  CAD_CHECK(r.tokens[0].text.data() == s.data());
}

CAD_TEST(numbers) {
  // 1E5 has no '.', so it is the integer 1 and the keyword E5 (the standard's grammar).
  CAD_CHECK(lexes_to("1E5", {{K::integer, "1", 1, 1}, {K::keyword, "E5", 1, 2}, {K::end, "", 1, 4}}));
  // Digits then a letter: a number then a keyword.
  CAD_CHECK(lexes_to("12AB", {{K::integer, "12", 1, 1}, {K::keyword, "AB", 1, 3}, {K::end, "", 1, 5}}));
  CAD_CHECK(lexes_to("007 -0. +1.5E3 1.e7 10.25E-3",
                     {{K::integer, "007", 1, 1},
                      {K::real, "-0.", 1, 5},
                      {K::real, "+1.5E3", 1, 9},
                      {K::real, "1.e7", 1, 16},
                      {K::real, "10.25E-3", 1, 21},
                      {K::end, "", 1, 29}}));
  // A sign is part of the number only right before digits: "-" then digits.
  CAD_CHECK(lexes_to("(-1,+2)", {{K::lparen, "(", 1, 1},
                                 {K::integer, "-1", 1, 2},
                                 {K::comma, ",", 1, 4},
                                 {K::integer, "+2", 1, 5},
                                 {K::rparen, ")", 1, 7},
                                 {K::end, "", 1, 8}}));
}

CAD_TEST(strings_binaries_enumerations) {
  // A doubled quote stays inside; a backslash is plain text here (decoding is another function);
  // a line break inside a string is part of its span and moves the line count.
  CAD_CHECK(lexes_to("'a''b\\X2\\00E9\\X0\\' 'two\nlines' X",
                     {{K::string, "'a''b\\X2\\00E9\\X0\\'", 1, 1},
                      {K::string, "'two\nlines'", 1, 20},
                      {K::keyword, "X", 2, 8},
                      {K::end, "", 2, 9}}));
  // Four quotes: one string holding one quote. '' then ' ': an empty string, then an error.
  CAD_CHECK(lexes_to("''''", {{K::string, "''''", 1, 1}, {K::end, "", 1, 5}}));
  CAD_CHECK(lexes_to("'''',''", {{K::string, "''''", 1, 1}, {K::comma, ",", 1, 5},
                                    {K::string, "''", 1, 6}, {K::end, "", 1, 8}}));
  CAD_CHECK(lexes_to("\"\" \"3fA0\"", {{K::binary, "\"\"", 1, 1}, {K::binary, "\"3fA0\"", 1, 4},
                                        {K::end, "", 1, 10}}));
  CAD_CHECK(lexes_to(".MILLI. ._X1. .t.", {{K::enumeration, ".MILLI.", 1, 1},
                                           {K::enumeration, "._X1.", 1, 9},
                                           {K::enumeration, ".t.", 1, 15},
                                           {K::end, "", 1, 18}}));
  CAD_CHECK(lexes_to("!X-1_y", {{K::user_keyword, "!X-1_y", 1, 1}, {K::end, "", 1, 7}}));
}

CAD_TEST(errors_with_their_position) {
  CAD_CHECK(fails("A @", E::bad_char, 1, 3));
  CAD_CHECK(fails("A\n  /X", E::bad_char, 2, 3));     // '/' not followed by '*'
  CAD_CHECK(fails("\x01", E::bad_char, 1, 1));
  CAD_CHECK(fails("A\f", E::bad_char, 1, 2));         // form feed is not a gap
  CAD_CHECK(fails("A !1", E::bad_char, 1, 3));        // '!' must start a keyword
  CAD_CHECK(fails("A !", E::bad_char, 1, 3));
  CAD_CHECK(fails("X 'abc", E::unterminated_string, 1, 3));
  CAD_CHECK(fails("X\n 'a''", E::unterminated_string, 2, 2));
  CAD_CHECK(fails("\"0A", E::unterminated_binary, 1, 1));
  CAD_CHECK(fails("\"0G\"", E::bad_binary, 1, 1));
  CAD_CHECK(fails("A /* x\n*", E::unterminated_comment, 1, 3));
  CAD_CHECK(fails("/*/", E::unterminated_comment, 1, 1));
  CAD_CHECK(fails("A -", E::bad_number, 1, 3));
  CAD_CHECK(fails("(+)", E::bad_number, 1, 2));
  CAD_CHECK(fails("-.5", E::bad_number, 1, 1));
  CAD_CHECK(fails("1.E", E::bad_number, 1, 1));
  CAD_CHECK(fails("x 2.5E+;", E::bad_number, 1, 3));
  CAD_CHECK(fails("1.e-x", E::bad_number, 1, 1));
  CAD_CHECK(fails("# 1", E::bad_entity, 1, 1));
  CAD_CHECK(fails("A #X", E::bad_entity, 1, 3));
  CAD_CHECK(fails(".5", E::bad_enum, 1, 1));
  CAD_CHECK(fails("A .T", E::bad_enum, 1, 3));
  CAD_CHECK(fails(". T.", E::bad_enum, 1, 1));
  CAD_CHECK(fails(".T-X.", E::bad_enum, 1, 1));
  // The first error in text order is the one reported, even when a later one would be found first
  // by a scan for some particular character.
  CAD_CHECK(fails("@ 'unterminated", E::bad_char, 1, 1));
  CAD_CHECK(fails("A\nB\n -", E::bad_number, 3, 2));
}

CAD_TEST(random_streams_read_back) {
  // Tokens drawn from each kind, joined with random gaps (spaces, tabs, CR, LF, comments) where a gap
  // is needed and sometimes where it is not; the lexer must give back exactly the kinds and texts.
  const std::vector<std::pair<K, std::string>> pool = {
      {K::keyword, "ADVANCED_FACE"}, {K::keyword, "X1-Y"},  {K::user_keyword, "!EXT"},
      {K::integer, "42"},            {K::integer, "-7"},     {K::real, "0.25"},
      {K::real, "-1.5E-3"},          {K::real, "9."},        {K::string, "'a b'"},
      {K::string, "'q''q'"},         {K::string, "''"},      {K::binary, "\"1F\""},
      {K::entity, "#123"},           {K::enumeration, ".F."}, {K::lparen, "("},
      {K::rparen, ")"},              {K::comma, ","},        {K::semicolon, ";"},
      {K::equals, "="},              {K::dollar, "$"},       {K::star, "*"}};
  const std::vector<std::string> gaps = {" ", "\t", "\r\n", "\n", "/* c */", " /*\n*/ "};
  auto word = [](K k) {
    return k == K::keyword || k == K::user_keyword || k == K::integer || k == K::real ||
           k == K::entity;
  };
  for (int trial = 0; trial < 300; ++trial) {
    std::string src;
    std::vector<std::size_t> picks;
    const std::size_t count = rnd64() % 40;
    for (std::size_t i = 0; i < count; ++i) {
      const std::size_t k = rnd64() % pool.size();
      // A gap is needed between two word-like tokens (a sign or digit would join the word before it)
      // and before an enumeration after one; put one always in those cases, and at random otherwise.
      // Two strings side by side would read as one string holding a quote, so they get a gap too.
      const bool need = !picks.empty() &&
                        ((word(pool[picks.back()].first) &&
                          (word(pool[k].first) || pool[k].first == K::enumeration)) ||
                         (pool[picks.back()].first == K::string && pool[k].first == K::string));
      if (need || rnd64() % 3 == 0) src += gaps[rnd64() % gaps.size()];
      src += pool[k].second;
      picks.push_back(k);
    }
    if (rnd64() % 2 == 0) src += gaps[rnd64() % gaps.size()];
    const io::StepLex r = io::lex_step(src);
    CAD_REQUIRE(r.error == E::none);
    CAD_REQUIRE(r.tokens.size() == picks.size() + 1);
    for (std::size_t i = 0; i < picks.size(); ++i) {
      CAD_CHECK(r.tokens[i].kind == pool[picks[i]].first);
      CAD_CHECK(r.tokens[i].text == pool[picks[i]].second);
      // The text is a span of the source, at the line and column given.
      const std::size_t off = static_cast<std::size_t>(r.tokens[i].text.data() - src.data());
      std::uint32_t line = 1, col = 1;
      for (std::size_t j = 0; j < off; ++j) {
        if (src[j] == '\n') { ++line; col = 1; } else { ++col; }
      }
      CAD_CHECK(r.tokens[i].line == line && r.tokens[i].column == col);
    }
    CAD_CHECK(r.tokens.back().kind == K::end && r.tokens.back().text.empty());
  }
}

CAD_TEST(our_own_file) {
  const cad::ops::StockBuild s = cad::ops::make_stock({40.0, 30.0, 20.0}, 1e-6);
  CAD_REQUIRE(s.error == cad::ops::StockError::none);
  std::vector<std::string> names(s.body.faces.size(), "stock.f");
  const io::StepPart p = io::step_part_text(s.body, names, "it's a block", "0.1.0");
  CAD_REQUIRE(!p.text.empty());
  const io::StepLex r = io::lex_step(p.text);
  CAD_REQUIRE(r.error == E::none);
  // One "#n =" pair per line that starts with '#', and the standard's keywords first and last.
  std::size_t lines = 0;
  for (std::size_t i = 0; i < p.text.size(); ++i)
    if (p.text[i] == '#' && (i == 0 || p.text[i - 1] == '\n')) ++lines;
  std::size_t defs = 0;
  for (std::size_t i = 0; i + 1 < r.tokens.size(); ++i)
    if (r.tokens[i].kind == K::entity && r.tokens[i + 1].kind == K::equals) ++defs;
  CAD_CHECK(lines > 30u && defs == lines);
  CAD_CHECK(r.tokens[0].kind == K::keyword && r.tokens[0].text == "ISO-10303-21");
  const std::size_t n = r.tokens.size();
  CAD_REQUIRE(n >= 3u);
  CAD_CHECK(r.tokens[n - 3].text == "END-ISO-10303-21" && r.tokens[n - 2].kind == K::semicolon &&
            r.tokens[n - 1].kind == K::end);
}
