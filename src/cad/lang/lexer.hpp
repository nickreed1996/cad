// lexer.hpp — the first piece of cad/lang: it turns .part / .asm source text into tokens.
//
// The normative rules are docs/lang/grammar.md, section "Lexical structure". This file implements
// exactly those rules and nothing else: it knows no keywords, no grammar and no units. Which
// keywords exist and where a unit is allowed is decided later, by cad/model.
//
// Tokens are views, not copies. Token::text and Token::unit point into the source passed to
// tokenize(), so the source must outlive the tokens; Token::message is the one view that does not,
// since it points to a string literal in the implementation.
// The source is given as a std::string_view and is never modified, which is what makes a token a
// (kind, byte range, position) rather than a string: the canonical formatter can print a statement
// straight from the source bytes, and the comment tokens it keeps carry their text unchanged.
//
// Error policy (AGENTS.md: expected failures are values, not exceptions): tokenize() never throws
// and never stops early. A problem becomes an Error token carrying a short message and the exact
// bytes it covers, and lexing resumes at the next byte that can start a token, so one bad line
// still reports the rest of the file. decode_string() reports failure as std::nullopt. The only
// allocation is the token vector itself, which may still throw std::bad_alloc when it grows.
//
// Results are reproducible (docs/decisions/D-004): tokenize is a left-to-right single pass, so the
// token order is fixed, and number values come from std::from_chars (correctly rounded), which is
// the same in every build and on every thread count. tokenize() reads only its argument, so it is
// safe to call from several threads at once.
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace cad::lang {

// What a token is. The set is exactly the punctuation and literal classes of the grammar: there are
// no keyword kinds, because the lexical level has no reserved words.
enum class TokenKind : std::uint8_t {
  Identifier,  // [A-Za-z_][A-Za-z0-9_]*
  Number,      // digits with optional fraction, exponent and unit suffix
  String,      // "..." on one line, quotes included in text
  LBrace,      // {
  RBrace,      // }
  LParen,      // (
  RParen,      // )
  LBracket,    // [
  RBracket,    // ]
  Comma,       // ,
  Semicolon,   // ;
  Colon,       // :
  Dot,         // .
  Ampersand,   // &    reserved for later use: rejected by the v0.1 parser, still lexed
  Equals,      // =    reserved for later use: rejected by the v0.1 parser, still lexed
  Plus,        // +
  Minus,       // -
  Star,        // *
  Slash,       // /
  Newline,     // "\n" or "\r\n" — the statement separator
  Comment,     // # to the end of the line; the formatter keeps these
  End,         // end of input: always the last token, exactly once
  Error,       // bytes that form no token; see message, and lexing continues after it
};

// One token: what it is, the exact source bytes it came from, and where it starts.
// Trivially copyable: a token is a record about the source, not an owner of bytes.
struct Token {
  TokenKind kind = TokenKind::End;
  std::string_view text;    // exact source bytes of the token (a view into the source)
  std::uint32_t line = 1;   // 1-based line of the first byte
  std::uint32_t column = 1; // 1-based byte column of the first byte
  double number = 0.0;      // Number only: the value without the unit, from std::from_chars
  std::string_view unit;    // Number only: the unit suffix, empty if none (a view into source)
  std::string_view message; // Error only: a short description (a string literal in this header's
                            // implementation, so never a view into the source)
};

// Tokenizes a whole source string.
// In: source, the bytes of one .part or .asm file. UTF-8 is assumed but never validated: bytes
// >= 0x80 inside strings and comments are kept as they are, and a run of them anywhere else is
// reported as one Error token.
// Out: every token in source order, always ending with exactly one End token. The End token's text
// is empty and its line and column are those of the position just after the last byte (after a
// final newline, that is column 1 of the next line), so a diagnostic can point there. Empty input
// gives only that token.
// Spaces and tabs are dropped; newlines and comments are real tokens.
// Errors do not stop the scan: a bad byte run, a lone carriage return, a string left open at the
// end of its line, a string using an escape the grammar does not define, and a number for which
// std::from_chars reports std::errc::result_out_of_range each become an Error token, and the next
// token starts at the following byte (for an unterminated string, at the newline). Complexity:
// linear in source.size().
std::vector<Token> tokenize(std::string_view source);

// Decodes the text of a String token into the value it denotes.
// In: token_text, the whole token text quotes included, as it appears in Token::text — not the
// bytes between the quotes.
// Out: the inner bytes with \" \\ \n \t replaced by " \ newline and tab respectively; every other
// byte is copied unchanged, including UTF-8 sequences. So R"("a\tb")" decodes to a, tab, b.
// std::nullopt if the text does not start and end with a '"' (that includes a text shorter than
// the two quote bytes), or if a backslash inside is followed by anything other than " \ n t —
// including a newline and the end of the text.
// Bytes are never otherwise checked: tokenize() already rejects a string with an invalid escape
// before it reaches this function, which stays usable on text from anywhere else.
std::optional<std::string> decode_string(std::string_view token_text);

}  // namespace cad::lang
