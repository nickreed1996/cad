// lexer.cpp — implements tokenize() and decode_string() from cad/lang/lexer.hpp.
//
// Key rules (docs/lang/grammar.md "Lexical structure", the normative source of every rule here):
// one left-to-right pass over the source; every step of the scan consumes at least one byte, so it
// always makes progress and always ends at the End token. A problem becomes one Error token and
// lexing resumes at the next byte that can start a token — the scan never stops and never throws.
// Number values come from std::from_chars, which is correctly rounded and identical in every build
// (docs/decisions/D-004).
#include "cad/lang/lexer.hpp"

#include <charconv>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

namespace cad::lang {
namespace {

bool is_digit(char c) { return c >= '0' && c <= '9'; }

bool is_ident_start(char c) {
  return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || c == '_';
}

bool is_ident_char(char c) { return is_ident_start(c) || is_digit(c); }

bool is_lower_letter(char c) { return c >= 'a' && c <= 'z'; }

bool is_high_byte(char c) { return static_cast<unsigned char>(c) >= 0x80u; }

// The state of one tokenize() call: how far the scan has got and the tokens found so far.
struct Scanner {
  std::string_view src;
  std::vector<Token> out;
  std::size_t pos = 0;       // index of the next unread byte
  std::uint32_t line = 1;    // line of src[pos]
  std::uint32_t column = 1;  // 1-based byte column of src[pos]

  // Emits src[start, start + len) as a token of the given kind and moves past it, counting the
  // column. line and column must still be those of the token's first byte, so call this before
  // skipping anything.
  void emit(TokenKind kind, std::size_t start, std::size_t len, std::string_view message = {}) {
    Token t;
    t.kind = kind;
    t.text = src.substr(start, len);
    t.line = line;
    t.column = column;
    t.message = message;
    out.push_back(t);
    pos = start + len;
    column += static_cast<std::uint32_t>(len);
  }

  // Emits src[start, start + len) as an Error and moves past it.
  void emit_error(std::size_t start, std::size_t len, std::string_view message) {
    emit(TokenKind::Error, start, len, message);
  }

  // Skips n bytes that form no token (spaces and tabs), counting the column.
  void skip(std::size_t n) {
    pos += n;
    column += static_cast<std::uint32_t>(n);
  }

  // Index just after the line that starts at or after `from`: the position of the next '\n' at or
  // after `from`, or one before it when that '\n' is closed by a "\r\n" (the '\r' at or after
  // `from` belongs to the newline, so it is not part of the line), or src.size() when there is no
  // '\n'. A '\r' before `from` is left alone: it is not part of a newline this line contains. Used
  // by the string and comment scanners, for which a lone '\r' is an ordinary byte.
  std::size_t end_of_line(std::size_t from) const {
    const std::size_t nl = src.find('\n', from);
    if (nl == std::string_view::npos) return src.size();
    if (nl > from && src[nl - 1] == '\r') return nl - 1;
    return nl;
  }

  // Emits the newline at pos ("\n" or "\r\n") and starts the next line.
  void emit_newline() {
    const std::size_t len = (src[pos] == '\r') ? 2u : 1u;
    emit(TokenKind::Newline, pos, len);
    line += 1;
    column = 1;
  }

  // Emits the one-byte punctuation token at pos.
  void emit_punct(TokenKind kind) { emit(kind, pos, 1); }

  // Emits the identifier that starts at pos.
  void emit_identifier() {
    std::size_t e = pos + 1;
    while (e < src.size() && is_ident_char(src[e])) ++e;
    emit(TokenKind::Identifier, pos, e - pos);
  }

  // Emits the number that starts at pos: digits, an optional fraction, an optional exponent and an
  // optional run of lowercase letters (the unit). A fraction needs a digit after the dot, an
  // exponent a digit after its optional sign; without one, neither is part of this number, so "7e"
  // is 7 with unit "e" and "1." is 1 followed by a Dot. The numeric bytes are converted with
  // std::from_chars(chars_format::general); if it reports std::errc::result_out_of_range the token
  // is an Error carrying the same text.
  void emit_number() {
    std::size_t e = pos;
    while (e < src.size() && is_digit(src[e])) ++e;
    if (e + 1 < src.size() && src[e] == '.' && is_digit(src[e + 1])) {
      ++e;
      while (e < src.size() && is_digit(src[e])) ++e;
    }
    if (e < src.size() && (src[e] == 'e' || src[e] == 'E')) {
      std::size_t k = e + 1;
      if (k < src.size() && (src[k] == '+' || src[k] == '-')) ++k;
      if (k < src.size() && is_digit(src[k])) {
        while (k < src.size() && is_digit(src[k])) ++k;
        e = k;
      }
    }
    const std::size_t numeric_end = e;
    while (e < src.size() && is_lower_letter(src[e])) ++e;
    double value = 0.0;
    const std::from_chars_result r =
        std::from_chars(src.data() + pos, src.data() + numeric_end, value,
                        std::chars_format::general);
    if (r.ec == std::errc()) {
      emit(TokenKind::Number, pos, e - pos);
      out.back().number = value;
      out.back().unit = src.substr(numeric_end, e - numeric_end);
    } else {
      emit_error(pos, e - pos, "number out of range");
    }
  }

  // Emits the string that starts at pos: from the opening '"' to the next unescaped '"' on the same
  // line, quotes included in the text. \" \\ \n \t are the escapes that keep the following byte
  // inside the string; every other escape makes the whole closed string one Error ("invalid
  // escape"). A newline or the end of input before the closing quote gives an Error ("unterminated
  // string") whose text stops before that newline, which is then lexed as a Newline token. Only
  // '\n' and a '\r' that opens a "\r\n" end the line: bytes inside strings are not otherwise
  // checked, so a lone '\r' is an ordinary byte of the string.
  void emit_string() {
    bool bad_escape = false;
    for (std::size_t i = pos + 1; i < src.size(); ++i) {
      const char c = src[i];
      if (c == '"') {
        if (bad_escape) {
          emit_error(pos, i + 1 - pos, "invalid escape");
        } else {
          emit(TokenKind::String, pos, i + 1 - pos);
        }
        return;
      }
      if (c == '\n') break;
      if (c == '\r' && i + 1 < src.size() && src[i + 1] == '\n') break;
      if (c == '\\') {
        if (i + 1 >= src.size()) break;
        const char n = src[i + 1];
        if (n != '"' && n != '\\' && n != 'n' && n != 't') bad_escape = true;
        ++i;
      }
    }
    const std::size_t len = end_of_line(pos + 1) - pos;
    emit_error(pos, len, "unterminated string");
  }

  // Emits the comment that starts at pos: from the '#' up to but not including the next newline (or
  // the end of input). Any bytes are allowed inside, a lone '\r' included; only the newline itself
  // ends it and that newline is a separate token.
  void emit_comment() {
    const std::size_t len = end_of_line(pos + 1) - pos;
    emit(TokenKind::Comment, pos, len);
  }

  // Emits the maximal run of bytes >= 0x80 that starts at pos as one Error. A run is one token so a
  // mis-decoded UTF-8 sequence is reported once, not once per byte.
  void emit_high_run() {
    std::size_t e = pos + 1;
    while (e < src.size() && is_high_byte(src[e])) ++e;
    emit_error(pos, e - pos, "unexpected character");
  }
};

// The kind of a punctuation byte, assuming is_punct(c).
TokenKind punct_kind(char c) {
  switch (c) {
    case '{': return TokenKind::LBrace;
    case '}': return TokenKind::RBrace;
    case '(': return TokenKind::LParen;
    case ')': return TokenKind::RParen;
    case '[': return TokenKind::LBracket;
    case ']': return TokenKind::RBracket;
    case ',': return TokenKind::Comma;
    case ';': return TokenKind::Semicolon;
    case ':': return TokenKind::Colon;
    case '.': return TokenKind::Dot;
    case '&': return TokenKind::Ampersand;
    case '=': return TokenKind::Equals;
    case '+': return TokenKind::Plus;
    case '-': return TokenKind::Minus;
    case '*': return TokenKind::Star;
    default: return TokenKind::Slash;
  }
}

bool is_punct(char c) {
  switch (c) {
    case '{': case '}': case '(': case ')': case '[': case ']': case ',': case ';':
    case ':': case '.': case '&': case '=': case '+': case '-': case '*': case '/':
      return true;
    default: return false;
  }
}

}  // namespace

// The rules are those documented in lexer.hpp; there is nothing to add here.
std::vector<Token> tokenize(std::string_view source) {
  Scanner s;
  s.src = source;
  while (s.pos < s.src.size()) {
    const char c = s.src[s.pos];
    if (c == ' ' || c == '\t') {
      s.skip(1);
    } else if (c == '\n' || c == '\r') {
      if (c == '\n' || (s.pos + 1 < s.src.size() && s.src[s.pos + 1] == '\n')) {
        s.emit_newline();
      } else {
        s.emit_error(s.pos, 1, "unexpected character");
      }
    } else if (is_ident_start(c)) {
      s.emit_identifier();
    } else if (c == '#') {
      s.emit_comment();
    } else if (c == '"') {
      s.emit_string();
    } else if (is_digit(c)) {
      s.emit_number();
    } else if (is_punct(c)) {
      s.emit_punct(punct_kind(c));
    } else if (is_high_byte(c)) {
      s.emit_high_run();
    } else {
      s.emit_error(s.pos, 1, "unexpected character");
    }
  }
  Token end;
  end.kind = TokenKind::End;
  end.line = s.line;
  end.column = s.column;
  s.out.push_back(end);
  return s.out;
}

// Decodes a String token's text; the contract is in lexer.hpp. A backslash only decodes when the
// byte after it is " \ n t; any other byte after a backslash, or a backslash with nothing after it,
// makes the whole text undecodable.
std::optional<std::string> decode_string(std::string_view token_text) {
  if (token_text.size() < 2 || token_text.front() != '"' || token_text.back() != '"') {
    return std::nullopt;
  }
  std::string out;
  out.reserve(token_text.size() - 2);
  for (std::size_t i = 1; i + 1 < token_text.size(); ++i) {
    const char c = token_text[i];
    if (c != '\\') {
      out.push_back(c);
      continue;
    }
    if (i + 2 >= token_text.size()) return std::nullopt;
    switch (token_text[i + 1]) {
      case '"': out.push_back('"'); break;
      case '\\': out.push_back('\\'); break;
      case 'n': out.push_back('\n'); break;
      case 't': out.push_back('\t'); break;
      default: return std::nullopt;
    }
    ++i;
  }
  return out;
}

}  // namespace cad::lang
