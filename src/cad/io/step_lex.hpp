// cad/io/step_lex.hpp — the tokens of an ISO 10303-21 (STEP) file.
//
// What it reads: the whole text of a STEP file, cut into tokens by lex_step, each with the line and
// column of its first character, or the first error and no tokens. Nothing is decoded or copied: a
// token is a std::string_view of the source (D-066 points 1 to 4).
//
// Token kinds (a "letter" is 'A'..'Z', 'a'..'z' or '_'):
//   keyword       a letter, then letters, digits and '-'. Lower case is accepted: the standard says
//                 upper case and some writers do not follow it; '-' admits the standard's own
//                 ISO-10303-21 and END-ISO-10303-21.
//   user_keyword  '!' then a letter, then letters, digits and '-'.
//   integer       digits, or a sign and then digits.
//   real          an integer form, then '.' and digits (there may be none), then optionally 'E' or
//                 'e', an optional sign and at least one digit. A real always has its '.', as Part
//                 21's grammar says; that is what makes "1E5" the integer "1" and the keyword "E5".
//   string        '\'' to the first '\'' that is not followed by another '\''; the pair '' is part of
//                 the string. Line ends are inside: writers wrap long lines anywhere and the decoder
//                 drops them.
//   binary        '"' to the next '"'; only hex digits between them.
//   entity        '#' and at least one digit, then digits.
//   enumeration   '.', a letter, letters and digits, '.'.
//   lparen rparen comma semicolon equals dollar star   the single characters ( ) , ; = $ *.
//   end           the end of the text, the last token; its text is empty.
//
// Gaps between tokens are ' ', '\t', '\r', '\n' and comments from "/*" to the first "*/" after it;
// "/*/" is not a whole comment.
//
// Positions: line starts at 1 and goes up by one after each '\n', wherever it is (a gap, a comment
// or a string). Column starts at 1, goes up by one per byte and goes back to 1 after each '\n'; '\r'
// is a byte like any other for the column.
//
// Errors: on the first one StepLex::error is set, line and column are where the failing token starts
// (for a comment, its '/'), and tokens is empty — an importer never works from part of a file. The
// text is read left to right, so the error reported is the first one in the text.
//
// What it does not do: no decoding of strings (a later step does that) and no grammar above the
// tokens.
//
// Cost: O(text.size()). Thread safety: reads its input only.
// Decisions: D-066, D-004.
#pragma once

#include <cstddef>
#include <cstdint>
#include <string_view>
#include <vector>

namespace cad::io {

// What one token is. The order and spelling follow the STEP lexical categories.
enum class StepTokenKind : std::uint8_t {
  keyword, user_keyword, integer, real, string, binary, entity, enumeration,
  lparen, rparen, comma, semicolon, equals, dollar, star, end,
};

// One token: its exact span of the source and the position of the span's first character.
struct StepToken {
  StepTokenKind kind = StepTokenKind::end;
  std::string_view text;      // the exact span of the source; empty for end
  std::uint32_t line = 0;     // of the token's first character, from 1
  std::uint32_t column = 0;   // of the token's first character, from 1, counted in bytes
};

// Why the lexing stopped. none means the whole text lexed.
enum class StepLexError : std::uint8_t {
  none,
  bad_char,             // a character that starts no token (also '/' not followed by '*', and '!'
                        // not followed by a letter or '_')
  unterminated_string,  // a string with no closing quote
  unterminated_binary,  // a binary with no closing '"'
  bad_binary,           // a character inside a binary that is not a hex digit
  unterminated_comment, // "/*" with no "*/" after it
  bad_number,           // a sign with no digit after it, or a real's 'E'/'e' with no digit after it
  bad_entity,           // '#' with no digit after it
  bad_enum,             // a '.' that does not start a whole enumeration
};

// The outcome of lexing a whole text.
struct StepLex {
  StepLexError error = StepLexError::none;
  std::vector<StepToken> tokens;  // on success: every token, the last one end; on error: empty
  std::uint32_t line = 0;         // on error: where the failing token starts; 0 on success
  std::uint32_t column = 0;       // likewise
};

// Cuts the text of a STEP file into tokens.
//
// Input: the whole file text, read as bytes; no encoding is assumed and none is checked.
// Returns: error none with every token in source order and an end token last, line and column 0; or
// the first error in the text with the line and column of the failing token's first character and no
// tokens. Positions count bytes; see the file header for lines and columns.
// Thread safety: reads its input only.
inline StepLex lex_step(std::string_view text) {
  StepLex result;
  const std::size_t n = text.size();
  std::size_t pos = 0;
  std::uint32_t line = 1;
  std::uint32_t column = 1;

  const auto is_letter = [](char c) {
    return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || c == '_';
  };
  const auto is_digit = [](char c) { return c >= '0' && c <= '9'; };
  const auto is_hex = [is_digit](char c) {
    return is_digit(c) || (c >= 'A' && c <= 'F') || (c >= 'a' && c <= 'f');
  };
  // Walks the cursor from pos to `to`, counting lines and columns. Only ever moves forward.
  const auto advance = [&](std::size_t to) {
    while (pos < to) {
      if (text[pos] == '\n') {
        ++line;
        column = 1;
      } else {
        ++column;
      }
      ++pos;
    }
  };
  // Reports the error at position `at_line`, `at_column` and returns no tokens.
  const auto fail = [&](StepLexError error, std::uint32_t at_line, std::uint32_t at_column) {
    result.error = error;
    result.line = at_line;
    result.column = at_column;
    result.tokens.clear();
    return result;
  };

  for (;;) {
    // Gaps: blanks, line ends and comments.
    while (pos < n) {
      const char c = text[pos];
      if (c == ' ' || c == '\t' || c == '\r' || c == '\n') {
        advance(pos + 1);
      } else if (c == '/' && pos + 1 < n && text[pos + 1] == '*') {
        const std::size_t slash = pos;
        const std::uint32_t slash_line = line;
        const std::uint32_t slash_column = column;
        const std::size_t close = text.find("*/", slash + 2);
        if (close == std::string_view::npos) {
          return fail(StepLexError::unterminated_comment, slash_line, slash_column);
        }
        advance(close + 2);
      } else {
        break;
      }
    }

    if (pos >= n) {
      result.tokens.push_back(StepToken{StepTokenKind::end, text.substr(text.size(), 0), line, column});
      return result;
    }

    const std::size_t start = pos;
    const std::uint32_t start_line = line;
    const std::uint32_t start_column = column;
    const char c = text[start];
    std::size_t next = start + 1;
    StepTokenKind kind = StepTokenKind::end;

    if (is_letter(c)) {
      kind = StepTokenKind::keyword;
      while (next < n && (is_letter(text[next]) || is_digit(text[next]) || text[next] == '-')) {
        ++next;
      }
    } else if (c == '!') {
      if (next >= n || !is_letter(text[next])) {
        return fail(StepLexError::bad_char, start_line, start_column);
      }
      kind = StepTokenKind::user_keyword;
      while (next < n && (is_letter(text[next]) || is_digit(text[next]) || text[next] == '-')) {
        ++next;
      }
    } else if (is_digit(c) || c == '+' || c == '-') {
      kind = StepTokenKind::integer;
      if (c == '+' || c == '-') {
        if (next >= n || !is_digit(text[next])) {
          return fail(StepLexError::bad_number, start_line, start_column);
        }
        ++next;
      }
      while (next < n && is_digit(text[next])) {
        ++next;
      }
      if (next < n && text[next] == '.') {
        kind = StepTokenKind::real;
        ++next;
        while (next < n && is_digit(text[next])) {
          ++next;
        }
        if (next < n && (text[next] == 'E' || text[next] == 'e')) {
          ++next;
          if (next < n && (text[next] == '+' || text[next] == '-')) {
            ++next;
          }
          if (next >= n || !is_digit(text[next])) {
            return fail(StepLexError::bad_number, start_line, start_column);
          }
          while (next < n && is_digit(text[next])) {
            ++next;
          }
        }
      }
    } else if (c == '\'') {
      kind = StepTokenKind::string;
      for (;;) {
        if (next >= n) {
          return fail(StepLexError::unterminated_string, start_line, start_column);
        }
        if (text[next] == '\'') {
          if (next + 1 < n && text[next + 1] == '\'') {
            next += 2;
            continue;
          }
          ++next;
          break;
        }
        ++next;
      }
    } else if (c == '"') {
      kind = StepTokenKind::binary;
      for (;;) {
        if (next >= n) {
          return fail(StepLexError::unterminated_binary, start_line, start_column);
        }
        if (text[next] == '"') {
          ++next;
          break;
        }
        if (!is_hex(text[next])) {
          return fail(StepLexError::bad_binary, start_line, start_column);
        }
        ++next;
      }
    } else if (c == '#') {
      if (next >= n || !is_digit(text[next])) {
        return fail(StepLexError::bad_entity, start_line, start_column);
      }
      kind = StepTokenKind::entity;
      while (next < n && is_digit(text[next])) {
        ++next;
      }
    } else if (c == '.') {
      if (next >= n || !is_letter(text[next])) {
        return fail(StepLexError::bad_enum, start_line, start_column);
      }
      ++next;
      while (next < n && (is_letter(text[next]) || is_digit(text[next]))) {
        ++next;
      }
      if (next >= n || text[next] != '.') {
        return fail(StepLexError::bad_enum, start_line, start_column);
      }
      ++next;
      kind = StepTokenKind::enumeration;
    } else {
      switch (c) {
      case '(':
        kind = StepTokenKind::lparen;
        break;
      case ')':
        kind = StepTokenKind::rparen;
        break;
      case ',':
        kind = StepTokenKind::comma;
        break;
      case ';':
        kind = StepTokenKind::semicolon;
        break;
      case '=':
        kind = StepTokenKind::equals;
        break;
      case '$':
        kind = StepTokenKind::dollar;
        break;
      case '*':
        kind = StepTokenKind::star;
        break;
      default:
        return fail(StepLexError::bad_char, start_line, start_column);
      }
      next = start + 1;
    }

    result.tokens.push_back(StepToken{kind, text.substr(start, next - start), start_line, start_column});
    advance(next);
  }
}

}  // namespace cad::io
