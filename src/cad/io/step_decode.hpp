// step_decode.hpp — step_decode_string: one ISO 10303-21 (STEP Part 21) string token decoded to
// UTF-8, in cad::io (D-066 point 5).
//
// What it decodes. The input is one string token, quotes included: the two apostrophes are the
// delimiters and the bytes between them are the content, read left to right. A doubled apostrophe is
// one apostrophe of the text; '\r' and '\n' are dropped, because writers wrap long lines inside a
// string and the break is not content; any other byte that is not a backslash is copied as it is; a
// backslash starts a directive:
//
//   \\              one backslash
//   \X\hh           the code point 0xhh, two hex digits (ISO 8859-1)
//   \X2\uuuu\X0\    a run of 4-digit UTF-16 code units, a high surrogate joined to the low one
//                   after it, up to the closing \X0\ tag
//   \X4\uuuuuuuu\X0\  a run of 8-digit code points, up to the closing \X0\ tag
//   \S\c            the code point c + 0x80 (ISO 8859-1, code page A). c is a doubled apostrophe for
//                   an apostrophe, two backslashes for a backslash, else one byte of 0x20 .. 0x7E
//                   that is neither of those two
//   \Pp\            a shift into code page p; 'A' (ISO 8859-1) is the page already in force
//   \N\ and \F\     print controls, not content
//
// Output. Code points go out as standard UTF-8: 1 byte below 0x80, 2 below 0x800, 3 below 0x10000,
// else 4. U+0000 is a code point like any other.
//
// What it refuses, and why. not_a_string: the token is not '...' or holds a lone apostrophe, so the
// content cannot be told apart from the end of the token. bad_escape: a backslash that starts no
// directive, or a directive cut short or malformed. bad_code_point: a surrogate that is not part of
// a pair, or a code point above U+10FFFF. unsupported_page: \PB\ .. \PI\ — a code page other than A
// needs tables for eight more alphabets, no file we have seen uses them, and reading one as
// ISO 8859-1 would put the wrong letters in the name, so it is refused by name rather than misread.
// The first error stops the decode: the text comes back empty with the error and the byte index in
// the token it was found at (the opening quote is 0).
//
// Round trip. step_string (cad/io/step_text.hpp, T-164) is the inverse: what it writes reads back as
// the same text, because the only escapes it emits are the doubled apostrophe, \X2\ and \X4\ runs
// and the code points they hold.
//
// Cost: O(token.size()), one pass, and the output is reserved at the content length.
//
// Thread safety: reads only its argument and writes nothing outside the StepDecoded it returns, so
// calls from several threads are safe.
//
// Reproducibility (D-004): the decode uses only integer arithmetic and comparisons on bytes, so the
// same token gives the same bytes in every build.
//
// Only <cstddef>, <cstdint>, <string> and <string_view>. Decisions D-066, D-004.

#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>

namespace cad {
namespace io {

// Why a decode failed. StepDecodeError::none means it did not.
enum class StepDecodeError : std::uint8_t {
  none,
  not_a_string,     // not '...' (fewer than 2 bytes, or no quote at either end), or a lone quote inside
  bad_escape,       // a '\' that starts no directive, or a directive cut short or malformed
  bad_code_point,   // a surrogate not in a pair, or a code point above U+10FFFF
  unsupported_page, // \PB\ .. \PI\: a code page other than A (ISO 8859-1)
};

// The outcome of one decode. On success error is none, text is the UTF-8 and offset is 0; on an
// error text is empty and offset is the byte index in the token where the error was found, with the
// opening quote at 0.
struct StepDecoded {
  StepDecodeError error = StepDecodeError::none;
  std::string text;        // the decoded UTF-8 on success; empty on error
  std::size_t offset = 0;  // on error: where in the token (byte index, the opening quote is 0)
};

namespace detail {

// The value of a STEP hex digit ('0'..'9', 'A'..'F', 'a'..'f'), or -1 if c is not one.
inline int step_hex_digit(char c) {
  if (c >= '0' && c <= '9') {
    return static_cast<int>(c - '0');
  }
  if (c >= 'A' && c <= 'F') {
    return static_cast<int>(c - 'A') + 10;
  }
  if (c >= 'a' && c <= 'f') {
    return static_cast<int>(c - 'a') + 10;
  }
  return -1;
}

// Appends the code point cp to out as standard UTF-8: 1 byte below 0x80, 2 below 0x800, 3 below
// 0x10000, else 4. cp must be <= 0x10FFFF and not a surrogate; step_decode_string checks both.
inline void step_append_utf8(std::string& out, std::uint32_t cp) {
  if (cp < 0x80u) {
    out.push_back(static_cast<char>(cp));
  } else if (cp < 0x800u) {
    out.push_back(static_cast<char>(0xC0u | (cp >> 6)));
    out.push_back(static_cast<char>(0x80u | (cp & 0x3Fu)));
  } else if (cp < 0x10000u) {
    out.push_back(static_cast<char>(0xE0u | (cp >> 12)));
    out.push_back(static_cast<char>(0x80u | ((cp >> 6) & 0x3Fu)));
    out.push_back(static_cast<char>(0x80u | (cp & 0x3Fu)));
  } else {
    out.push_back(static_cast<char>(0xF0u | (cp >> 18)));
    out.push_back(static_cast<char>(0x80u | ((cp >> 12) & 0x3Fu)));
    out.push_back(static_cast<char>(0x80u | ((cp >> 6) & 0x3Fu)));
    out.push_back(static_cast<char>(0x80u | (cp & 0x3Fu)));
  }
}

}  // namespace detail

// Decodes one STEP string token, quotes included, into UTF-8.
//
// In: token, the bytes between the quotes of one string parameter of a Part 21 file, as written —
// the delimiters are part of it and a directive never reads past the closing quote.
// Out: the UTF-8 text, or the first error and its byte index in token (the opening quote is 0) with
// an empty text. Case matters: a directive is spelled with uppercase letters, hex digits may be
// either case. '\r' and '\n' inside the content are dropped, every other byte that is not a
// backslash or an apostrophe is copied as it is.
// Cost: one pass over token. Thread safety: reads its input only.
inline StepDecoded step_decode_string(std::string_view token) {
  StepDecoded result;
  const auto fail = [](StepDecodeError error, std::size_t offset) {
    StepDecoded bad;
    bad.error = error;
    bad.offset = offset;
    return bad;
  };

  if (token.size() < 2 || token.front() != '\'' || token.back() != '\'') {
    return fail(StepDecodeError::not_a_string, 0);
  }
  const std::string_view content = token.substr(1, token.size() - 2);
  const std::size_t n = content.size();
  std::string out;
  out.reserve(n);

  std::size_t i = 0;
  while (i < n) {
    const char c = content[i];
    const std::size_t at = i + 1;  // index in the token of the byte content[i]
    if (c == '\'') {
      if (i + 1 >= n || content[i + 1] != '\'') {
        return fail(StepDecodeError::not_a_string, at);
      }
      out.push_back('\'');
      i += 2;
      continue;
    }
    if (c == '\r' || c == '\n') {
      ++i;
      continue;
    }
    if (c != '\\') {
      out.push_back(c);
      ++i;
      continue;
    }

    // A directive starting at content[i]; every error in it is reported at i.
    if (i + 1 < n && content[i + 1] == '\\') {
      out.push_back('\\');
      i += 2;
      continue;
    }
    if (i + 4 < n && content[i + 1] == 'X' && content[i + 2] == '\\') {
      const int hi = detail::step_hex_digit(content[i + 3]);
      const int lo = detail::step_hex_digit(content[i + 4]);
      if (hi < 0 || lo < 0) {
        return fail(StepDecodeError::bad_escape, at);
      }
      detail::step_append_utf8(out, static_cast<std::uint32_t>(hi * 16 + lo));
      i += 5;
      continue;
    }
    if (i + 3 < n && content[i + 1] == 'X' && content[i + 3] == '\\' &&
        (content[i + 2] == '2' || content[i + 2] == '4')) {
      // \X2\ runs of 4-digit UTF-16 code units, \X4\ runs of 8-digit code points, both closed \X0\.
      const bool wide = (content[i + 2] == '4');
      const std::size_t width = wide ? 8u : 4u;
      std::size_t k = i + 4;
      std::uint32_t high = 0;
      bool pending = false;
      for (;;) {
        if (k + 3 < n && content[k] == '\\' && content[k + 1] == 'X' && content[k + 2] == '0' &&
            content[k + 3] == '\\') {
          if (pending) {
            return fail(StepDecodeError::bad_code_point, at);
          }
          i = k + 4;
          break;
        }
        if (k + width > n) {
          return fail(StepDecodeError::bad_escape, at);
        }
        std::uint32_t unit = 0;
        for (std::size_t j = 0; j < width; ++j) {
          const int d = detail::step_hex_digit(content[k + j]);
          if (d < 0) {
            return fail(StepDecodeError::bad_escape, at);
          }
          unit = (unit << 4) | static_cast<std::uint32_t>(d);
        }
        k += width;
        if (wide) {
          if (unit > 0x10FFFFu || (unit >= 0xD800u && unit <= 0xDFFFu)) {
            return fail(StepDecodeError::bad_code_point, at);
          }
          detail::step_append_utf8(out, unit);
        } else if (unit >= 0xD800u && unit <= 0xDBFFu) {
          if (pending) {
            return fail(StepDecodeError::bad_code_point, at);
          }
          high = unit;
          pending = true;
        } else if (unit >= 0xDC00u && unit <= 0xDFFFu) {
          if (!pending) {
            return fail(StepDecodeError::bad_code_point, at);
          }
          detail::step_append_utf8(
              out, 0x10000u + ((high - 0xD800u) << 10) + (unit - 0xDC00u));
          pending = false;
        } else {
          if (pending) {
            return fail(StepDecodeError::bad_code_point, at);
          }
          detail::step_append_utf8(out, unit);
        }
      }
      continue;
    }
    if (i + 2 < n && content[i + 1] == 'S' && content[i + 2] == '\\') {
      if (i + 3 >= n) {
        return fail(StepDecodeError::bad_escape, at);
      }
      const unsigned char b = static_cast<unsigned char>(content[i + 3]);
      std::size_t next = i + 4;
      if (b == '\'' || b == '\\') {
        if (i + 4 >= n || static_cast<unsigned char>(content[i + 4]) != b) {
          return fail(StepDecodeError::bad_escape, at);
        }
        next = i + 5;
      } else if (b < 0x20 || b > 0x7E) {
        return fail(StepDecodeError::bad_escape, at);
      }
      detail::step_append_utf8(out, static_cast<std::uint32_t>(b) + 0x80u);
      i = next;
      continue;
    }
    if (i + 1 < n && content[i + 1] == 'P') {
      if (i + 3 >= n || content[i + 3] != '\\') {
        return fail(StepDecodeError::bad_escape, at);
      }
      const char p = content[i + 2];
      if (p == 'A') {
        i += 4;
        continue;
      }
      if (p >= 'B' && p <= 'I') {
        return fail(StepDecodeError::unsupported_page, at);
      }
      return fail(StepDecodeError::bad_escape, at);
    }
    if (i + 2 < n && content[i + 2] == '\\' && (content[i + 1] == 'N' || content[i + 1] == 'F')) {
      i += 3;
      continue;
    }
    return fail(StepDecodeError::bad_escape, at);
  }

  result.text = std::move(out);
  return result;
}

}  // namespace io
}  // namespace cad
