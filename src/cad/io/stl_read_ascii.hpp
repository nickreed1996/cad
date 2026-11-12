// stl_read_ascii.hpp — read_stl_ascii of cad::io: the triangle mesh in an ASCII STL file. It is the
// text counterpart of read_stl_binary (cad/io/stl_read.hpp, T-099) and reads what stl_ascii
// (cad/io/stl.hpp, T-084) writes as well as the ASCII files other programs write, so a mesh can go
// out as text and come back, and the two writers of one mesh can be compared (SPEC §11).
//
// The grammar, read token by token:
//
//   "solid", then everything up to and including the end of that line is the name;
//   then any number of facets, each exactly:
//     "facet" "normal" N N N "outer" "loop"
//     "vertex" X Y Z  "vertex" X Y Z  "vertex" X Y Z
//     "endloop" "endfacet"
//   then "endsolid", then everything up to the end of that line is its name; after that only
//   whitespace may follow.
//
// A token is a maximal run of characters that are not whitespace, whitespace being ' ', '\t', '\n',
// '\r', '\v' and '\f', so CRLF line ends and any indentation are accepted and several facets' tokens
// may share one line. Keywords are compared exactly, so "SOLID" is not "solid". Everything after
// "solid" up to the end of its line is skipped without looking at it: the name may hold spaces or
// words that look like keywords, and stl_ascii writes the name it was given there.
//
// Why the grammar is strict. A half-read or misread file must be refused, never returned as a
// smaller or shifted mesh: a missing "vertex" or a misspelled keyword stops the read with an error
// and an empty mesh, and the text is not re-guessed. One input gives one result — the token stream, the
// keyword comparisons and the number parsing below are fixed, so the same text always gives the same
// mesh (D-004).
//
// Why std::from_chars. Where a number is expected, the token must be read whole by
// std::from_chars(first, last, float&) with chars_format::general: it is exact (correctly rounded),
// independent of the locale, and the reverse of the std::to_chars that stl_ascii writes, so the text
// of stl_ascii reads back as the same float32 bits. Nothing else in the token is allowed — a leading
// '+', a hex number, "1.0.0" or "1e39" (out of range for float) is bad_number — and "inf", "infinity"
// and "nan" in any case are the numbers they name, which is what makes a non-finite corner an error
// rather than a silent 0.
//
// Why float32 and the same merge as read_stl_binary. STL holds float32 coordinates, and a reader
// that keeps two corners apart cannot say which points a mesh shares. Two corners are one point
// exactly when their three float32 values have identical bit patterns, using detail::corner_hash and
// the order of first appearance from read_stl_binary, so a binary file and an ASCII file of one mesh
// read to the same TriMesh (and 0.0 and -0.0, whose bits differ, stay two points). Joining corners
// that are merely close is welding, a separate step with a caller-chosen tolerance, not done here.
//
// Why the normal is ignored. As in stl_read.hpp: it is redundant with the corner order, it is often
// wrong in files written by other programs, and stl_ascii recomputes it from the corners when
// writing, so what a read file says about it cannot be preserved anyway. A normal component may be
// any float, NaN and infinities included, and is then dropped. It must still be a number: "x" where
// a normal component belongs is bad_number, not a zero normal.
//
// The line number. On success line is 0. On failure it is the line of the offending token: 1 plus
// the number of '\n' characters before that token. When the text ended where a token was expected,
// it is 1 plus the number of '\n' in the whole text — one past its last line. Errors are the first
// offending token in text order, so the parse stops at the first one and a later bad token is never
// reported instead of an earlier one; the mesh is then empty (no points, no triangles).
//
// Cost: O(text.size()) expected. The two result vectors and the lookup are allocated as the facets
// come in; the text is read, not copied, and the line number is counted only for an error.
//
// Thread safety: the call reads its input only, so concurrent calls on one string are safe.
//
// Only <array>, <bit>, <charconv>, <cmath>, <cstddef>, <cstdint>, <string_view>, <system_error>,
// <unordered_map>, cad/io/stl_read.hpp, cad/math/point3.hpp and cad/mesh/body_mesh.hpp.
#pragma once

#include <array>
#include <bit>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string_view>
#include <system_error>
#include <unordered_map>

#include "cad/io/stl_read.hpp"
#include "cad/math/point3.hpp"
#include "cad/mesh/body_mesh.hpp"

namespace cad::io {

// Why read_stl_ascii refused its input. none on success.
enum class StlTextError : std::uint8_t {
  none,
  syntax,      // a token is not the keyword the grammar expects there, or the text ends early, or
               // there is a token after the endsolid line
  bad_number,  // a token where a number is expected is not entirely one float (see below)
  not_finite,  // a corner coordinate reads as infinite or NaN
};

// The result: on success error == none, line == 0 and mesh is the mesh; otherwise mesh is empty (no
// points, no triangles) and line is the line of the offending token: 1 + the number of '\n' characters
// before it; when the text ended early, 1 + the number of '\n' in the whole text.
struct StlTextRead {
  StlTextError error = StlTextError::none;
  cad::mesh::TriMesh mesh;
  std::uint32_t line = 0;
};

// The mesh in an ASCII STL file.
// In: text, the whole file. See the file header for the grammar and the number rule; the name lines
//   are skipped and the normals are read and dropped.
// Out: error == none and mesh, on success: corners merged by float32 bit pattern in order of first
//   appearance, tris[t] the corner indices of facet t in file order, degenerate triangles kept.
//   Otherwise error says why, mesh is empty and line is the line of the first offending token.
// Cost: O(text.size()) expected. Reads text only, so concurrent calls on one string are safe.
inline StlTextRead read_stl_ascii(std::string_view text) {
  StlTextRead out{};
  std::unordered_map<std::array<std::uint32_t, 3>, std::uint32_t, detail::corner_hash> first;
  std::size_t p = 0;    // the next character to read
  std::size_t tok = 0;  // where the token last read starts
  float value = 0.0f;   // the number last read

  // The line of position at: 1 + the number of '\n' before it.
  const auto line_at = [&](std::size_t at) {
    std::uint32_t n = 1u;
    for (std::size_t k = 0; k < at; ++k) {
      n += static_cast<std::uint32_t>(text[k] == '\n');
    }
    return n;
  };
  // The failed result for the token starting at at. A fresh result: its mesh is empty from the
  // start, so nothing read so far is returned and no partially filled result is copied out of.
  const auto fail = [&](StlTextError why, std::size_t at) {
    StlTextRead r{};
    r.error = why;
    r.line = line_at(at);
    return r;
  };
  const auto is_ws = [](char c) {
    return c == ' ' || c == '\t' || c == '\n' || c == '\r' || c == '\v' || c == '\f';
  };
  // The next token, and tok at its first character. Empty when the text has ended.
  const auto next_token = [&]() {
    while (p < text.size() && is_ws(text[p])) {
      ++p;
    }
    tok = p;
    while (p < text.size() && !is_ws(text[p])) {
      ++p;
    }
    return text.substr(tok, p - tok);
  };
  // True when the next token is exactly the keyword w. End of text is not a keyword.
  const auto keyword = [&](std::string_view w) { return next_token() == w; };
  // Value at the next token, or false with why == bad_number when the token is not entirely one
  // float, and why == syntax when the text ended.
  const auto number = [&](std::uint32_t& bits, StlTextError& why) {
    const std::string_view t = next_token();
    if (t.empty()) {
      why = StlTextError::syntax;
      return false;
    }
    const std::from_chars_result r = std::from_chars(t.data(), t.data() + t.size(), value,
                                                    std::chars_format::general);
    if (r.ec != std::errc{} || r.ptr != t.data() + t.size()) {
      why = StlTextError::bad_number;
      return false;
    }
    bits = std::bit_cast<std::uint32_t>(value);
    return true;
  };

  if (!keyword("solid")) {
    return fail(StlTextError::syntax, tok);
  }
  while (p < text.size() && text[p] != '\n') {  // the name, whatever it holds
    ++p;
  }

  bool closed = false;
  while (!closed) {
    const std::string_view t = next_token();
    if (t == "endsolid") {
      closed = true;
      break;
    }
    if (t != "facet") {  // includes the end of the text
      return fail(StlTextError::syntax, tok);
    }
    if (!keyword("normal")) {
      return fail(StlTextError::syntax, tok);
    }
    std::uint32_t ignored = 0u;
    for (int k = 0; k < 3; ++k) {  // the normal: three numbers, read and dropped
      StlTextError why = StlTextError::none;
      if (!number(ignored, why)) {
        return fail(why, tok);
      }
    }
    if (!keyword("outer")) {
      return fail(StlTextError::syntax, tok);
    }
    if (!keyword("loop")) {
      return fail(StlTextError::syntax, tok);
    }
    std::array<std::uint32_t, 3> ix{};
    for (std::size_t k = 0; k < 3u; ++k) {
      if (!keyword("vertex")) {
        return fail(StlTextError::syntax, tok);
      }
      std::array<std::uint32_t, 3> key{};
      for (std::size_t j = 0; j < 3u; ++j) {
        StlTextError why = StlTextError::none;
        if (!number(key[j], why)) {
          return fail(why, tok);
        }
        if (!std::isfinite(std::bit_cast<float>(key[j]))) {
          return fail(StlTextError::not_finite, tok);
        }
      }
      const auto found = first.find(key);
      if (found != first.end()) {
        ix[k] = found->second;
      } else {
        ix[k] = static_cast<std::uint32_t>(out.mesh.points.size());
        out.mesh.points.push_back(cad::math::Point3{static_cast<double>(std::bit_cast<float>(key[0])),
                                                    static_cast<double>(std::bit_cast<float>(key[1])),
                                                    static_cast<double>(std::bit_cast<float>(key[2]))});
        first.emplace(key, ix[k]);
      }
    }
    if (!keyword("endloop")) {
      return fail(StlTextError::syntax, tok);
    }
    if (!keyword("endfacet")) {
      return fail(StlTextError::syntax, tok);
    }
    out.mesh.tris.push_back(ix);
  }

  while (p < text.size() && text[p] != '\n') {  // the name after endsolid
    ++p;
  }
  while (p < text.size() && is_ws(text[p])) {
    ++p;
  }
  if (p != text.size()) {
    return fail(StlTextError::syntax, p);
  }
  return out;
}

}  // namespace cad::io
