// obj_read.hpp — read_obj of cad::io: the triangle mesh in a Wavefront OBJ text. It is the reader for
// what obj_text (cad/io/obj.hpp, T-102) writes, and it also reads the vertex and face lines of the OBJ
// files other programs write, so a mesh can go out as text and come back and obj_text can be checked by
// a round trip. Importing a mesh from another program is the other use (SPEC §11).
//
// The round trip is exact. obj_text writes each coordinate with std::to_chars and no format and no
// precision — the shortest text that reads back as exactly that double — and this file reads it with
// std::from_chars and chars_format::general, its exact inverse. The text of obj_text therefore reads
// back as the same mesh bit for bit: same points in the same order, same triangles in the same order.
//
// Lines. The text is split at '\n': line 1 is what comes before the first '\n', a last line without a
// '\n' counts as a line, and text ending in '\n' has no extra empty line to read. A '\r' at the end of a
// line is removed, so CRLF files read as LF files. A line is then cut into tokens: the maximal runs of
// characters other than ' ' and '\t'. A line is read by its first token — the keyword — compared whole,
// so "v1" is not "v" and "fx" is not "f".
//
// What is read, and what is skipped.
//   - no tokens, or a first token starting with '#': a blank line or a comment, skipped;
//   - "v": the next three tokens are x, y, z, appended as one Point3. Tokens after the third are not
//     read: they are a w component or vertex colours, which a point of this library holds no room for;
//   - "f": the rest of the line is the face's corners, triangulated into triangles of the mesh;
//   - anything else — vn, vt, o, g, s, usemtl, mtllib, l — is skipped.
//
// Why normals, texture coordinates, groups and materials are skipped rather than refused. This library
// has no use for them: a TriMesh is points and triangles, and a triangle's normal is implied by the
// order of its corners, which the f line already gives. Refusing every file that carries them would
// refuse most OBJ files in circulation for data nothing downstream reads. A skipped line cannot affect
// the mesh: only v and f lines add anything to it.
//
// Why what is read is read strictly. A misread number or index must be refused, never returned as a
// wrong mesh: a coordinate must be one whole double and finite, and a corner must name a point declared
// on an earlier line. Where a number is expected, std::from_chars with chars_format::general must read
// the whole token — a leading '+', a hex number, "1.0.0" or "1e39"-style overflow is bad_number — and
// "inf", "infinity" and "nan" in any case are the numbers they name, which is what makes a non-finite
// coordinate not_finite rather than a silent coordinate. One input gives one result: the line splitting,
// the keyword comparison, the number parsing and the order below are fixed, so the same text always
// gives the same mesh or the same error on the same line (D-004).
//
// Relative indices. OBJ counts points from 1, and a negative corner counts back from the points already
// declared, so -1 is the last point declared. Both forms are resolved against the number of points
// declared on earlier lines — a later v line is not visible to an f line — and a corner that names no
// such point, 0 included, is bad_index. Points are stored as read: no merging, since OBJ already shares
// points by naming them, and a point no face uses stays.
//
// Polygons. A face line with k corners gives the k-2 triangles {c0, c(i), c(i+1)} for i = 1 .. k-2, a
// fan from the first corner, appended in that order; a face of three corners gives one triangle. Faces
// and corners are read in text order and appended in it, so the triangle order is the file's.
//
// Errors. The first line in text order that has an error is reported, and within a line the errors come
// in token order — x then y then z on a v line, one corner at a time on an f line — and the read stops
// there, so a later error is never reported instead of an earlier one. line is that line's 1-based
// number and the mesh is empty.
//
// Cost: O(text.size()). The tokens of one line and the corners of one face are held in two vectors that
// are reused line after line; the text is read, never copied.
//
// Thread safety: the call reads its input only, so concurrent calls on one string are safe.
//
// Only <charconv>, <cmath>, <cstddef>, <cstdint>, <string_view>, <system_error>, <vector>,
// cad/math/point3.hpp and cad/mesh/body_mesh.hpp.
#pragma once

#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string_view>
#include <system_error>
#include <vector>

#include "cad/math/point3.hpp"
#include "cad/mesh/body_mesh.hpp"

namespace cad::io {

// Why read_obj refused its input. none on success.
enum class ObjReadError : std::uint8_t {
  none,
  too_few,    // a v line with fewer than 3 numbers, or an f line with fewer than 3 corners
  bad_number, // one of the 3 coordinates of a v line is not entirely one double
  not_finite, // a coordinate reads as infinite or NaN
  bad_index,  // an f corner whose index is not an integer, is 0, or names no point declared so far
};

// The result: on success error == none, line == 0 and mesh is the mesh; otherwise mesh is empty (no
// points, no triangles) and line is the 1-based number of the line with the error.
struct ObjRead {
  ObjReadError error = ObjReadError::none;
  cad::mesh::TriMesh mesh;
  std::uint32_t line = 0;
};

namespace detail {

// Fills out with the tokens of line: the maximal runs of characters other than ' ' and '\t', in order.
// out is cleared first, so one vector serves every line of a read.
inline void obj_tokenize(std::string_view line, std::vector<std::string_view>& out) {
  out.clear();
  std::size_t p = 0;
  while (p < line.size()) {
    while (p < line.size() && (line[p] == ' ' || line[p] == '\t')) ++p;
    const std::size_t b = p;
    while (p < line.size() && line[p] != ' ' && line[p] != '\t') ++p;
    if (p > b) out.push_back(line.substr(b, p - b));
  }
}

// True when tok is entirely one double — std::from_chars(first, last, double&) with
// chars_format::general consumes all of it without error — and puts it in out. A leading '+', a hex
// number, "1.0.0" or a value out of double range give false; "inf" and "nan" in any case give true.
inline bool obj_token_double(std::string_view tok, double& out) {
  const std::from_chars_result r = std::from_chars(tok.data(), tok.data() + tok.size(), out,
                                                   std::chars_format::general);
  return r.ec == std::errc{} && r.ptr == tok.data() + tok.size();
}

// True when tok is entirely one base-10 integer of the same spelling std::from_chars writes for
// std::int64_t — all of it consumed, no error, and a '-' sign only — and puts it in out. "3.0", "+3",
// "0x3" and a value beyond int64 give false.
inline bool obj_token_int64(std::string_view tok, std::int64_t& out) {
  const std::from_chars_result r = std::from_chars(tok.data(), tok.data() + tok.size(), out, 10);
  return r.ec == std::errc{} && r.ptr == tok.data() + tok.size();
}

}  // namespace detail

// The mesh in a Wavefront OBJ text.
// In: text, the whole file. See the file header for the line and token rules, what is read and what is
//   skipped, the two index forms and the fan triangulation of a polygon.
// Out: error == none, line == 0 and mesh, on success: one point per v line in text order, coordinates as
//   read (no merging, unused points kept), and one triangle per corner triple of the f lines in text
//   order. Otherwise error says why, mesh is empty and line is the 1-based number of the first line with
//   an error.
// Cost: O(text.size()). Reads text only, so concurrent calls on one string are safe.
inline ObjRead read_obj(std::string_view text) {
  ObjRead out{};
  std::vector<std::string_view> tok;   // the tokens of the line being read
  std::vector<std::uint32_t> corners;  // the corners of the face being read, resolved to point indices
  std::size_t pos = 0;
  std::uint32_t line_no = 0;

  while (pos < text.size()) {
    const std::size_t nl = text.find('\n', pos);
    const std::size_t end = (nl == std::string_view::npos) ? text.size() : nl;
    std::string_view line = text.substr(pos, end - pos);
    if (!line.empty() && line.back() == '\r') line.remove_suffix(1);
    ++line_no;

    detail::obj_tokenize(line, tok);
    if (tok.empty() || tok[0][0] == '#') {
      // blank line or comment
    } else if (tok[0] == "v") {
      if (tok.size() < 4) return ObjRead{ObjReadError::too_few, cad::mesh::TriMesh{}, line_no};
      double c[3] = {0.0, 0.0, 0.0};
      for (std::size_t k = 0; k < 3; ++k) {
        if (!detail::obj_token_double(tok[k + 1], c[k])) {
          return ObjRead{ObjReadError::bad_number, cad::mesh::TriMesh{}, line_no};
        }
        if (!std::isfinite(c[k])) {
          return ObjRead{ObjReadError::not_finite, cad::mesh::TriMesh{}, line_no};
        }
      }
      out.mesh.points.push_back(cad::math::Point3{c[0], c[1], c[2]});
    } else if (tok[0] == "f") {
      if (tok.size() < 4) return ObjRead{ObjReadError::too_few, cad::mesh::TriMesh{}, line_no};
      // The points an index may name: those declared on the lines read so far.
      const std::int64_t declared = static_cast<std::int64_t>(out.mesh.points.size());
      corners.clear();
      for (std::size_t k = 1; k < tok.size(); ++k) {
        std::string_view field = tok[k];  // the corner: the index, then v/t references this library drops
        const std::size_t slash = field.find('/');
        if (slash != std::string_view::npos) field = field.substr(0, slash);
        std::int64_t v = 0;
        if (!detail::obj_token_int64(field, v)) {
          return ObjRead{ObjReadError::bad_index, cad::mesh::TriMesh{}, line_no};
        }
        const std::int64_t p = (v > 0) ? v - 1 : declared + v;  // v == 0 fails the bound below
        if (v == 0 || p < 0 || p >= declared) {
          return ObjRead{ObjReadError::bad_index, cad::mesh::TriMesh{}, line_no};
        }
        corners.push_back(static_cast<std::uint32_t>(p));
      }
      for (std::size_t k = 1; k + 1 < corners.size(); ++k) {
        out.mesh.tris.push_back({corners[0], corners[k], corners[k + 1]});
      }
    }
    if (nl == std::string_view::npos) break;
    pos = nl + 1;
  }
  return out;
}

}  // namespace cad::io
