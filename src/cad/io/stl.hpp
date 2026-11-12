// stl.hpp — the two STL writers of cad::io: stl_binary, the bytes of a binary STL file, and
// stl_ascii, the text of an ASCII one, both for a cad::mesh::TriMesh. They are the first writers of
// the io module and the end of the path B-rep -> mesh_polyhedron (cad/mesh/body_mesh.hpp) -> file
// (SPEC §11.1 export).
//
// What the format is. STL stores a triangle soup: no shared points, so a corner used by several
// triangles is written once per triangle, and no colours or other attributes. It comes in two
// encodings, and both are written here.
//
// The binary layout. An 80-byte header, the triangle count as a uint32, then 50 bytes per triangle:
// the normal and the three corners as float32 (12 values, the normal first and the corners in
// triangle order) followed by an attribute byte count as a uint16.
//
// The ASCII layout. The solid line, then 7 lines per triangle in order, then the endsolid line:
//
//   solid name
//     facet normal nx ny nz
//       outer loop
//         vertex x y z      <- the three corners, in triangle order
//         vertex x y z
//         vertex x y z
//       endloop
//     endfacet
//   endsolid name
//
// with the indentation stl_ascii writes, every line ending in "\n" and the text ending with one.
//
// Why ASCII too. The text opens in a text editor and diffs as it is, which suits this project's
// human-readable aim, and many small tools that read STL expect this encoding. Its cost is size: 116
// characters per triangle even when every number prints as a single character, against the 50 bytes
// of the binary file, and more for ordinary coordinates.
//
// Why the ASCII numbers are the float32 values. Both writers round every value with
// static_cast<float>, so an ASCII file and a binary file of the same mesh hold the same numbers —
// the text is written from the float32, not from the double. A reader stores float32 anyway;
// coordinates beyond about 7 significant digits are lost, which is the limit of the format, not of
// these writers.
//
// Why std::to_chars with no format and no precision. The standard defines what it writes for a
// float: the shortest text that reads back as exactly that float32 (0.1 -> "0.1", 16777217.0 ->
// "16777216", 1e8 -> "1e+08", -0.0 -> "-0"). The text is therefore fixed by the value alone, not by
// the C library's printf or the locale, and a round trip through from_chars gives the same bits
// (D-004).
//
// The normal. For the triangle (t[0], t[1], t[2]) it is cross(points[t[1]] - points[t[0]],
// points[t[2]] - points[t[0]]) divided by its own length — the fixed formula of detail::tri_normal,
// which both writers use, so the values are reproducible (D-004). A triangle whose cross product has
// zero length (collinear or repeated corners) gets Vec3{0, 0, 0}, written as "0 0 0": readers
// recompute the normal from the corners anyway, and a zero normal is the customary way of saying
// "none".
//
// The name of an ASCII file. Every character of name outside '!' .. '~' — spaces, control
// characters, bytes >= 0x80 — becomes '_', so the name stays one token; an empty name writes no name
// and no space. The rule is there because a reader takes the first token after "solid" as the name,
// and a space in it would truncate what the reader sees.
//
// Why the header text of stl_binary needs care. A file whose first bytes spell "solid" leads some
// readers to try ASCII STL on it, so callers should avoid a header that begins that way — the word
// "solid" is what starts an ASCII file too. The bytes themselves are copied as they are, zero and
// high bytes included.
//
// Why bytes are returned and no file written. The result can then be compared byte for byte by a
// test, the caller chooses the destination (a file, a buffer, a socket, an in-memory archive
// member), and the library core stays free of I/O.
//
// Why every binary value is written with shifts. The format is little-endian by definition, so the
// bytes are emitted least significant first one at a time instead of copying a whole value: neither
// memcpy nor the host's byte order is involved, and the same mesh gives the same file on every
// platform, little- or big-endian (D-004).
//
// What is not done here. Reading STL, colour or other attributes (the attribute byte count is always
// zero), and writing a file.
//
// Cost: both are O(m.tris.size()). stl_binary does one allocation — the exact size is reserved before
// anything is written; stl_ascii builds O(m.tris.size()) characters into a string that grows as it is
// written.
//
// Thread safety: both read m and their header or name only, so concurrent calls on one const TriMesh
// are safe.
//
// Only <bit>, <charconv>, <cstddef>, <cstdint>, <string>, <string_view>, <vector>,
// cad/math/point3.hpp, cad/math/vec3.hpp and cad/mesh/body_mesh.hpp.
#pragma once

#include <bit>
#include <charconv>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/mesh/body_mesh.hpp"

namespace cad::io {

namespace detail {

// Appends v to out as 4 bytes, least significant first. Shifts only, so the bytes do not depend on
// the host's byte order (D-004).
inline void push_u32_le(std::vector<std::uint8_t>& out, std::uint32_t v) {
  out.push_back(static_cast<std::uint8_t>(v & 0xFFu));
  out.push_back(static_cast<std::uint8_t>((v >> 8) & 0xFFu));
  out.push_back(static_cast<std::uint8_t>((v >> 16) & 0xFFu));
  out.push_back(static_cast<std::uint8_t>(v >> 24));
}

// Appends x to out as a float32: static_cast<float> (round to nearest), then that value's IEEE
// binary32 bits written little-endian.
inline void push_f32_le(std::vector<std::uint8_t>& out, double x) {
  push_u32_le(out, std::bit_cast<std::uint32_t>(static_cast<float>(x)));
}

// Appends x to out as the characters std::to_chars writes for static_cast<float>(x) with no format or
// precision argument: the shortest text that reads back as exactly that float32 (e.g. 0.1 -> "0.1",
// 16777217.0 -> "16777216", 1e8 -> "1e+08", -0.0 -> "-0"). 32 characters is enough for any float32.
inline void push_f32_text(std::string& out, double x) {
  char buf[32];
  const std::to_chars_result res = std::to_chars(buf, buf + 32, static_cast<float>(x));
  out.append(buf, static_cast<std::size_t>(res.ptr - buf));
}

// Appends name to out with every character outside '!' .. '~' replaced by '_', so that the name stays
// one token on the solid line.
inline void push_name_token(std::string& out, std::string_view name) {
  constexpr unsigned char kFirst = static_cast<unsigned char>('!');
  constexpr unsigned char kLast = static_cast<unsigned char>('~');
  for (const char c : name) {
    const unsigned char u = static_cast<unsigned char>(c);
    out.push_back((u >= kFirst && u <= kLast) ? c : '_');
  }
}

// The STL normal of the triangle (a, b, c): cross(b - a, c - a) divided by its own length, or
// Vec3{0, 0, 0} when that cross product has zero length. The fixed formula behind both writers, so
// the values are reproducible (D-004).
inline cad::math::Vec3 tri_normal(const cad::math::Point3& a, const cad::math::Point3& b,
                                  const cad::math::Point3& c) {
  const cad::math::Vec3 u = cad::math::cross(b - a, c - a);
  const double len = cad::math::length(u);
  return len > 0.0 ? u / len : cad::math::Vec3{0.0, 0.0, 0.0};
}

}  // namespace detail

// The binary STL encoding of m.
// In: m, a triangle mesh with m.tris.size() <= 0xFFFFFFFF, every index of every triangle <
//   m.points.size(), and every coordinate finite; header, the header text, copied as it is — reads
//   only, and a header beginning with "solid" confuses some readers (see the file header).
// Out: the 84 + 50 * m.tris.size() bytes of the file: the first min(header.size(), 80) bytes of
//   header then zeros up to 80, m.tris.size() as a uint32, and for each triangle in order its normal
//   and three corners as float32 and a zero uint16. Points no triangle uses are not written.
// Cost: O(m.tris.size()), one allocation.
inline std::vector<std::uint8_t> stl_binary(const cad::mesh::TriMesh& m, std::string_view header) {
  std::vector<std::uint8_t> out;
  out.reserve(84u + 50u * m.tris.size());
  const std::size_t n_copy = header.size() < 80u ? header.size() : 80u;
  for (std::size_t i = 0; i < n_copy; ++i) {
    out.push_back(static_cast<std::uint8_t>(header[i]));
  }
  for (std::size_t i = n_copy; i < 80u; ++i) {
    out.push_back(0);
  }
  detail::push_u32_le(out, static_cast<std::uint32_t>(m.tris.size()));
  for (const auto& t : m.tris) {
    const cad::math::Point3& a = m.points[t[0]];
    const cad::math::Vec3 n = detail::tri_normal(a, m.points[t[1]], m.points[t[2]]);
    detail::push_f32_le(out, n.x);
    detail::push_f32_le(out, n.y);
    detail::push_f32_le(out, n.z);
    for (const std::uint32_t i : t) {
      const cad::math::Point3& p = m.points[i];
      detail::push_f32_le(out, p.x);
      detail::push_f32_le(out, p.y);
      detail::push_f32_le(out, p.z);
    }
    out.push_back(0);  // the attribute byte count, a uint16 of value 0
    out.push_back(0);
  }
  return out;
}

// The ASCII STL text of m.
// In: m, a triangle mesh with every index of every triangle < m.points.size() and every coordinate
//   finite (the same precondition as stl_binary); name, the solid name — only the characters '!' ..
//   '~' are kept, every other character becomes '_', and an empty name writes no name at all.
// Out: the whole file, every line ending in "\n" and the text ending with one: the solid line, then
//   for each triangle in order the facet line with its normal, "    outer loop", the three vertex
//   lines, "    endloop" and "  endfacet", then the endsolid line. 7 lines per triangle, so
//   2 + 7 * m.tris.size() lines. Numbers are the float32 values stl_binary writes, in the shortest
//   form that reads back as the same float32; a degenerate triangle's normal is "0 0 0".
// Cost: O(m.tris.size()) characters; the string grows as it is built.
inline std::string stl_ascii(const cad::mesh::TriMesh& m, std::string_view name) {
  std::string out;
  out += "solid";
  if (!name.empty()) {
    out += ' ';
    detail::push_name_token(out, name);
  }
  out += '\n';
  for (const auto& t : m.tris) {
    const cad::math::Point3& a = m.points[t[0]];
    const cad::math::Vec3 n = detail::tri_normal(a, m.points[t[1]], m.points[t[2]]);
    out += "  facet normal ";
    detail::push_f32_text(out, n.x);
    out += ' ';
    detail::push_f32_text(out, n.y);
    out += ' ';
    detail::push_f32_text(out, n.z);
    out += "\n    outer loop\n";
    for (const std::uint32_t i : t) {
      const cad::math::Point3& p = m.points[i];
      out += "      vertex ";
      detail::push_f32_text(out, p.x);
      out += ' ';
      detail::push_f32_text(out, p.y);
      out += ' ';
      detail::push_f32_text(out, p.z);
      out += '\n';
    }
    out += "    endloop\n  endfacet\n";
  }
  out += "endsolid";
  if (!name.empty()) {
    out += ' ';
    detail::push_name_token(out, name);
  }
  out += '\n';
  return out;
}

}  // namespace cad::io
