// obj.hpp — obj_text, the Wavefront OBJ text of a cad::mesh::TriMesh, in cad::io. Like the STL
// writers of stl.hpp it returns text and writes no file; unlike them it keeps the mesh's shared
// points, so it is the readable export of this library.
//
// What the format is. A Wavefront OBJ file is plain text, one item per line: a line starting with 'v'
// declares a point, a line starting with 'f' declares a face whose corners are references to points
// already declared. Because the points are declared once and named by their position, a point shared
// by several triangles is written once — the opposite of STL's triangle soup (stl.hpp).
//
// The layout written. Three kinds of line, in this order, every one ending in "\n":
//
//   o <name>        only when name is not empty
//   v <x> <y> <z>   one per point of m.points, in order
//   f <a> <b> <c>   one per triangle of m.tris, in order
//
// with one space between the items of a line and nothing else.
//
// Why nothing else is written. A face's normal is implied by the order of its three corners, which is
// the order m.tris already stores them in, so writing one would duplicate it. Groups, materials,
// texture coordinates and smoothing groups are rendering data: this library holds none of it, and an
// OBJ reader treats every one of those lines as optional.
//
// Why doubles and not float32. OBJ is text and its numbers have no fixed width or precision, so the
// shortest text that reads back as exactly the double can be written and a round trip through a
// reader keeps every bit. STL cannot do this: binary STL stores float32, and stl_ascii writes the
// float32 values too so that the two encodings of one mesh agree (see stl.hpp).
//
// Why std::to_chars with no format and no precision. The standard defines what it writes for a double:
// the shortest text that reads back as exactly that double, in fixed or scientific notation,
// whichever is shorter (fixed on a tie). The text is therefore fixed by the value alone, not by the C
// library's printf or the locale, and a round trip through from_chars gives the same bits (D-004).
//
// Why the indices are 1-based, and why the +1 is done in uint64. OBJ counts points from 1, not 0, so
// every index is written one greater than its position in m.points. The addition happens after the
// index is widened to std::uint64_t, so the largest std::uint32_t index does not wrap.
//
// The name. Every character of name outside '!' .. '~' — spaces, control characters, bytes >= 0x80 —
// becomes '_' so the name stays one token, the same rule stl.hpp uses for the solid name, because a
// reader takes the first token after "o" as the name and a space in it would truncate what the reader
// sees. An empty name writes no o line and no space.
//
// Why the text is returned and no file written. A test can compare it character for character, the
// caller chooses the destination (a file, a buffer, a socket, an in-memory archive member), and the
// library core stays free of I/O — the reasons stl.hpp gives for the same choice.
//
// Cost: O(m.points.size() + m.tris.size()) characters; the string grows as it is built.
//
// Thread safety: obj_text reads m and name only, so concurrent calls on one const TriMesh are safe.
//
// Only <charconv>, <cstddef>, <cstdint>, <string>, <string_view>, cad/io/stl.hpp,
// cad/math/point3.hpp and cad/mesh/body_mesh.hpp.
#pragma once

#include <charconv>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>

#include "cad/io/stl.hpp"
#include "cad/math/point3.hpp"
#include "cad/mesh/body_mesh.hpp"

namespace cad::io {

namespace detail {

// Appends x to out as the characters std::to_chars(first, last, x) writes for the double x with no
// format and no precision: the shortest text that reads back as exactly x, in fixed or scientific
// notation, whichever is shorter (fixed on a tie). Examples: 0.1 -> "0.1", -0.0 -> "-0",
// 123456789012345680.0 -> "123456789012345680", 1e16 -> "1e+16", 5e-324 -> "5e-324". A 32-char buffer
// is enough for any double.
inline void push_f64_text(std::string& out, double x) {
  char buf[32];
  const std::to_chars_result res = std::to_chars(buf, buf + 32, x);
  out.append(buf, static_cast<std::size_t>(res.ptr - buf));
}

// Appends v to out in decimal, as std::to_chars writes it (no sign, no leading zeros).
inline void push_u64_text(std::string& out, std::uint64_t v) {
  char buf[32];
  const std::to_chars_result res = std::to_chars(buf, buf + 32, v);
  out.append(buf, static_cast<std::size_t>(res.ptr - buf));
}

}  // namespace detail

// The Wavefront OBJ text of m.
// In: m, a triangle mesh whose triangles index m.points (every index < m.points.size()) and whose
//   coordinates are finite; name, the object name — kept as one token with detail::push_name_token
//   (every character outside '!' .. '~' becomes '_'); empty writes no o line.
// Out, every line ending in "\n":
//   "o <name>"            only when name is not empty
//   "v <x> <y> <z>"       one per point of m.points, in order, unused points included
//   "f <a> <b> <c>"       one per triangle of m.tris, in order: its three indices plus 1 (OBJ indices
//                         start at 1), computed as std::uint64_t{i} + 1 so the largest uint32 index
//                         does not wrap
// with one space between items and numbers written by detail::push_f64_text and push_u64_text. No
// normals, texture coordinates, groups, materials or comments. An empty mesh with an empty name gives
// "".
// Cost: O(points + triangles) characters; the string grows as it is built.
inline std::string obj_text(const cad::mesh::TriMesh& m, std::string_view name) {
  std::string out;
  if (!name.empty()) {
    out += "o ";
    detail::push_name_token(out, name);
    out += '\n';
  }
  for (const cad::math::Point3& p : m.points) {
    out += "v ";
    detail::push_f64_text(out, p.x);
    out += ' ';
    detail::push_f64_text(out, p.y);
    out += ' ';
    detail::push_f64_text(out, p.z);
    out += '\n';
  }
  for (const auto& t : m.tris) {
    out += "f";
    for (const std::uint32_t i : t) {
      out += ' ';
      detail::push_u64_text(out, static_cast<std::uint64_t>(i) + 1u);
    }
    out += '\n';
  }
  return out;
}

}  // namespace cad::io
