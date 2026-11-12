// stl.hpp — cad::io::stl_binary: the bytes of a binary STL file for a cad::mesh::TriMesh, the first
// writer of the io module and the end of the path B-rep -> mesh_polyhedron (cad/mesh/body_mesh.hpp)
// -> file (SPEC §11.1 export).
//
// What the format is. A binary STL file holds an 80-byte header, the triangle count as a uint32, and
// then 50 bytes per triangle: the normal and the three corners as float32 (12 values, the normal
// first and the corners in triangle order) followed by an attribute byte count as a uint16. STL has
// no shared points, so a corner used by several triangles is written once per triangle.
//
// Why bytes are returned and no file written. The result can then be compared byte for byte by a
// test, the caller chooses the destination (a file, a buffer, a socket, an in-memory archive
// member), and the library core stays free of I/O.
//
// Why every value is written with shifts. The format is little-endian by definition, so the bytes are
// emitted least significant first one at a time instead of copying a whole value: neither memcpy nor
// the host's byte order is involved, and the same mesh gives the same file on every platform, little-
// or big-endian (D-004).
//
// The float32 rounding. Every value is converted with static_cast<float>, i.e. rounded to nearest,
// and its IEEE binary32 bit pattern is what gets written. Coordinates beyond about 7 significant
// digits are lost; that is the limit of the format, not of this writer.
//
// The normal. For the triangle (t[0], t[1], t[2]) it is cross(points[t[1]] - points[t[0]],
// points[t[2]] - points[t[0]]) divided by its own length — the fixed formula, so the bits are
// reproducible (D-004). A triangle whose cross product has zero length (collinear or repeated
// corners) gets Vec3{0, 0, 0}: readers recompute the normal from the corners anyway, and a zero
// normal is the customary way of saying "none".
//
// Why the header text needs care. A file whose first bytes spell "solid" leads some readers to try
// ASCII STL on it, so callers should avoid a header that begins that way. The bytes themselves are
// copied as they are, zero and high bytes included.
//
// What is not done here. ASCII STL, colour or other attributes (the attribute byte count is always
// zero), and writing a file.
//
// Cost: O(m.tris.size()) and one allocation — the exact size is reserved before anything is written.
//
// Thread safety: reads m and header only, so concurrent calls on one const TriMesh are safe.
//
// Only <bit>, <cstddef>, <cstdint>, <string_view>, <vector>, cad/math/point3.hpp, cad/math/vec3.hpp
// and cad/mesh/body_mesh.hpp.
#pragma once

#include <bit>
#include <cstddef>
#include <cstdint>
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
    const cad::math::Point3 a = m.points[t[0]];
    const cad::math::Vec3 u = cad::math::cross(m.points[t[1]] - a, m.points[t[2]] - a);
    const double len = cad::math::length(u);
    const cad::math::Vec3 n = len > 0.0 ? u / len : cad::math::Vec3{0.0, 0.0, 0.0};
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

}  // namespace cad::io
