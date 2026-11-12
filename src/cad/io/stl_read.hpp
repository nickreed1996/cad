// stl_read.hpp — read_stl_binary of cad::io: the triangle mesh in a binary STL file. It is the
// reader that matches stl_binary (cad/io/stl.hpp, T-084) and the first reader of the io module: a
// mesh someone else made can come in, and a file just written can be read back and compared
// (SPEC §11).
//
// The layout read. An 80-byte header (ignored), the triangle count as a little-endian uint32 at
// offset 80, then count records of 50 bytes, record t at offset 84 + 50 * t: the normal as 3 float32
// (ignored), the three corners as 3 float32 each (x, y, z), and a uint16 attribute (ignored). Every
// float32 and the count are read with shifts — the mirror of the way stl_binary writes them — so the
// bytes mean the same thing whatever the host's byte order, and std::bit_cast turns the 4 bytes of a
// float32 into a float; the float then becomes a double exactly (D-004).
//
// Why the size must match exactly. A file whose byte count is not 84 + 50 * count is refused rather
// than read as far as it goes: a truncated file would give a mesh missing its last triangles and a
// padded one bytes nobody asked for, both silently. The same check refuses an ASCII STL file, whose
// first 4 bytes past the header are text, not a count that fits its own body. Only the size decides,
// so a file whose header begins with "solid" is read as binary like any other; ASCII STL is not read
// here. The expected size is computed in std::uint64_t, which cannot overflow for any count a uint32
// holds.
//
// Why the normal is ignored. It is redundant with the corner order — cross(b - a, c - a) gives it —
// it is often wrong in files written by other programs, and stl_binary recomputes it from the corners
// when writing, so what a read file says about it cannot be preserved anyway. Any bits are accepted,
// NaN included. The attribute byte count is likewise read and dropped.
//
// Why corners are merged by bit pattern and not by distance. STL repeats every corner of every
// triangle, and a reader that keeps them apart cannot say which points a mesh shares. Two corners are
// one point exactly when their three float32 values have identical bit patterns: no tolerance, no
// ordering rule, and the same file always gives the same mesh (D-004). Two corners equal in value are
// then one point, and 0.0 and -0.0, whose bits differ, are two. Joining corners that are merely close
// is a separate step (welding), not done here, because it needs a tolerance the caller must choose.
//
// The fixed order of the points (D-004). points holds one entry per distinct corner, in order of
// first appearance: triangle 0's corners 0, 1, 2, then triangle 1's, and so on. tris[t] holds the
// indices of triangle t's corners in file order. The lookup behind the merge (a hash of the three
// uint32 bit patterns) only decides how fast a repeated corner is found; the result depends on the
// order of first appearance alone, never on the lookup, so it is the same in every build and at any
// thread count.
//
// Degenerate triangles are kept as they are: a triangle whose corners merge into fewer than three
// points is stored with the repeated indices, and a file whose count is 0 gives an empty mesh.
//
// The error order. bytes.size() < 84 gives too_short (there is no count to read); then
// bytes.size() != 84 + 50 * count gives size_mismatch; then the triangles are checked in order and,
// within one triangle, its corners in order and each corner's coordinates x, y then z: the first
// coordinate for which std::isfinite is false gives not_finite. The first failure of that kind stops
// the read, so a later bad triangle is never reported instead of an earlier one. On failure the mesh
// is empty (no points, no triangles) and triangle is the index of the first triangle with a
// non-finite corner, 0 for the two size errors.
//
// Point indices are uint32_t, so a file with more than 0xFFFFFFFF distinct corners is out of range
// and is not supported.
//
// Cost: O(count) expected. The result's two vectors and the lookup are allocated; the input is read,
// not copied.
//
// Thread safety: the call reads its input only, so concurrent calls on one buffer are safe.
//
// Only <array>, <bit>, <cmath>, <cstddef>, <cstdint>, <span>, <unordered_map>, <vector>,
// cad/math/point3.hpp and cad/mesh/body_mesh.hpp.
#pragma once

#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <unordered_map>
#include <vector>

#include "cad/math/point3.hpp"
#include "cad/mesh/body_mesh.hpp"

namespace cad::io {

// Why read_stl_binary refused its input. none on success.
enum class StlReadError : std::uint8_t {
  none,
  too_short,     // fewer than 84 bytes (the header and the triangle count)
  size_mismatch, // the size is not exactly 84 + 50 * count (computed in std::uint64_t)
  not_finite,    // a corner coordinate is infinite or NaN
};

// The result: on success error == none and mesh is the mesh; otherwise mesh is empty (no points, no
// triangles) and triangle is the index of the first triangle with a non-finite corner (0 for the
// other errors).
struct StlRead {
  StlReadError error = StlReadError::none;
  cad::mesh::TriMesh mesh;
  std::uint32_t triangle = 0;
};

namespace detail {

// The little-endian uint32 whose first byte is *p. Shifts only, so the four bytes are read the same
// way whatever the host's byte order — the mirror of push_u32_le in cad/io/stl.hpp.
inline std::uint32_t u32_le(const std::uint8_t* p) {
  return static_cast<std::uint32_t>(p[0]) | (static_cast<std::uint32_t>(p[1]) << 8) |
         (static_cast<std::uint32_t>(p[2]) << 16) | (static_cast<std::uint32_t>(p[3]) << 24);
}

// The float32 whose bits are the little-endian uint32 whose first byte is *p.
inline float f32_le(const std::uint8_t* p) { return std::bit_cast<float>(u32_le(p)); }

// The hash of a corner: FNV-1a over the 12 bytes of its three float32 bit patterns, least significant
// byte of each word first, so it does not depend on the host's byte order. It only speeds up the
// merge; two corners with the same hash and different bits are still two points.
struct corner_hash {
  std::size_t operator()(const std::array<std::uint32_t, 3>& k) const noexcept {
    std::uint64_t h = 14695981039346656037ULL;
    for (const std::uint32_t v : k) {
      for (int i = 0; i < 4; ++i) {
        h ^= static_cast<std::uint64_t>((v >> (8 * i)) & 0xFFu);
        h *= 1099511628211ULL;
      }
    }
    return static_cast<std::size_t>(h);
  }
};

}  // namespace detail

// The mesh in a binary STL file.
// In: bytes, the whole file. count, the uint32 at offset 80, decides how many records follow; the
//   header, the normals and the attributes are read and dropped.
// Out: error == none and mesh, on success; otherwise error says why and mesh is empty. A corner is a
//   point on its own unless a corner read before it has identical float32 bits, so points is in order
//   of first appearance and tris[t] holds triangle t's corner indices in file order (see the file
//   header). not_finite reports the first triangle with a non-finite corner coordinate in triangle.
// Errors, in this order: too_short, size_mismatch, not_finite.
// Cost: O(count) expected, O(count) storage. Reads bytes only, so concurrent calls on one buffer are
// safe.
inline StlRead read_stl_binary(std::span<const std::uint8_t> bytes) {
  StlRead out{};
  if (bytes.size() < 84u) {
    out.error = StlReadError::too_short;
    return out;
  }
  const std::uint32_t count = detail::u32_le(bytes.data() + 80);
  const std::uint64_t want = static_cast<std::uint64_t>(count) * 50u + 84u;
  if (static_cast<std::uint64_t>(bytes.size()) != want) {
    out.error = StlReadError::size_mismatch;
    return out;
  }
  std::unordered_map<std::array<std::uint32_t, 3>, std::uint32_t, detail::corner_hash> first;
  out.mesh.tris.reserve(count);
  const std::uint8_t* rec = bytes.data() + 84;
  for (std::uint32_t t = 0; t < count; ++t) {
    const std::uint8_t* q = rec + 12;  // past the normal, which is ignored
    std::array<std::uint32_t, 3> ix{};
    for (std::size_t k = 0; k < 3u; ++k) {
      const std::array<std::uint32_t, 3> key{detail::u32_le(q), detail::u32_le(q + 4),
                                             detail::u32_le(q + 8)};
      for (const std::uint32_t bits : key) {
        if (!std::isfinite(std::bit_cast<float>(bits))) {
          out.error = StlReadError::not_finite;
          out.triangle = t;
          out.mesh.points.clear();
          out.mesh.tris.clear();
          return out;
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
      q += 12;
    }
    out.mesh.tris.push_back(ix);
    rec += 50;
  }
  return out;
}

}  // namespace cad::io
