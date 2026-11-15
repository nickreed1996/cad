// part_mesh.hpp — the mesh of a built part: the mesh the volume is measured on and the mesh written to
// `cad build -o`'s file, plus the spelling of a meshing failure's reason. The code moved here from
// cad/cli/build_cmd.hpp so the C API (rank 8) can share it: see docs/algorithms/c_api.md. cad::cli keeps
// its names as using-declarations.
//
// Cost: part_mesh is mesh_body's cost. Thread safety: part_mesh reads the body only, so concurrent calls
// — on one const Body — are safe.
//
// Only <cstddef>, <string>, <string_view>, "cad/mesh/body_mesh.hpp", "cad/mesh/curved_mesh.hpp",
// "cad/mesh/edge_samples.hpp" and "cad/topo/body.hpp".
#pragma once

#include <cstddef>
#include <string>
#include <string_view>

#include "cad/mesh/body_mesh.hpp"
#include "cad/mesh/curved_mesh.hpp"
#include "cad/mesh/edge_samples.hpp"
#include "cad/topo/body.hpp"

namespace cad::mesh {

// The mesh of a built part: on success ok is true, mesh is the mesh and error is empty; on failure ok is
// false, mesh is empty (TriMesh{}) and error is the line naming the face that could not be meshed.
struct PartMesh {
  bool ok = false;
  TriMesh mesh;
  std::string error;
};

namespace detail {

// The spelling of e's enumerator exactly as declared in cad/mesh/curved_mesh.hpp ("none" for none,
// "unsupported_face", "bridge_failed", "ear_clip_failed"); "unknown" for a value past the last. The
// array is correct only while the enumerators stay 0, 1, 2, 3 in that order, so a new enumerator goes
// into this array in the same place. O(1), reads constexpr data only.
inline std::string_view mesh_error_name(CurvedMeshError e) noexcept {
  constexpr std::string_view k[] = {"none", "unsupported_face", "bridge_failed", "ear_clip_failed"};
  const std::size_t i = static_cast<std::size_t>(e);
  return i < std::size(k) ? k[i] : "unknown";
}

}  // namespace detail

// The part's mesh: m = mesh_body(body, kSegmentsPerTurn), the mesh the volume is measured on and the mesh
// written to the -o file.
// In: body, built and valid for mesh_body's precondition (cad/mesh/curved_mesh.hpp). Reads it only.
// Out: on success ok and mesh = std::move(m.mesh), error empty. On failure ok false, an empty mesh and
// error = "cannot mesh face " + std::to_string(m.face.index) + ": " + detail::mesh_error_name(m.error)
// (no newline) — the failing face's index in the body's face array and the reason. Cost: mesh_body's.
inline PartMesh part_mesh(const cad::topo::Body& body) {
  CurvedMesh m = mesh_body(body, kSegmentsPerTurn);
  if (m.error != CurvedMeshError::none) {
    return PartMesh{false,
                    TriMesh{},
                    "cannot mesh face " + std::to_string(m.face.index) + ": " +
                        std::string(detail::mesh_error_name(m.error))};
  }
  return PartMesh{true, std::move(m.mesh), std::string{}};
}

}  // namespace cad::mesh
