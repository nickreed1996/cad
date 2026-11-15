// Identity level of the diff between two builds of a part: which named faces appeared,
// disappeared, moved or changed (SPEC §7.1, docs/algorithms/diff.md "Identity level").
//
// Faces are matched by their generative name, the identity that survives an edit (SPEC §3).
// The match of a name in a build is the lowest-index face with that name whose alive flag is
// true; a name with no match on one side is what disappeared or appeared. Split names are
// matched as plain names for now.
//
// A matched pair of planes is compared by its surface, not by its extent. The outward normal of
// a face is its plane normal negated when the face is reversed. If the two outward normals
// differ by more than tol the surface turned and the face changed. Otherwise the face is
// measured by d = dot(n_old, pn.origin - po.origin), the offset of the new plane along the old
// outward normal; more than tol of that is a move by n_old * d. A plane that slides within
// itself has d = 0 and is not a move: its surface is unchanged, only its extent is.
//
// A matched pair of cylinders compares the axis direction first. Above tol,
// length(cross(a_old, a_new)) means the axes are neither parallel nor antiparallel and the face
// changed; a radius difference above tol and differing reversed flags are also changes.
// Otherwise the shift v between the frame origins is reduced to the part across the axis,
// s = v - a * dot(v, a), and more than tol of that is a move by s.
//
// "changed" means the surface kind, the radius or the sense changed, or the surface turned;
// a shift of an otherwise unchanged surface is "moved". tol is the build tolerance, and a
// difference of tol or less is not a change (AGENTS.md rule 4). Two faces of any other kind on
// both sides are not compared yet and give no change.
//
// Changes come in old face index order, then new face index order, so the same two builds give
// the same list in every build (D-004). Cost: every name lookup scans the other build's faces,
// O(F_old · F_new); parts have tens of faces. Thread safe: it only reads its arguments.
#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

#include "cad/math/point3.hpp"
#include "cad/math/vec3.hpp"
#include "cad/topo/body.hpp"

namespace cad::diff {

// What happened to a named face between two builds.
enum class FaceChangeKind : std::uint8_t { disappeared, moved, changed, appeared };

// One change: its kind, the face name, and for moved the shift (zero for the other kinds).
struct FaceChange {
  FaceChangeKind kind = FaceChangeKind::changed;
  std::string name;
  math::Vec3 shift{0.0, 0.0, 0.0};
};

// Reports, by name, what happened to the faces of a part between two builds.
// old_names[f] is the name of old_body.faces[f] and new_names[f] that of new_body.faces[f]; both
// spans must hold as many names as their body has faces (a precondition). tol >= 0 is the length
// tolerance used by every comparison below. Faces with alive false are never matched or reported.
// Returns one entry per name that changed: a name matched only in the old build disappeared, one
// matched only in the new build appeared (reported once, at its own match), and a matched pair is
// reported only when its surface differs as described above. Entries come in old face index order,
// then new face index order. The shift of a moved entry is in model units; every other kind
// carries a zero shift. Thread safe: it only reads its arguments.
inline std::vector<FaceChange> identity_diff(const topo::Body& old_body,
                                             std::span<const std::string> old_names,
                                             const topo::Body& new_body,
                                             std::span<const std::string> new_names,
                                             double tol) {
  const math::Vec3 k_zero{0.0, 0.0, 0.0};
  std::vector<FaceChange> changes;

  // Index of the lowest-index alive face with this name, or body.faces.size() when there is none.
  const auto match_index_of_name = [](const topo::Body& body, std::span<const std::string> names,
                                      const std::string& name) -> std::size_t {
    for (std::size_t f = 0; f < body.faces.size(); ++f) {
      if (body.faces[f].alive && names[f] == name) {
        return f;
      }
    }
    return body.faces.size();
  };

  // Step 1: old faces in index order.
  for (std::size_t i = 0; i < old_body.faces.size(); ++i) {
    if (!old_body.faces[i].alive) {
      continue;
    }
    const std::string& name = old_names[i];
    const std::size_t j = match_index_of_name(new_body, new_names, name);
    if (j == new_body.faces.size()) {
      changes.push_back(FaceChange{FaceChangeKind::disappeared, name, k_zero});
      continue;
    }
    const topo::Face& of = old_body.faces[i];
    const topo::Face& nf = new_body.faces[j];
    if (of.surface.kind != nf.surface.kind) {
      changes.push_back(FaceChange{FaceChangeKind::changed, name, k_zero});
      continue;
    }
    if (of.surface.kind == topo::SurfaceKind::plane) {
      const geom::Plane& po = old_body.planes[of.surface.index];
      const geom::Plane& pn = new_body.planes[nf.surface.index];
      const math::Vec3 n_old = of.reversed ? po.normal * -1.0 : po.normal;
      const math::Vec3 n_new = nf.reversed ? pn.normal * -1.0 : pn.normal;
      if (length(n_new - n_old) > tol) {
        changes.push_back(FaceChange{FaceChangeKind::changed, name, k_zero});
      } else {
        const double d = dot(n_old, pn.origin - po.origin);
        if (std::fabs(d) > tol) {
          changes.push_back(FaceChange{FaceChangeKind::moved, name, n_old * d});
        }
      }
      continue;
    }
    if (of.surface.kind == topo::SurfaceKind::cylinder) {
      const geom::Cylinder& co = old_body.cylinders[of.surface.index];
      const geom::Cylinder& cn = new_body.cylinders[nf.surface.index];
      const math::Vec3 a = co.frame.normal;
      if (length(cross(a, cn.frame.normal)) > tol || std::fabs(cn.radius - co.radius) > tol ||
          of.reversed != nf.reversed) {
        changes.push_back(FaceChange{FaceChangeKind::changed, name, k_zero});
      } else {
        const math::Vec3 v = cn.frame.origin - co.frame.origin;
        const math::Vec3 s = v - a * dot(v, a);
        if (length(s) > tol) {
          changes.push_back(FaceChange{FaceChangeKind::moved, name, s});
        }
      }
    }
  }

  // Step 2: new names with no old match, reported once each.
  for (std::size_t j = 0; j < new_body.faces.size(); ++j) {
    if (!new_body.faces[j].alive) {
      continue;
    }
    const std::string& name = new_names[j];
    if (match_index_of_name(old_body, old_names, name) != old_body.faces.size()) {
      continue;
    }
    if (match_index_of_name(new_body, new_names, name) != j) {
      continue;
    }
    changes.push_back(FaceChange{FaceChangeKind::appeared, name, k_zero});
  }

  return changes;
}

}  // namespace cad::diff
