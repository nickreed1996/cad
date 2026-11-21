// export_dxf.hpp — the DXF bytes `cad export --face NAME` writes, for one named face of a built part
// (docs/algorithms/dxf.md, "cad export"). The file format lives in cad/io/dxf.hpp and the rules for
// which face has a profile and how it is drawn in cad/io/dxf_face.hpp; this file only chooses the face
// and says why it cannot be exported.
//
// Why a face is chosen by name: identity comes before geometry (SPEC §3), so the export keeps meaning
// the same face across edits instead of tracking whichever face happens to be first. The name is found
// as `cad explain` finds it, with find_face: the lowest live face carrying it.
//
// Why the comment names the face, the part and the level: an R12 DXF layer name cannot hold a face
// name, and the 2D coordinates drop the coordinate along the plane's normal, so the comment is the only
// place that records which face and which level the profile came from.
//
// Refusals, one line each: "no face named '<name>'", "face <name> is not a plane perpendicular to
// X, Y or Z", "face <name> has an edge that is not a line or circle".
//
// Determinism (D-004): the same body, names and arguments give the same bytes, since every step is a
// pure function of them and the name lookup takes the lowest live match.
//
// Cost: linear in the faces (the name scan) plus the face's coedges and entities. Reads its arguments
// only; pure, so safe to call from several threads.
#pragma once

#include <cstddef>
#include <span>
#include <string>
#include <string_view>

#include "cad/cli/explain_cmd.hpp"
#include "cad/io/dxf.hpp"
#include "cad/io/dxf_face.hpp"
#include "cad/topo/body.hpp"

namespace cad::cli {

// The DXF file of one face, or why there is none: ok with the file's text, or !ok with error (one
// line, no newline) and text empty.
struct DxfExport {
  bool ok = false;
  std::string error;
  std::string text;
};

// The DXF file of face face_name, as `cad export --face NAME` would write it.
// In: body and names, a built part (names[f] the name of face f); face_name, the name asked for,
// compared exactly; part, the part's name, used only in the file's comment.
// Out: ok with text set, or !ok with error set and text empty. The first failure ends the call:
// no live face carries face_name; the face is not a plane perpendicular to X, Y or Z; one of its edges
// is neither a line nor a circle. The names are inserted as given. Reads its arguments only; pure.
inline DxfExport dxf_export(const cad::topo::Body& body, std::span<const std::string> names,
                            std::string_view face_name, std::string_view part) {
  DxfExport out;
  const std::size_t face = find_face(body, names, face_name);
  if (face >= names.size()) {
    out.error = "no face named '" + std::string(face_name) + "'";
    return out;
  }
  const cad::io::DxfFace profile = cad::io::dxf_face(body, face);
  if (profile.error == cad::io::DxfFaceError::surface) {
    out.error = "face " + std::string(face_name) + " is not a plane perpendicular to X, Y or Z";
    return out;
  }
  if (profile.error == cad::io::DxfFaceError::curve) {
    out.error = "face " + std::string(face_name) + " has an edge that is not a line or circle";
    return out;
  }
  const char axis_letter = profile.axis == 0 ? 'x' : (profile.axis == 1 ? 'y' : 'z');
  const std::string comment = "cad export: face " + std::string(face_name) + " of " +
                              std::string(part) + ", " + axis_letter + " = " +
                              cad::io::dxf_real(profile.level);
  out.text = cad::io::dxf_text(profile.entities, comment);
  out.ok = true;
  return out;
}

}  // namespace cad::cli
