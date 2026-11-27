// asm_mate_check.hpp — check one mate against the parts as they are placed: find the two faces the
// mate names and run the test its kind asks for (SPEC §6.2, D-034). The mate record comes from
// collect_mates (asm_mates.hpp); the geometric tests are faces_concentric and faces_coincident
// (cad/ops/). A mate is CHECKED against the written positions — nothing here moves anything
// (D-034 point 5).
//
// A block with a hole and a pin placed at that hole:
//
//     mate concentric(base.m.bore, pin.pin.side[1])
//
// holds when the pin sits at the hole: error = none, face.error = none, face.gap = 0. Move the pin
// 0.3 mm off and the same call gives error = fails, face.error = apart, face.gap = 0.3 (mm).
//
// The order of the checks is fixed. Side a is checked completely, then side b: for a side, its
// instance first (index in range, body present), then its face name in that same side's part. So a
// missing face on side a is reported before a missing instance on side b. Only when both faces were
// found does the face test run, and `tol` is not looked at before that — it is handed straight to the
// face test, which refuses a tolerance that is not finite and > 0 with bad_tol; that arrives as
// error = fails with face.error = bad_tol. One fixed order, one error (D-004).
//
// The errors: none = the mate holds. bad_instance = a side's instance index is past `placed`, or that
// instance has no part. no_face = a side's face name is not a live face of its own part. fails = both
// faces were found and the face test did not answer none; face.error says why — `apart` carries the
// gap in mm, `wrong_surface` says the face is not the kind the mate needs, `same_way` that two plane
// faces look the same way.
//
// Why a check and not a solve: a mate is a statement about positions the file already gives, so
// reporting whether it is true and by how much it is off lets a reviewer see "0.3 mm apart" instead
// of a solver's silent move (D-034). Why the parts come in by pointer and span: loading files is the
// command's job (cli/asm_parts.hpp, D-036), and this stays a pure function of its arguments. Why
// no_face is its own error rather than part of fails: it is the downstream impact SPEC §6.4 asks for
// — a part change that renames or removes a face breaks the mate's reference. Why a dead face is
// never matched: a name whose face a later op removed no longer names anything.
//
// Cost: O(faces of the two parts) for the two lookups, plus the face test. Reads its arguments only,
// so it is safe to call concurrently on shared read-only inputs; the bodies must outlive the call.
// No tolerance of its own: `tol` belongs to the face test.
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>

#include "cad/math/transform.hpp"
#include "cad/model/asm_mates.hpp"
#include "cad/ops/coincident_faces.hpp"
#include "cad/ops/concentric_faces.hpp"
#include "cad/topo/body.hpp"

namespace cad::model {

// One instance as a mate sees it: its part's body and face names, and where it is placed.
struct PlacedPart {
  const cad::topo::Body* body = nullptr;  // not owned; nullptr = the instance has no part
  std::span<const std::string> names;     // names[f] is the name of face f (PartState::names)
  cad::math::Transform at{};              // the instance's placement (instance_transform)
};

// Why a check_mate did not report that a mate holds. One error is set, the first found in the order
// written in the file header.
enum class MateCheckError : std::uint8_t {
  none = 0,          // the mate holds
  bad_instance = 1,  // a side's instance index is past `placed`, or its body is nullptr
  no_face = 2,       // a side's face name is not a live face of its part
  fails = 3,         // both faces were found and the face test did not answer `none`
};

// The answer of check_mate.
struct MateCheck {
  MateCheckError error = MateCheckError::none;
  std::uint8_t side = 0;       // 1 = side a, 2 = side b for bad_instance and no_face; else 0
  cad::ops::FaceMate face{};   // the face test's answer for none and fails; default otherwise
};

// The face a name names: the LOWEST index i with body.faces[i].alive and names[i] == name, compared
// exactly as a whole string. The scan covers i < min(names.size(), body.faces.size()), so neither
// array is read past its end. Returns the handle of that face, or std::nullopt if no live face of the
// part carries the name. This is the rule `cad explain` uses (cli/explain_cmd.hpp find_face); it is
// written again here because model may not include cli. Reads only.
inline std::optional<cad::topo::FaceId> named_face(const cad::topo::Body& body,
                                                   std::span<const std::string> names,
                                                   std::string_view name) {
  std::size_t count = names.size();
  if (body.faces.size() < count) {
    count = body.faces.size();
  }
  for (std::size_t i = 0; i < count; ++i) {
    if (body.faces[i].alive && std::string_view(names[i]) == name) {
      return cad::topo::make_handle<cad::topo::FaceTag>(static_cast<std::uint32_t>(i));
    }
  }
  return std::nullopt;
}

// One mate checked against the parts as they are placed. Inputs: `mate` (from collect_mates),
// `placed` — one entry per instance, in instance order — and `tol`, the distance in mm the face test
// works with; it is passed through untouched and the face test refuses a tolerance that is not finite
// and > 0 with bad_tol.
//
// Side a is resolved completely, then side b: a side whose instance index is past `placed` or whose
// body is nullptr gives error = bad_instance with side = 1 (a) or 2 (b); a side whose face name is not
// a live face of its own part gives error = no_face with side = 1 or 2. Both are returned immediately,
// so a missing face on side a is reported before a missing instance on side b. Otherwise the face test
// the kind asks for runs on the two faces with their parts' placements: concentric for
// MateKind::concentric, coincident otherwise. error is none when the test answers none and fails
// otherwise, with the test's whole answer kept in `face` either way and side left 0.
//
// Cost: O(faces of the two parts) for the two lookups, plus the face test. Reads its arguments only;
// the bodies must outlive the call.
inline MateCheck check_mate(const MateRecord& mate, std::span<const PlacedPart> placed, double tol) {
  MateCheck out;
  const PlacedPart* part[2] = {nullptr, nullptr};
  std::optional<cad::topo::FaceId> found[2];
  const MateSide* side[2] = {&mate.a, &mate.b};
  for (int k = 0; k < 2; ++k) {
    const std::size_t inst = side[k]->instance;
    if (inst >= placed.size() || placed[inst].body == nullptr) {
      out.error = MateCheckError::bad_instance;
      out.side = static_cast<std::uint8_t>(k + 1);
      return out;
    }
    const PlacedPart& p = placed[inst];
    const std::optional<cad::topo::FaceId> fid = named_face(*p.body, p.names, side[k]->face);
    if (!fid.has_value()) {
      out.error = MateCheckError::no_face;
      out.side = static_cast<std::uint8_t>(k + 1);
      return out;
    }
    part[k] = &p;
    found[k] = fid;
  }
  out.face = (mate.kind == MateKind::concentric)
                 ? cad::ops::faces_concentric(*part[0]->body, *found[0], part[0]->at, *part[1]->body,
                                              *found[1], part[1]->at, tol)
                 : cad::ops::faces_coincident(*part[0]->body, *found[0], part[0]->at, *part[1]->body,
                                              *found[1], part[1]->at, tol);
  out.error = (out.face.error == cad::ops::FaceMateError::none) ? MateCheckError::none
                                                                : MateCheckError::fails;
  return out;
}

}  // namespace cad::model
