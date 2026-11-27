// asm_fastener_check.hpp — check_fastener(): one fastener checked against the part it goes into: the
// face the statement names must exist in that instance's part and be round (SPEC §6.5, D-035, D-045).
// The fastener record comes from collect_fasteners (asm_fasteners.hpp); the parts come in as the
// PlacedPart entries a mate check uses (asm_mate_check.hpp). A later task calls this from
// `cad check FILE.asm`.
//
// A screw going into a bore in the mounted part:
//
//     fastener "ISO 4762 M5x12" "screw_1" into base.mount[1].bore
//
// -> error none when instance 0's part has a live face named "mount[1].bore" on a cylinder or a cone;
// bad_instance when that instance is past `placed` or has no part; no_face when no live face of that
// part carries the name; not_round when the face is there but lies on neither a cylinder nor a cone.
//
// The rules, in this order:
// 1. f.instance >= placed.size(), or placed[f.instance].body is nullptr: bad_instance.
// 2. With p = placed[f.instance]: the scan covers i < min(p.names.size(), p.body->faces.size()) —
//    neither array is read past its end — and takes the LOWEST i with p.body->faces[i].alive and
//    p.names[i] == f.face (the whole name, exactly). None: no_face.
// 3. That face's surface.kind is cylinder or cone: none. Anything else: not_round.
// The placement (p.at) and the designation are not looked at.
//
// Why the check exists: a fastener reference that names a face the part no longer has is the same kind
// of breakage as a broken mate (SPEC §6.4), so it deserves the same check. Why round means cylinder or
// cone: a screw goes into a bore, and a countersunk screw may be said to go into its countersink. A
// flat face is a mistake — usually the floor or the top face was named. Why sizes are not compared
// (D-045): whether an M5 screw belongs in a 4.2 mm hole (tapped) or a 5.5 mm hole (clearance) depends
// on the hole's purpose, which the fastener statement does not say. Why the lookup is written out
// instead of calling named_face: the rule is named_face's (lowest live index with the name), but the
// surface kind of that same face is needed, and named_face answers with a handle only.
//
// Cost: O(faces of the one part). Reads its arguments only, so it is safe to call concurrently on
// shared read-only inputs; the bodies must outlive the call. No tolerance: nothing here compares
// doubles.
//
// Includes <cstdint>, <span> and <string_view>, cad/model/asm_fasteners.hpp (FastenerRecord),
// cad/model/asm_mate_check.hpp (PlacedPart) and cad/topo/body.hpp (Body, SurfaceKind).
#pragma once

#include <cstdint>
#include <span>
#include <string_view>

#include "cad/model/asm_fasteners.hpp"
#include "cad/model/asm_mate_check.hpp"
#include "cad/topo/body.hpp"

namespace cad::model {

// Why check_fastener did not report that the fastener's face is there and round.
enum class FastenerCheckError : std::uint8_t {
  none = 0,          // the face is there and round
  bad_instance = 1,  // the fastener's instance has no part
  no_face = 2,       // no live face of the part has that name
  not_round = 3,     // the face is there but is neither a cylinder nor a cone
};

// One fastener checked against the parts as they are placed: `f` from collect_fasteners, `placed` one
// entry per instance, in instance order. The instance is checked first (past `placed` or a null body:
// bad_instance), then the face is looked up in that instance's own part — the lowest index below
// min(p.names.size(), p.body->faces.size()) whose face is alive and whose name equals f.face exactly;
// none: no_face. The face found is none when it lies on a cylinder or a cone, not_round when it lies
// on anything else. The placement and the designation are not read. Cost: O(faces of the one part).
// Reads its arguments only; the bodies must outlive the call.
inline FastenerCheckError check_fastener(const FastenerRecord& f, std::span<const PlacedPart> placed) {
  if (f.instance >= placed.size() || placed[f.instance].body == nullptr) {
    return FastenerCheckError::bad_instance;
  }
  const PlacedPart& p = placed[f.instance];
  std::size_t count = p.names.size();
  if (p.body->faces.size() < count) {
    count = p.body->faces.size();
  }
  for (std::size_t i = 0; i < count; ++i) {
    if (p.body->faces[i].alive && std::string_view(p.names[i]) == f.face) {
      const cad::topo::SurfaceKind kind = p.body->faces[i].surface.kind;
      return (kind == cad::topo::SurfaceKind::cylinder || kind == cad::topo::SurfaceKind::cone)
                 ? FastenerCheckError::none
                 : FastenerCheckError::not_round;
    }
  }
  return FastenerCheckError::no_face;
}

// The human-readable reason for a FastenerCheckError: "" for none, "the instance has no part",
// "no such face", "not a round face"; "unknown" for any other value. The text does not own memory.
inline std::string_view fastener_reason(FastenerCheckError e) noexcept {
  switch (e) {
    case FastenerCheckError::none:
      return "";
    case FastenerCheckError::bad_instance:
      return "the instance has no part";
    case FastenerCheckError::no_face:
      return "no such face";
    case FastenerCheckError::not_round:
      return "not a round face";
  }
  return "unknown";
}

}  // namespace cad::model
