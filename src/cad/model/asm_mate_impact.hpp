// asm_mate_impact.hpp — which mates of an assembly a change to one used part breaks, and the line
// that reports one of them. SPEC §6.4 shows the line a part change produces in that part's diff:
//
//     breaks mate base↔lid in enclosure.asm
//
// `broken_mates` answers which mates (indexes into the caller's mate list, ascending, each at most
// once); `impact_line` writes the line for one mate (D-041). Nothing here reads a file or runs the
// geometric check, and nothing is wired into `cad diff` yet — a later task does that.
//
// `use` is the index of the used part that changed; `before` and `after` are that part built from
// its old and its new file. Mate i is broken when at least one of its two sides (a, then b) is
// broken. A side s is broken when ALL of:
//   1. s.instance < instances.size() (a side with an index past the end is skipped, never read);
//   2. instances[s.instance].use == use (the side is on an instance of the changed part);
//   3. named_face(before.body, before.names, s.face) has a value (the name worked before);
//   4. named_face(after.body, after.names, s.face) has no value (it does not now).
// A mate with both sides broken is listed once. No mates, or none broken: an empty vector.
//
// impact_line gives "breaks mate " + A + "↔" + B + " in " + asm_name, where A is
// instances[mate.a.instance].name and B is instances[mate.b.instance].name; a side whose index is
// not below instances.size() gives "?" instead of a name. asm_name is copied verbatim (the assembly
// file's path as the user will see it).
//
// Why "broken" means the name resolved before and does not now (rule 3): a mate that was already
// dangling is not this change's doing, and reporting it on every later diff would bury the new
// breakage. Why only the reference is judged, not the geometry: SPEC §6.4 speaks of a broken mate
// reference; whether a mate still holds after its faces moved is what `cad check FILE.asm` answers,
// and that needs every part. Why only instances of the changed part are looked at (rule 2): another
// part can have a face of the same name, and it did not change. Why the line names the two instances
// and not the faces: it is the SPEC's wording, short enough for a diff, and the assembly's own check
// gives the detail. Why named_face is the lookup: it is the one rule for what a name refers to,
// shared with check_mate, so the diff and the check cannot disagree.
//
// Cost: two named_face scans per side on the changed part, so O(mates × faces) for broken_mates.
// Both functions read their inputs only, so they are safe to call concurrently on shared read-only
// inputs; the parts and instances must outlive the call. No tolerance of its own: a name either
// resolves or it does not.
//
// Includes used: <cstddef>, <span>, <string>, <string_view>, <vector> for the signatures;
// cad/model/asm_instances.hpp (InstanceRecord), cad/model/asm_mate_check.hpp (named_face),
// cad/model/asm_mates.hpp (MateRecord, MateSide), cad/model/run_ops.hpp (PartState).
#pragma once

#include <cstddef>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/model/asm_instances.hpp"
#include "cad/model/asm_mate_check.hpp"
#include "cad/model/asm_mates.hpp"
#include "cad/model/run_ops.hpp"

namespace cad::model {

// The indexes into `mates`, ascending, each at most once, of the mates the change breaks, following
// the four rules in the file header. `use` is the index of the used part that changed; `before` and
// `after` that part built from its old and its new file. No precondition beyond the types: a side
// whose instance index is past the end of `instances` is skipped and never read, and empty `mates`
// or an empty `instances` give an empty vector.
inline std::vector<std::size_t> broken_mates(std::span<const MateRecord> mates,
                                             std::span<const InstanceRecord> instances,
                                             std::size_t use, const PartState& before,
                                             const PartState& after) {
  const auto side_broken = [&](const MateSide& s) {
    if (s.instance >= instances.size()) return false;
    if (instances[s.instance].use != use) return false;
    if (!named_face(before.body, before.names, s.face)) return false;
    return !named_face(after.body, after.names, s.face);
  };
  std::vector<std::size_t> broken;
  for (std::size_t i = 0; i < mates.size(); ++i) {
    if (side_broken(mates[i].a) || side_broken(mates[i].b)) broken.push_back(i);
  }
  return broken;
}

// The line reporting that one mate broke: "breaks mate base↔lid in enclosure.asm", with no '\n'
// (SPEC §6.4). The two instance names come from `instances`; an index past the end gives "?" and is
// never read. `asm_name` is copied verbatim into the line.
inline std::string impact_line(const MateRecord& mate, std::span<const InstanceRecord> instances,
                               std::string_view asm_name) {
  const auto side_name = [&](std::size_t idx) -> std::string_view {
    if (idx >= instances.size()) return "?";
    return instances[idx].name;
  };
  std::string line = "breaks mate ";
  line += side_name(mate.a.instance);
  line += "\xE2\x86\x94";
  line += side_name(mate.b.instance);
  line += " in ";
  line += asm_name;
  return line;
}

}  // namespace cad::model
