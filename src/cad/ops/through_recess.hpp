// through_recess.hpp — add_through_recess: a recess cut down to an exit face, whose floor is then
// merged into that face as a hole loop. D-065 point 4; the merge is the kfmrh of add_through_hole's
// step 7 (T-096).
//
// What it makes. add_recess (src/cad/ops/recess.hpp) cuts a ring profile into one planar face and
// leaves a floor at the bottom of the cut. When the depth carries the ring exactly to another face of
// the same shell, that floor is the bottom of a through cut: kfmrh kills the floor face and moves its
// one loop to the exit face, where it becomes a hole loop. The cut now goes through — the walls add_recess
// made are open at both ends — and the shell's genus rises by one. No edge or vertex changes: the
// floor's ring lies in the exit's plane when depth is the distance to it, and it already runs the way a
// hole loop of the exit face must (D-065 point 4).
//
// Counts. Live entities, relative to the state on entry, with m = ring.edges.size(): add_recess gives
// ΔV +2m, ΔE +3m, ΔF +m+1, ΔL +m+2 (src/cad/ops/recess_topology.hpp); kfmrh then gives ΔF −1 and ΔG +1
// and changes no other count, so the whole call is ΔV +2m, ΔE +3m, ΔF +m, ΔL +m+2 with the genus up by
// one. The floor face is dead afterwards; its loop is the exit face's last loop (kfmrh appends a hole
// loop, after the loops already there).
//
// The steps, in this order; every failure leaves b unchanged:
//   1. bad_exit unless exit is in range and alive.
//   2. same_face if exit == face.
//   3. other_shell if face is in range and alive and its shell differs from exit's.
//   4. rb = add_recess(b, face, ring, depth); on an error return recess with recess = rb.error.
//   5. k = kfmrh(b, exit, rb.topo.floor).
//   6. topo = rb.topo and exit_loop = k->loop.
// Steps 1 to 3 come before step 4 so a refused call changes nothing: after add_recess succeeds the
// floor is a live face of face's shell — the shell step 3 compared — with exactly one loop, so kfmrh's
// preconditions hold and its result is used directly.
//
// What it does not check. The placement of the ring (check_through_recess, T-430) and that depth is the
// distance that reaches exit's plane (find_exit_face, T-431) are the caller's; this function only
// builds. add_recess keeps its own checks, listed in src/cad/ops/recess.hpp.
//
// Cost: add_recess's, plus kfmrh's two list walks (the shell's face list up to the floor, the exit
// face's loop list to its end). Thread safety: writes b and nothing else; no global state. Not
// noexcept: the body's vectors may allocate (add_recess appends).
#pragma once

#include <cstdint>
#include <optional>

#include "cad/geom/ring2.hpp"
#include "cad/ops/recess.hpp"
#include "cad/ops/recess_topology.hpp"
#include "cad/topo/body.hpp"
#include "cad/topo/euler.hpp"

namespace cad::ops {

// Why add_through_recess failed. none on success. On failure the body is unchanged.
enum class ThroughError : std::uint8_t {
  none,
  bad_exit,    // exit not in range or not alive
  same_face,   // exit == face
  other_shell, // face is a live face of another shell than exit
  recess,      // add_recess refused (recess = its error)
};

// The result. On success error == none, topo holds add_recess's entities (topo.floor is dead — kfmrh
// killed it) and exit_loop is that floor's loop, now exit's last loop. On failure topo and exit_loop
// are default.
struct ThroughBuild {
  ThroughError error = ThroughError::none;
  RecessError recess = RecessError::none;  // add_recess's error when error == recess
  RecessTopology topo;                     // add_recess's entities (topo.floor is dead) on success
  cad::topo::LoopId exit_loop;             // the floor's loop, now exit's last loop, on success
};

// Cut ring (in face's plane coordinates u, v; anticlockwise) depth deep into face and merge the floor
// into exit as a hole loop. `face` and `exit` are faces of one shell of b, face planar and not
// reversed, `ring` and `depth` as in src/cad/ops/recess.hpp, whose failure cases apply to them too.
// The checks of the header comment decide `error`; only error == recess carries add_recess's own error
// in `recess`. Count change on success: ΔV +2m, ΔE +3m, ΔF +m, ΔL +m+2, genus +1.
inline ThroughBuild add_through_recess(cad::topo::Body& b, cad::topo::FaceId face,
                                       const cad::geom::Ring& ring, cad::topo::FaceId exit,
                                       double depth) {
  namespace t = cad::topo;
  ThroughBuild out;

  // 1 to 3, before anything is appended, so a refused call cannot leave the body changed.
  if (!t::in_range(b, exit) || !t::at(b, exit).alive) {
    out.error = ThroughError::bad_exit;
    return out;
  }
  if (exit == face) {
    out.error = ThroughError::same_face;
    return out;
  }
  if (t::in_range(b, face) && t::at(b, face).alive && t::at(b, face).shell != t::at(b, exit).shell) {
    out.error = ThroughError::other_shell;
    return out;
  }

  // 4. The recess: the face's hole loop, the walls and the floor, with their geometry.
  const RecessBuild rb = add_recess(b, face, ring, depth);
  if (rb.error != RecessError::none) {
    out.error = ThroughError::recess;
    out.recess = rb.error;
    return out;
  }

  // 5 and 6. The floor becomes part of exit, which raises the genus. Its one loop is a loop of the
  // floor — a live face of exit's shell by step 3 — so kfmrh cannot refuse here.
  const std::optional<t::KfmrhResult> k = t::kfmrh(b, exit, rb.topo.floor);
  out.topo = rb.topo;
  out.exit_loop = k->loop;
  return out;
}

}  // namespace cad::ops
