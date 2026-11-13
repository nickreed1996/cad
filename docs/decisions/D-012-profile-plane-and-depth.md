# D-012: Profile coordinates and depth of setup-based ops
Status: Accepted
Date: 2026-11-13

## Context
SPEC §0 writes a pocket's profile as `rect(center: (50, 30), size: (40, 12))` and its depth as
`depth 8`, under `setup top { access +Z }`, and the hand trace reads them as x = 50, y = 30 and "8 down
from the face-milled top at Z = 19". The SPEC does not say what the two profile coordinates are for
the other five access directions, nor where a depth is measured from when the body is not a plain
block. Phase 1 ops (face_mill T-123, pocket T-125, holes later) need one fixed answer, and it must be
easy to read in a part file without a picture.

## Decision
1. **Profile plane.** A setup with access along axis k (±X, ±Y or ±Z) has a profile plane spanned by
   the other two part axes, in x, y, z order: ±Z gives (u, v) = (x, y), ±Y gives (x, z), ±X gives
   (y, z). Profile coordinates are part coordinates on those axes: never mirrored, never rotated, and
   the same for + and - access. `center: (50, 30)` under `access -Z` is still x = 50, y = 30.
2. **Depth reference.** A depth is measured from the body's extreme along the access direction at the
   time the op runs: for +k the largest coordinate k of any live vertex, for -k the smallest. The cut
   level is that extreme minus the depth (+k) or plus it (-k).
3. **Tools overhang.** The removed volume reaches past the body on the accessed side by the body's
   largest extent (face_mill's slab also overhangs on every side), so phase 1 booleans see only the cut
   faces meet the body (generic position).

## Alternatives
- A right-handed frame per direction (u × v = access, e.g. (y, x) for -Z): every profile under a bottom
  setup would read mirrored against the part's own coordinates, and a person checking a drawing would
  have to flip it in their head.
- Cyclic axes ((y, z), (z, x), (x, y)): right-handed for + access, but (z, x) for a front setup reads
  backwards to most people.
- Depth from the setup's datum or from a named face: more general, and the SPEC's `datum` statement is
  a later feature; when it arrives, an explicit `from <face>` can override the default here.

## Consequences
- Simple to read and to check by hand; the SPEC §0 hand trace holds as written.
- Depth "from the top of the body" depends on earlier ops (a face mill lowers it): the semantic diff
  shows that as the floor moving, which is what a machinist expects.
- A pocket under a raised feature far from it measures from that feature's top. Ops that need a local
  reference will use an explicit `from` once datums exist.

## Enforcement
tests/unit/ops/face_mill_test.cpp and tests/unit/ops/pocket_test.cpp check the planes, corners and
floors in all six directions.
