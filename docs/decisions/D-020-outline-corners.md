# D-020: on an outline, `corner_radius` rounds every corner — clockwise arcs in a ring

Date: 2026-11-24. Decided by the supervisor (Nick 2026-11-23: open design questions are the
supervisor's to decide and record).

## Question
`corner_radius` on a polygon rounds its convex corners and leaves the reflex ones sharp (T-235).
That was made for pockets: a convex corner of a pocket's profile is an inside corner of the
pocket, which a cutter cannot leave sharp; a reflex one is an outside corner of standing
material. `op extrude` and `op contour` reuse it, but there the profile is the OUTSIDE of the
material, and the roles swap: the reflex corners are the inside ones. Checked 2026-11-24: an
L-shaped contour with `corner_radius 2` fails `cad check` at the L's inside corner
(`corner_radius 0 < 1.5`), and nothing the file can say fixes it.

## Decision
1. On an outline — the profile of `op extrude` and `op contour` — `corner_radius` on a polygon
   rounds EVERY corner, convex and reflex, with the one radius. On a pocket nothing changes.
   (A rect has only convex corners; slot and circle take no corner_radius.)
2. A ring may hold clockwise arcs. Representation: an arc edge with `t1 < t0` runs clockwise from
   angle t0 down to t1 (t0 still folded into [0, 2 pi); t1 may be below 0). No new field: the
   sweep `t1 - t0` is already signed in `ring_area`'s formula, which gives the right area
   unchanged. Only `filleted_polygon_ring` makes such arcs, and only the outline path reads its
   rings; the recess code keeps taking rings without them.
3. The prism side over a clockwise arc is a REVERSED cylinder face (the material is outside the
   cylinder), and the circle edges under and over it take a flipped frame so that each edge's
   parameter still increases along the edge.
4. Roles: every point of the polygon gets `corner[p]` (numbered by the file's points, as now for
   the convex ones); the sides stay `side[e]` / `wall[e]`.

## Why every corner, not only the reflex ones
One statement, one meaning the reader can guess: "the corners are rounded". Rounding only the
corners a cutter needs would make an outline's `corner_radius` the mirror image of a pocket's,
which is correct for milling but surprising in a part with no process. A part that wants sharp
outside corners and round inside ones is a later refinement (a second statement), not a reason
to make the common one subtle.

## Why not a flag on the edge
`bool cw` and a negative sweep say the same thing, and code that ignores either builds the wrong
solid either way. The signed sweep needs no change to the struct, to the four ring constructors
or to their tests.

## What changes for existing files
`op extrude` with a polygon that has reflex corners AND a `corner_radius` builds a different
solid (its inside corners are now round) and has more faces (`corner[p]` for the reflex points).
No file in the repository does this outside tests.

## Tasks
- T-278: `filleted_polygon_ring` — the ring with every corner rounded.
- then: `make_ring_prism` over clockwise arcs; `extrude_rounded_polygon` on the new ring with
  its roles; the checks on an outline's inside corners (they already read reversed cylinders).
