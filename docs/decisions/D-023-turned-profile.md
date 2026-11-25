# D-023: a revolve profile is a chain of cylinders and cones, with shoulders where they do not meet

Date: 2026-11-25. Decided by the supervisor (Nick 2026-11-23: open design questions are the
supervisor's to decide and record).

## Question
D-021's first revolve builds a stair: cylinders with a flat shoulder between each two. With cone
faces (D-022) a profile may have slanted edges. A taper between two shoulders is one case; a
chamfer on a shaft's end is another, and there the cone meets the cylinder at a shared circle with
NO shoulder. What solid does a profile with slanted edges make, and how are its faces named?

## Decision
1. The solid is a chain of SECTIONS along the axis, each with a start radius, an end radius and
   a length: equal radii make a cylinder wall, different ones a cone wall (a frustum, D-022).
   Where one section ends at the radius the next starts with, the two walls share a circle;
   where the radii differ there is a flat shoulder between them. `make_turned_solid`
   (`cad/ops/turned_solid.hpp`) builds it and reports what each face is.
2. Radii within the body tolerance are the same radius: no sliver shoulder and no sliver cone.
   A section starts where the one before ended, so the comparison does not drift.
3. Refused: a radius at or within tolerance of the axis (a point or an apex needs a vertex on the
   axis, a later case); two cylinders of one radius joined with no shoulder (one surface cut in
   two for no reason).
4. In the profile every edge is read by its direction: radial (r changes) is the start, the end
   or a shoulder; axial (z changes) is a cylinder; both change is a cone. z never goes back: an
   undercut is refused as before.
5. Names stay D-021's: a wall is `side[k]`, cylinder or cone alike, k counting sections from 1 at
   the start; `shoulder[k]` closes section k; `start`, `end`. A stair gets exactly the names it
   has now, so no existing file's names move.
6. `make_shaft_solid` stays as it is until the runner is switched; for a stair
   `make_turned_solid` builds the same body, and a test holds the two together.

## Alternatives
- A taper flag on a stair step: cannot say a chamfer, where two walls meet with no shoulder.
- Naming cone walls `taper[k]`: a wall's name would change when a radius is edited from equal to
  unequal, and names are what `was` records and merges hang on (SPEC §3).

## Consequences
The stair reader's alternation rule (even edges radial, odd axial) goes; the reader classifies
each edge. Face count is no longer 2 n + 1, so roles come from the builder's face list, not from
a count.

## Enforcement
`ops_turned_solid` (T-289): a stair equals `make_shaft_solid`'s body; cones, chamfers, shoulders
after cones, the tolerance rule, every error.
