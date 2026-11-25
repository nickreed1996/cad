# D-025: `type counterbored` is a drilled hole with a wider, flat-bottomed step at its mouth

Date: 2026-11-25. Decided by the supervisor (Nick 2026-11-23: open design questions are the
supervisor's to decide and record).

## Question
SPEC §4.1 lists counterbored holes among the hole kinds. How is one written, what does it cut,
what are its faces called, and which checks apply?

## Decision
1. Syntax: two more plain statements in the hole op, like `diameter` and `depth`:

       op hole "mount[1..4]" {
         setup top
         type counterbored
         diameter 5.5
         depth 20
         counterbore_diameter 10
         counterbore_depth 5
         pattern grid(...)
       }

   `diameter` is the drilled hole's and `depth` its depth, both as for `type drilled`. `depth` and
   `counterbore_depth` are both measured from the face the hole opens in (D-012), as on a drawing:
   the hole is 20 deep in all, and its first 5 are 10 wide.
2. Refused: either counterbore statement missing or bad (`counterbore`); a counterbore not wider
   than the hole (`counterbore_small`); either statement on a hole of another kind
   (`extra_counterbore`) — silently ignoring it would hide a mistake.
3. Geometry: the counterbore is cut first, as a round recess; the hole is then a round recess in
   the counterbore's floor (T-298), `depth - counterbore_depth` deep. So the hole must be deeper
   than its counterbore.
4. Names: the hole keeps `bore` and `floor`; the step adds `counterbore` (its wall) and `seat`
   (the ring the screw head sits on).
5. Checks: `drill_depth_ratio` and `drill_size` apply to `diameter` and `depth` as for a drilled
   hole — it is one. Later, not now: the counterbore's own checks (a standard counterbore size
   for the screw, the cutter's reach).

## Alternatives
- One statement with named arguments (`counterbore(diameter: 10, depth: 5)`): no other op
  statement takes a call, and two plain lengths read with `op_length` need no new reader.
- Two ops (a wide hole, then a narrow one at the same place): possible once T-298 is in, but the
  two are one feature on a drawing and in a pattern, and one name should rename and diff as one.
- `depth` measured from the seat: a drawing dimensions the through or blind depth from the face.

## Consequences
The placement check judges the inner hole by its bounding square, so the hole's radius must be
under about 0.7 of the counterbore's; standard cap-screw counterbores (M3 to M12) are inside
that. Countersunk holes need a cone recess and stay open.

## Enforcement
`model_hole_counterbored` (T-299), and the tasks that follow it (statement table, runner, names).
