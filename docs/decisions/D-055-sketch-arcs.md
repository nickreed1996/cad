# D-055: arcs in a sketch, `radius` and `tangent`

Date: 2026-11-28. Decided by the supervisor (Nick 2026-11-23: open design questions are the
supervisor's to decide and record). Follows D-050, D-052 and D-054. Design note:
docs/algorithms/sketch.md.

## Context
SPEC §4.2.2 names `tangent` among the constraints a sketch writes out, and D-050 left arcs, `tangent`
and `radius` for later. An arc needs a file form, a place in the element numbering (`e1`, `e2`, ...,
SPEC §4.2.1), unknowns for the solver, a rule for which of the two arcs between two points is meant,
and a way into the profile. The two new constraints need residuals of the kind D-054 asks for (smooth,
a length in mm, derivatives of order 1).

## Decision
1. File form: `arc <from> <to> <center>`, three point names written above it, all different
   (`same_point` otherwise, as for a line):

       point a(40, 0)
       point b(40, 30)
       point m(40, 15)
       arc a b m        # e2: from a to b, anticlockwise about m

   The arc runs ANTICLOCKWISE about the center from `from` to `to`, so the three points say which of the
   two arcs is meant; the other one is `arc b a m`. An arc is never a full circle (from and to differ).
2. Arcs and lines are the sketch's elements and share one numbering in file order: the k-th `line` or
   `arc` statement is `e<k>`. A statement that needs a line (`horizontal e2`, `vertical`, the line form
   of `distance`, `parallel`, `perpendicular`, `equal`, `angle`) refuses an arc as `not_a_line`.
3. Unknowns: the three points are ordinary points, so an arc adds no unknown of its own. Its center is a
   construction point: it is not on the outline.
4. Each arc adds one residual of its own, attributed to its `arc` statement: from and to are equally far
   from the center. It is D-054's `equal` between the segments center→from and center→to, with L the
   mean of the two DRAWN radii. Both drawn radii zero (from and to drawn on the center) is refused as
   `zero_lines`. So an arc has 5 degrees of freedom: the center (2), the radius and the two end angles.
5. `radius <arc> <length>`: the distance from the center to `from` is the length, which is D-050's
   `distance center from r` (the arc's own residual then carries `to` along). A line where the arc is
   needed is `not_an_arc`; the length is read and checked as for `distance` (`not_positive` for 0).
6. `tangent <element> <element>`: at least one of the two is an arc (`not_an_arc` at the second when
   neither is), and they share exactly one endpoint P (`not_touching` otherwise: no shared end, or both
   ends shared, which would leave the point ambiguous). The same element twice is `same_line`.
   - a line p→q and an arc with center c: the line is perpendicular to the radius at P, D-054's
     `perpendicular` between p→q and c→P, with L the mean of the line's drawn length and the drawn
     radius |P − c|;
   - two arcs with centers c1, c2: c1, P and c2 are on one line, D-054's `parallel` between c1→P and
     c2→P, with L the mean of the two drawn radii. Two arcs about the same center point are
     `same_center`: they are on one circle and the residual would be zero whatever the points do.
   Both readings hold for either way of touching (a line leaving the arc smoothly or turning back; two
   arcs touching from outside or inside): as for `angle`, the drawing picks the branch.
7. No new residual kind: the arc's own residual, `radius` and `tangent` are all rows of the existing
   kinds (`equal`, `distance`, `perpendicular`, `parallel`), so the solver, its derivatives and the
   degrees of freedom are unchanged.
8. The outline: the loop walk (sketch_loop) reads only each element's two ends, so an arc takes part
   like a line and its center is a point no element ends on. A loop of two points is no longer too few
   when one of its two elements is an arc (a D shape, or two arcs as a lens).
9. Until the profile ops can cut a ring of lines and arcs, a sketch whose loop holds an arc is refused
   where a profile is read (`sketch_arc`). The ring itself — the solved points and, per arc, its center,
   radius and angles from atan2, anticlockwise or clockwise as the walk passes it (D-020) — and a ring
   constructor with a crossing test for lines and arcs are later tasks.

## Alternatives
- `arc <center> <from> <to>`: the order of a line's points first keeps `e<k>`'s first two names its ends,
  as for a line, so `tangent` and the loop read p and q for both.
- An arc given by three points ON it, or by from/to and a bulge: the center is what `radius` and
  `tangent` are about and what a person dimensions; with it every arc constraint is an existing row.
- A radius as an unknown of its own: one more kind of unknown for the solver and the degrees of
  freedom list; the center-to-end distance is the radius already.
- Arcs numbered apart (`a1`, `a2`): SPEC §4.2.1 numbers the elements, and one numbering keeps the
  loop's edges traceable to `e<k>` as before.
- Choosing the short arc between from and to instead of the anticlockwise one: the short arc flips
  when the solve moves a point across the diameter; anticlockwise never changes meaning.

## Consequences
- The element record gains a flag and a center index; every reader of a line by name checks the flag.
- The SketchError numbers of the four new reading errors continue D-054's explicit list.
- A tangent between two arcs drawn far from touching may converge to the other branch (inside instead
  of outside); the drawing must be close to what is meant, as everywhere in the solver.

## Enforcement
The tests of the tasks that implement it (reader, constraints, loop, build), named in the design note.
