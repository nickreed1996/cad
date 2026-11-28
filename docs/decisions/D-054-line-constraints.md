# D-054: the line-to-line sketch constraints `parallel`, `perpendicular`, `equal` and `angle`

Date: 2026-11-28. Decided by the supervisor (Nick 2026-11-23: open design questions are the
supervisor's to decide and record). Follows D-050 and D-052. Design note: docs/algorithms/sketch.md.

## Context
D-050 left `parallel`, `perpendicular`, `angle` and `equal` for later. Each relates two lines, not two
points, so each needs a file form, a residual that the solver can use (smooth, a length in mm, with
derivatives of order 1 so the pivot tolerance of the degrees of freedom still applies), and a rule for
the direction of an angle.

## Decision
1. The file form names two lines, by their `e<n>` names, and nothing else:

       parallel e1 e3
       perpendicular e1 e2
       equal e1 e2
       angle e1 e2 30deg

   The same line twice is refused (`same_line`): the residual would be zero or meaningless whatever the
   points do. An angle is an angle (`30deg`, `0.5rad`; a plain number is refused as `not_angle`, as for
   `rotate` in an assembly) and must lie strictly between 0 and 180 degrees (`bad_angle`): 0 is
   `parallel`, and any other direction is one of those angles taken the other way round.
2. Line i runs from its first point to its second as written in `line p q`: d1 = q1 − p1, d2 = q2 − p2,
   each (dx, dy). The angle is measured counter-clockwise from line 1 to line 2, modulo 180 degrees: a
   line has no direction for this purpose, so `angle e1 e2 30deg` holds for d2 at +30 and at +210
   degrees from d1. The solver reaches the one nearer the drawing.
3. The residuals, with L a length fixed per constraint (point 4), c = cos θ and s = sin θ computed once
   when the statement is read:

       parallel        (dx1 * dy2 − dy1 * dx2) / L
       perpendicular   (dx1 * dx2 + dy1 * dy2) / L
       equal           (dx1 * dx1 + dy1 * dy1 − (dx2 * dx2 + dy2 * dy2)) / (2 * L)
       angle           ((c * dx1 − s * dy1) * dy2 − (s * dx1 + c * dy1) * dx2) / L

   Each is a polynomial in the coordinates divided by a constant, so it is smooth everywhere,
   including where a roughly drawn line has zero length. The angle residual is the parallel residual of
   d1 turned by θ and d2.
4. L is the mean of the two lines' DRAWN lengths, (|d1| + |d2|) / 2 from the drawn positions in mm,
   computed when the statement is read. Then each residual is a length: near the solution, parallel
   and angle are about the sideways miss at the end of a line of length L, perpendicular likewise, and
   equal is about |d1| − |d2|. The matrix of derivatives has entries of the form d/L, of order 1, like
   the direction cosines of `distance`, so kSketchPivotTol keeps its meaning. When both lines are
   drawn with zero length L is 0 and the statement is refused (`zero_lines`); one line drawn as a point
   is fine.
5. `perpendicular` is its own kind, not `angle 90deg`: cos(90deg) in floating point is 6e-17, not 0,
   and the separate kind keeps the residual exact.
6. Same point in both lines (two lines meeting at a corner) is normal: the derivative entries of that
   point add up. Two lines that are the same pair of points in either order are `same_line`.

## Alternatives
- A residual divided by the solved lengths (a pure sine): not a length, and singular when a line
  shrinks to a point during the solve.
- A fixed L such as 1 mm: the residual would be in mm² and the tolerance's meaning would depend on the
  size of the sketch. The drawn mean scales with the sketch and is reproducible: the drawing is in the
  file.
- `angle` with signed direction (modulo 360): would need a non-polynomial residual (atan2) or a second
  equation, and the author's drawing already picks the branch.
- Point pairs instead of lines (`parallel a b c d`): four names per statement, easy to misorder; lines
  are what a person sees.

## Consequences
- The constraint record gains two point indices for the second line and a third number (sin θ).
- The SketchError numbers of the new reading errors do not follow the old 10 + n rule, because 20 and
  21 are taken; they are listed explicitly (the task that adds them).
- Moving a drawn point changes L and so the residual's scale, never its zero set: the solved sketch is
  the same within the solve tolerance.

## Enforcement
tests/unit/sketch/line_constraints_test.cpp (the residuals and derivatives) and the tests of the
reader task that follows it.
