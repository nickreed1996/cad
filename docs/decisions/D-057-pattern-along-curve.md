# D-057: `pattern along_curve`, instances spaced along a sketch

Date: 2026-11-29. Decided by the supervisor (Nick 2026-11-23: open design questions are the
supervisor's to decide and record). Follows D-050 (sketches), D-055 (arcs), D-056 (the outline of a
sketch with arcs) and the pattern readers of SPEC §3.4 and §4.4 (grid, circular, points).

## Context
SPEC §4.4 lists four patterns: `grid`, `circular`, `along_curve` and an explicit list of points.
Three are done (read_grid, read_circular, read_points) and the hole op takes each. `along_curve` was
left because the file had no curves. Sketches now give lines and arcs with solved positions, so a
curve is a sketch.

## Decision
1. The statement: `pattern along_curve(sketch(<name>), count: <n>)`. Exactly two arguments: first,
   positional, the call `sketch(<Name>)` naming a sketch written above the op in the same block (as
   `profile sketch(<name>)` finds it, D-050); then `count:`, a whole plain number from 2 to
   kMaxPatternInstances.
2. The curve is the sketch's elements (lines and arcs) taken as one path: either one closed loop
   (sketch_loop, as a profile) or one open chain — exactly two points are each the end of one element
   and every other point used is the end of two. An open chain runs from the lower-numbered of its two
   end points (the order of the `point` statements); at each point the walk takes the lowest-numbered
   unused element touching it. A closed loop runs as sketch_loop walks it. Points no element ends on
   (arc centers, construction points) are ignored, as in sketch_loop. One element alone is an open
   chain: holes along one line, or along one arc.
3. The instances are spaced equally by length along the path (an arc's length is radius times its
   sweep). Open chain: instance k (k = 1 .. n) at length L (k - 1) / (n - 1) from the start, so the
   first instance is at the start and the last at the end. Closed loop: instance k at L (k - 1) / n
   from the loop's first point, in the walk's direction. The ends are taken as the stored points, not
   recomputed.
4. The places are in the sketch's coordinates, which are the op's profile axes (D-012), exactly as
   `pattern points(...)` gives its places: instance k is the k-th place, the hole op cuts them in that
   order, and `skip [k]` leaves one out (SPEC §3.4.1, §3.4.2).
5. Arc lengths and the points on arcs use atan2, cos and sin (D-004 accepts their last-place
   differences across C libraries, as in D-054 and D-056). Lengths are compared with the body
   tolerance: an element whose ends are within it is degenerate, and an arc whose ends are not at one
   radius from its center within it is refused.
6. Errors are PatternError values, appended: `not_sketch` (the first argument is not `sketch(<Name>)`),
   `unknown_sketch` (no sketch of that name above the op), `sketch_failed` (it does not solve),
   `not_a_path` (its elements are not one chain or one loop: none, a point on three, two pieces, or a
   loop of two lines), `bad_path` (an element is degenerate or an arc is bad). A wrong argument list is
   `bad_args`, a bad count `not_count`, as for the other patterns.

## Tasks
geom `path_points` (the places along edges of lines and arcs), model `sketch_path` (the open-or-closed
walk), the reader `read_along_curve` (model/pattern_along.hpp), the hole op taking it, the names of the
new PatternError values.

## Alternatives
- `spacing:` instead of `count:`: the last instance would not land on the end, and the other patterns
  are written with a count. A spacing form can be added later as another argument.
- A separate `curve` statement or inline curve syntax: new syntax for what a sketch already says.
- Starting an open chain at the first element as written: the first element may sit in the middle of
  the chain. The lower-numbered end point is the file's order and is always an end.
- Spacing by parameter (equal angle on an arc, equal fraction of each element): instances bunch up on
  short elements; equal length is what a row of holes along a curve means.

## Consequences
- Only the hole op takes patterns today, so `along_curve` is for holes first.
- A sketch used only as a curve is still solved with the build's numbers and warned about when
  under-constrained (D-052, D-053).
- The instances do not check their own spacing against the hole diameter: two holes that overlap are
  the hole op's and the checks' business, as for every pattern.

## Enforcement
Acceptance tests of each task; the formulas above are fixed in the task files (D-004).
