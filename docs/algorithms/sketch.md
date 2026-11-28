# Sketches: points, lines, written constraints and a deterministic solver

Design note for `cad/sketch` (M7, SPEC §4.2). Decision: docs/decisions/D-050-sketch.md. Status: the
first tasks are written (T-368 onward, see the end of this note); nothing is merged yet.

## Why this exists
Inline profiles (`rect`, `circle`, `slot`, `polygon`) cover shapes whose coordinates the author knows.
A sketch is for a shape the author knows by its relations: this side is 40 long, that one is square to
it, this corner sits where it was drawn. SPEC §4.2 asks for sketches as named ops whose constraints are
written out, a deterministic solver, and a warning that lists the degrees of freedom of an
under-constrained sketch. The solved positions are build output, never written back into the file.

## The file form (D-050)

    op sketch "outline" {
      point a(0, 0)
      point b(38, 1)          # drawn roughly; the constraints say exactly
      point c(41, 29)
      point d(0, 30)
      line a b                 # e1
      line b c                 # e2
      line c d                 # e3
      line d a                 # e4
      fix a
      horizontal e1
      vertical e2
      horizontal e3
      distance a b 40
      distance b c 30
    }
    op pocket "window" { setup top; profile sketch(outline); depth 5 }

- `point <name>(<u>, <v>)`: a named point and where it was drawn, in the file's length unit. The drawn
  position is the solver's starting point and nothing more.
  It is written without a space, `a(0, 0)`: the grammar reads a name followed by `(` as a call, so that
  is what the point statement's one argument is, and `cad fmt` prints it that way (D-051).
  A point may not be named like a line (`e` followed by digits only).
- `line <p> <q>`: a segment between two points. Lines are named `e1`, `e2`, ... in file order
  (SPEC §4.2.1); a constraint may name a line where it needs two points.
- Constraints, one statement each:
  `fix <p>` (stays where drawn), `coincident <p> <q>`, `horizontal <p> <q>` or `horizontal <line>`,
  `vertical` likewise, `distance <p> <q> <length>` or `distance <line> <length>`.
  Between two lines (D-054): `parallel <line> <line>`, `perpendicular <line> <line>`,
  `equal <line> <line>` (same length), `angle <line> <line> <angle>` (counter-clockwise from the first
  to the second, strictly between 0 and 180 degrees, modulo 180).
- `arc <from> <to> <center>` (D-055): an arc anticlockwise about the center from its first point to its
  second (`arc b a m` is the other arc). Lines and arcs are the sketch's elements and share the
  numbering: the k-th `line` or `arc` statement is `e<k>`. A statement that needs a line refuses an arc
  (`not_a_line`). The center is a construction point, not on the outline.
- `radius <arc> <length>` and `tangent <element> <element>` (D-055; at least one an arc, sharing exactly
  one end).
- A sketch has no plane and makes no geometry. It is 2D, in the profile coordinates of whichever op
  uses it (`profile sketch(<name>)`), exactly like an inline `polygon`.
- The profile of a sketch is its lines taken as one closed loop: every point used by exactly two lines.
  Anything else is refused by name when the profile is asked for.

## Unknowns and residuals
The unknowns are the point coordinates, x = (u0, v0, u1, v1, ...), n = 2 × points, in the order the
points are written. Each constraint contributes one or two residuals, in the order the constraints are
written; a solved sketch has every residual at 0.

| constraint | residuals | non-zero partial derivatives |
|---|---|---|
| fixed p at (a, b) | u_p − a; v_p − b | 1; 1 |
| coincident p q | u_q − u_p; v_q − v_p | −1, +1; −1, +1 |
| horizontal p q | v_q − v_p | −1, +1 |
| vertical p q | u_q − u_p | −1, +1 |
| distance p q d | (dx² + dy² − d²) / (2d), dx = u_q − u_p, dy = v_q − v_p | −dx/d, −dy/d, +dx/d, +dy/d |
| parallel L1 L2 | (dx1·dy2 − dy1·dx2) / L | see D-054; entries of the form d/L |
| perpendicular L1 L2 | (dx1·dx2 + dy1·dy2) / L | |
| equal L1 L2 | (dx1² + dy1² − dx2² − dy2²) / (2L) | |
| angle L1 L2 θ | ((c·dx1 − s·dy1)·dy2 − (s·dx1 + c·dy1)·dx2) / L, c = cos θ, s = sin θ | |

| arc A from p to q about c (implied) | `equal` between c→p and c→q, L = mean drawn radius | as `equal` |
| radius A r | `distance` c p r | as `distance` |
| tangent line p→q, arc about c at P | `perpendicular` between p→q and c→P | as `perpendicular` |
| tangent arcs about c1, c2 at P | `parallel` between c1→P and c2→P | as `parallel` |

For the line kinds, (dx_i, dy_i) runs from line i's first point to its second, and L is the mean of
the two lines' drawn lengths, fixed when the statement is read, so the residual is a length (D-054).

Why the distance residual is not `sqrt(dx² + dy²) − d`: the square root has no derivative when the two
points coincide, which is exactly where a roughly drawn sketch may start. The form above is smooth
everywhere, has the unit of a length, and near the solution equals the plain distance error to first
order (its derivative along the segment is length/d, which is 1 at the solution). d must be > 0; a zero
distance is `coincident`.

Every residual is a length in millimetres, so one length tolerance judges them all (AGENTS.md rule 4).

## The solver: damped Gauss-Newton with a fixed schedule
Find x with r(x) = 0, starting at the drawn positions x0. With J the m × n matrix of partial derivatives:

    repeat at most max_iterations times:
      evaluate r and J at x
      if max |r_i| <= tol: solved
      solve (JᵀJ + λ I) dx = −Jᵀ r        (n × n, cad::math::solve_linear)
      x_try = x + dx; evaluate r_try
      if sum(r_try²) < sum(r²):  x = x_try;  λ = max(λ / 10, λ_min)
      else:                      λ = λ × 10;  (x unchanged)
    not solved: report the largest remaining residual and the constraint it belongs to

- λ starts at λ_0 = 1e-3; λ_min = 1e-12. Both are pure numbers that scale the damping, not tolerances
  on the model; they are named constants of the solver, stated here and in the header.
- Why damped and not plain Newton: an under-constrained sketch has a singular JᵀJ. The λ I term makes
  the system solvable and makes the step the smallest one that reduces the residuals, so points that no
  constraint mentions stay exactly where they were drawn and the others move as little as needed. That
  is the behaviour a person expects from "roughly drawn, then constrained".
- Why this is deterministic (SPEC §4.2.3, D-004): the unknowns and residuals have a fixed order (file
  order); JᵀJ and Jᵀr are accumulated by fixed loops (row by row, then column by column); solve_linear
  fixes its pivot rule and arithmetic; the λ schedule has no data-dependent branch other than the
  comparison above; there is no threading. The same file gives the same bits on every build.
- A known limit: two points drawn at exactly the same place and joined by a `distance` do not move —
  the derivative of the distance residual is zero there, so nothing says in which direction to part
  them. The solve ends as not converged and names that constraint; drawing the points apart fixes it.
- Checked with a prototype (2026-11-27): the rectangle above, drawn up to 20 mm off, solves to
  (0,0) (40,0) (40,30) (0,30) in 4 to 6 iterations; a lone `distance a b 40` on points drawn 38 apart
  moves each end by 1 along the line between them and leaves the direction as drawn.
- Over-constrained and contradictory sketches do not converge: the loop ends at max_iterations with the
  largest residual named. Redundant but consistent constraints (two that say the same thing) converge.

## Degrees of freedom
After solving, the rank of J at the solution says how constrained the sketch is: dof = n − rank(J).
The rank is found by Gaussian elimination on a copy of J with full pivoting restricted to a fixed
order: for each column in order (u0, v0, u1, ...), pick the remaining row with the largest magnitude in
that column; if it exceeds a pivot tolerance the column is a pivot column, else it is a FREE column.
The free columns are reported by name — `c.u`, `c.v` — which is SPEC §4.2.3's "list its degrees of
freedom" in a form a person can act on (constrain that coordinate). The entries of J are pure numbers
of order 1 (see the table), so the pivot tolerance is a pure number; it is the caller's.

The list depends on the column order, as any such list must: with points a, b joined only by a
distance, either point's motion along the line could be called free. File order makes the choice
reproducible, and adding a constraint on a listed coordinate always removes a degree of freedom.

## What is refused, by name
Reading: an unknown point or line name, a name used twice, a point named like a line, a statement of the wrong form, a distance
that is not positive. Solving: `not_converged` (with the constraint and its residual). Using as a
profile: `open` (a point used by one line), `branching` (by more than two), `empty`, and whatever the
polygon profile itself refuses (a self-crossing outline, too few sides).

## Tasks, in order
1. T-368: residuals and their matrix of derivatives for the five constraint kinds (`sketch/constraints.hpp`).
2. T-369: the damped solver over them (`sketch/solve.hpp`).
3. T-370: degrees of freedom, the free columns (`sketch/dof.hpp`).
4. The statement readers (`model`): T-371 the points and lines of an `op sketch` block
   (`model/sketch_points.hpp`; a point must be written above the line that uses it), T-372 the constraints
   (`model/sketch_constraints.hpp`; any other statement in the block is refused).
5. T-373: one sketch block read and solved, `solve_sketch` (`model/sketch_solved.hpp`): the solved points,
   the lines and the free coordinates, or the first error. Then the op kind `sketch` in the op table and
   the build: the build runs solve_sketch to report a sketch's errors and changes nothing in the part;
   an op that uses the sketch solves it again from the tree (cheap, and the same bits).
6. T-375 and T-376: the runner `run_sketch` with the build's numbers (D-052) and the build wired to it.
   T-377: the lines as one closed loop, `sketch_loop` (`model/sketch_loop.hpp`). T-378: `profile sketch(<name>)` read as a polygon
   (`model/profile_sketch.hpp`: the sketch is found by name above the op, solved, walked; its loop's solved
   points are the polygon). Then each op that reads a polygon profile calls `read_polygon_or_sketch`.
7. `cad check`: the under-constrained warning with the list of free coordinates (D-053): T-380 the lines
   (`cli/check_sketch.hpp`), then `cad check` prints them.
8. The line kinds (D-054): T-383 their residuals and derivatives (`sketch/constraints.hpp`), then the
   reader of the four statements, then their SketchError numbers and names in the build's messages.
9. Arcs (D-055), every constraint a row of an existing kind, so `sketch/` is unchanged: T-386 the
   `arc` statement read into the element list (`model/sketch_points.hpp`); then the constraint reader
   (the arc's own row and `not_a_line`; then `radius` and `tangent`); the loop (a loop of two points
   is enough when an element is an arc); `sketch_arc` refused where a profile is read; the build's
   statement list and error names.
10. The outline of a sketch with arcs (D-056): the intersection points of two segments, a segment and
   an arc, two arcs (geom); `outline_ring(edges, tol)`, first without and then with the crossing test
   (geom); `read_sketch_outline` (model); the prism and its roles for `op extrude` and `op contour`;
   the pocket for a ring whose arcs are all anticlockwise. A clockwise arc in a pocket and an arc in
   a revolve stay refused.
