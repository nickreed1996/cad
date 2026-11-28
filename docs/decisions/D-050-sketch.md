# D-050: a sketch is an op of named points, lines between them and one constraint per statement

Date: 2026-11-27. Amended by D-051 (the point is written `a(0, 0)`). Decided by the supervisor (Nick 2026-11-23: open design questions are the
supervisor's to decide and record). Design note: docs/algorithms/sketch.md.

## Question
SPEC §4.2 asks for sketches as named ops with explicitly written constraints and a deterministic
solver; the MVP asks for "sketches with basic constraints". What is the file form, what are the first
constraints, and how is a sketch used?

## Decision
1. Form:

       op sketch "outline" {
         point a(0, 0)
         point b(38, 1)
         line a b               # e1
         fix a
         horizontal e1
         distance a b 40
       }

   `point <name>(<u>, <v>)` gives a named point and where it was drawn; `line <p> <q>` a segment.
   Lines are named `e1`, `e2`, ... in file order (SPEC §4.2.1). Point names are the user's.
2. First constraints: `fix <p>`, `coincident <p> <q>`, `horizontal`, `vertical` (two points or a
   line), `distance` (two points or a line, then a length). Then parallel, perpendicular, angle,
   equal; then arcs with `tangent` and `radius`.
3. The drawn coordinates are only the solver's start. The solved positions are build output
   (SPEC §4.2.2) and are never written back.
4. A sketch has no plane and makes no geometry. An op uses it as `profile sketch(<name>)`, in that
   op's own profile coordinates, like an inline `polygon`. Its lines must form one closed loop.
5. The solver is damped Gauss-Newton with a fixed damping schedule over residuals in file order
   (the note has the formulas); under-constrained sketches keep unmentioned points where they were
   drawn. The degrees of freedom left are listed as free coordinates (`c.u`, `c.v`) in file order.
6. A sketch is not a shape, so SPEC §4.1.1's "no process assigned" warning does not apply to it.

## Why
Named points make a shared corner one thing, so most `coincident` constraints never need writing and
a diff of a sketch shows which corner moved. One statement per constraint keeps each a diff line.
The grammar needs nothing new: these are statements with name, tuple and number arguments.

## Alternatives
- Lines with their own end coordinates and `coincident` everywhere (the usual GUI model): twice the
  unknowns and a wall of coincident statements nobody reads.
- A sketch with a plane that makes a face: then pockets and extrudes would take geometry, not
  profiles; a larger change to every profile op for no gain in the MVP.

## Consequences
Curved profiles need arcs before sketches can replace `slot` or rounded shapes. Two points drawn at
the same place and joined by a distance cannot be solved (the note says why) and are reported.

## Enforcement
ctest `sketch_constraints` first; each later task adds its own.
