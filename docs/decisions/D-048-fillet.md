# D-048: `op fillet` rounds one edge: `edge a & b`, `radius`; first a straight edge between square plane faces

Date: 2026-11-27. Decided by the supervisor (Nick 2026-11-23: open design questions are the
supervisor's to decide and record).

## Question
`fillet` is in the SPEC's MVP list (§4.1) as a process-neutral op. What is its form, and which edges
does the first version take?

## Decision
1. The form is `op chamfer`'s (D-033) with a radius:

       op fillet "soft" {
         edge stock.top & stock.front
         radius 3
       }

   One edge per op, named by its two faces (D-027). No setup: it is a neutral op, so in a part with
   a process it is reported as "no process assigned" like `chamfer`.
2. The new face is `<op>.fillet`.
3. First version: a straight outside edge between two plane faces at a right angle, whose ends are
   plain corners square to the edge. The fillet is a quarter cylinder of the radius, tangent to
   both faces. Everything else is refused by name (`not_square`, `concave`, `bad_corner`,
   `too_big`), never approximated.
4. The kernel step reuses the chamfer cut: the chamfer of size r has the fillet's topology; its
   strip becomes the cylinder and its two end edges become quarter circles.

## Why
One edge per op keeps each fillet a line in a diff with its own name. The square straight edge is
most of what a machined or printed block needs, and it costs one small step on a cut that is
already tested. Inside (concave) fillets on machined parts already exist as pocket and contour
corner radii.

## Later, each its own decision or task
Faces at another angle; edges that end in arcs or at other fillets (rounded corners where three
fillets meet need a spherical patch); round edges (a torus); concave edges; several edges in one op.

## Consequences
Filleting all twelve edges of a block is not possible yet: after one fillet the edges that meet its
ends no longer end in plain corners. Checked with a prototype: a 5 mm fillet on a block edge reads
back in Open CASCADE as one solid of volume 119463.4954 = 120000 - (25 - 25 pi / 4) * 100.

## Enforcement
ctest `ops_edge_fillet` (tests/unit/ops/edge_fillet_test.cpp); the op's tests when it is written.
