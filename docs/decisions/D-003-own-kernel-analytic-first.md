# D-003: Own geometry kernel, analytic surfaces first
Status: Accepted
Date: 2026-11-08

## Context
D-001 rules out OpenCASCADE, Parasolid and every other kernel, so we write our own boundary
representation (B-rep) kernel. Commercial kernels represent decades of work; most of that effort goes
into freeform (NURBS) surfaces, their intersections, and blends between them. The product's first
target is parts for 3-axis CNC machining (SPEC §5).

## Decision
1. **Analytic surfaces first.** The first kernel supports planes, cylinders, cones, spheres and tori,
   bounded by lines, circles and ellipses (plus the intersection curves those surfaces produce). This
   covers the large majority of machined prismatic parts: faces, pockets, holes, drill points,
   counterbores, chamfers and constant-radius fillets. Every pair among these surfaces has
   closed-form or well-conditioned intersections, which makes booleans tractable. NURBS come later
   and no MVP feature may need them.
2. **Naming is native.** Every kernel operation returns, with its result, a history record: for each
   output face, edge and vertex, the input entity or profile element it came from (generated,
   modified, or split from) and which inputs were deleted. SPEC §3 generative names are built from
   this record, never reconstructed afterwards by matching geometry.
3. **Robust predicates.** Orientation, side-of and in-circle tests use adaptive exact arithmetic in the
   style of Shewchuk's predicates, written here, so topological decisions don't flip on rounding.
4. **Explicit tolerances.** Every function that compares geometry takes its tolerance as a parameter;
   project-level tolerances come from the part file (SPEC §8.5).
5. **Design notes before code** for each of the hard parts, in this order of risk: surface–surface
   intersection, B-rep booleans, fillets/blends, the 2D constraint solver.

## Alternatives
- *Mesh-based or CSG-only kernel* (like OpenSCAD): much simpler, but loses exact faces, so there is
  nothing stable to name, measure or export as STEP. Rejected: generative naming needs real faces.
- *NURBS-first*: one general representation for everything, but intersections and booleans become
  numerically hard from day one, and machined parts don't need it. Deferred.
- *Implicit/SDF kernel*: robust booleans, but no exact B-rep for STEP or manufacturing checks.
  Rejected for the core; may be useful later for analysis.

## Consequences
- Imported STEP files that contain NURBS can only be shown and referenced as opaque bodies until
  NURBS support exists (SPEC §11).
- Tori and their intersections with cylinders (fillets meeting holes) are the hardest analytic case;
  some of these intersection curves are not conics and need a general curve type (likely a
  piecewise polynomial approximation with error bounds). This is covered by the intersection note.
