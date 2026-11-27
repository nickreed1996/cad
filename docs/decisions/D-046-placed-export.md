# D-046: an assembly is exported as its instances' bodies moved into the assembly's coordinates

Date: 2026-11-27. Decided by the supervisor (Nick 2026-11-23: open design questions are the
supervisor's to decide and record).

## Question
How does an assembly leave the program for another CAD system (SPEC §6, §8 `cad export`)?

## Decision
1. Each instance's built body is copied and moved by its placement (`placed_body`); the export
   writes those bodies, one solid per instance, in the order of the `instance` statements.
2. The first export is this flat form. A STEP file with assembly structure (one product per part,
   placed occurrences, shared geometry) is a later decision.
3. Fasteners are not exported: they are not modelled (D-035).

## Why
The flat form needs only what exists: the part builder, the placements and the STEP solid writer.
Every receiving system reads a file of several solids, and what is seen is exactly what
`cad check FILE.asm` judged. Assembly structure matters for reuse downstream but needs STEP product
and occurrence entities the writer does not have yet.

## Alternatives
- STEP assembly structure first: the right end state, several tasks of writer work before anything
  can be looked at.
- A merged single solid: wrong — touching parts are not one body.

## Consequences
A part used ten times is written ten times; the file grows with the instance count. Names of faces
are per solid and may repeat between instances.

## Enforcement
ctest `ops_place_body` (the moved copy); the export's own tests when it is written.
