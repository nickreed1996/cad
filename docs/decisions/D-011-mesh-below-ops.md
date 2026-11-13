# D-011: `mesh` moves to rank 4, below `ops`
Status: Accepted
Date: 2026-11-12

## Context
docs/architecture.md gave `ops` and `mesh` the same rank (5), so neither could include the other. The
boolean method (docs/algorithms/booleans.md) tests the edges of one body against the triangles of the
other body's mesh: `boolean_points` (T-113) and `classify_pieces` (T-116) in `cad/ops` need
`mesh_polyhedron`, `point_in_mesh`, `tri_face` and `point_vertex` from `cad/mesh`. T-113's agent wrote
the code exactly as the task asked, and `policy_sources` rejected it: "module 'ops' (rank 5) may not
include 'mesh' (rank 5)". The task file asked for an include the rank table forbade. That was a
supervisor error, and this decision fixes the table.

## Decision
`mesh` gets rank 4 (beside `naming`), in tests/policy/check_sources.cmake and in the docs/architecture.md
table. `mesh` includes only `math`, `geom` and `topo` (ranks 1 to 3), so the move breaks nothing. `ops`
(rank 5) may now include `mesh`, and `io` (rank 7) still may.

## Alternatives
- A same-rank exception for `ops` -> `mesh` in the policy check: it hides a real dependency, and the
  rule "strictly lower rank, no exceptions" stays simpler for people and agents to follow.
- Move `ops` above `mesh` (ops 6, then `model` and everything after it up by one): renumbers seven
  modules for no gain.
- Copy the mesh code the booleans need into `ops`: duplicate exact-predicate code is the worst
  outcome for a kernel whose decisions must agree everywhere.
