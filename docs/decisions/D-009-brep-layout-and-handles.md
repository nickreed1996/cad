# D-009: B-rep layout, handles and entity lifetime
Status: Accepted
Date: 2026-11-10

## Context
M3 needs a boundary representation (B-rep): the faces, edges and vertices of a solid, how they
connect, and which surface, curve or point each one lies on. D-002 asks for entities in contiguous
arrays referenced by 32-bit handles, and says the lifetime rules for those handles (reuse,
invalidation, generation counters) must be designed before `topo` is written. SPEC §3 names faces by
the operation that made them and edges and vertices by the faces that meet there (3.1.2), so the
layout must make "which faces meet at this edge" a cheap question, and must not invent edges or
vertices that have no name of their own.

## Decision

### Entities
A `Body` owns every entity of one solid model. From the top down:

| Entity | Meaning | Holds |
|---|---|---|
| Lump | one connected solid region | its shells (first is the outer one; the rest are voids) |
| Shell | one connected closed surface | its lump, its faces |
| Face | a bounded piece of one surface | its shell, surface reference, `reversed` sense, its loops |
| Loop | one closed boundary of a face | its face, its coedges (or one vertex when it has none) |
| Coedge | one use of an edge by a loop | edge, loop, `next`/`prev` in the loop, `partner`, `reversed` sense |
| Edge | a bounded piece of one curve | curve reference, parameter range `t0 < t1`, vertices `v0`, `v1`, one coedge, tolerance |
| Vertex | a point | position, tolerance |

- **Coedges (half-edges).** Each manifold edge has exactly two coedges, one in each adjacent face's
  loop, linked as `partner`s with opposite senses. The faces that meet at an edge are the faces of its
  two coedges: one hop, which is what SPEC 3.1.2 edge names need.
- **Orientation.** An edge runs along its curve from `t0` (at `v0`) to `t1` (at `v1`). A coedge with
  `reversed` false runs the same way. A face's outward normal is its surface's normal, negated when
  `reversed`. Every loop runs so that the face lies to its left when seen from outside (along the
  outward normal looking back): an outer boundary runs counter-clockwise, a hole clockwise. Loops
  are not marked outer or inner; on a cylinder band neither of its two loops is "outer".
- **No seam edges.** A periodic surface (cylinder, cone, sphere, torus) is not cut along a seam. A
  cylinder face between two circles has two loops of one coedge each; a full sphere is one face with
  no loops. A seam would be an edge whose two sides are the same face, which SPEC 3.1.2 cannot name
  (`wall & wall`) and every later operation would have to step around. (Parasolid also has no seams;
  OpenCASCADE has them.)
- **Closed edges keep one vertex.** A full circle is an edge with `v0 == v1` and `t1 = t0 + 2π`. That
  vertex has no name of its own (only the edge's two faces meet there, so its SPEC 3.1 name would be
  the edge's), and its position is fixed by the operation that made it, deterministically. Keeping a
  vertex on every edge means every coedge has a start and an end vertex, so loop walking has no
  special case. (Parasolid allows vertex-free ring edges; we may later, if naming needs it.)
- **Isolated-vertex loops.** A loop with no coedges holds one vertex instead. The first Euler
  operator (`mvfs`) makes one, and building up from it needs no other special case.

### Geometry
Surfaces and curves are stored once per body in one array per kind (`std::vector<Plane>`,
`std::vector<Cylinder>`, ..., `std::vector<Line>`, `std::vector<Circle>`, `std::vector<Ellipse>`),
and a face or edge refers to one by a tagged reference `{kind, index}`. Several faces may share a
surface (coplanar pieces after a split). New kinds (intersection curves, NURBS) are new enumerators
and new arrays; dispatch is a `switch`, never a virtual call (D-002).

Each vertex and edge carries a tolerance: the largest distance its point or curve may be from the
geometry it should lie on (an edge from the surfaces of its two faces, a vertex from its edges). It
starts at the body's linear tolerance and only an operation that approximates (an intersection curve
that is not exact) raises it. The validity checker uses these per-entity tolerances, never a global
one (AGENTS.md rule 4).

### Handles and lifetime
- A handle is a typed 32-bit index: `Handle<FaceTag>` cannot index the edge array. The invalid
  handle is `0xFFFFFFFF`.
- **Bodies are values, edited only while being built.** An operation copies its input body (or builds
  a fresh one) and edits the copy; once returned, a body is not changed again. So a handle into a
  finished body stays valid as long as that body exists and always means the same entity.
- **No slot reuse.** While a body is being edited, new entities are appended and killed ones are
  marked dead, never reused. A handle therefore never silently comes to mean a different entity, and
  no generation counter is needed.
- **Compaction.** After an operation, `compact` removes dead entities and renumbers the live ones in
  their existing order, returning the old-to-new remap for each kind. History records (D-003) are
  composed with the remap, so names never see a dead slot.
- **Handles are local to a body.** A handle from one body means nothing in another. History records
  are how an operation's output relates to its inputs.

### Order
Entity order is creation order; lists (a shell's faces, a face's loops) are kept in the order the
operation built them. Nothing is ordered by pointer address or hash value (D-004), so the same input
gives the same handles in every build.

## Alternatives
- *Pointer-linked objects* (classic half-edge with `new`): rejected by D-002; pointers don't
  serialize, don't cross the C API, and their order depends on the allocator.
- *Slot map with generation counters* (reuse freed slots, detect stale handles by generation): the
  right tool when one structure is edited in place for a long time. Bodies here are rebuilt per
  operation and compacted, so slots never need reuse; the counters would cost memory and checks for
  nothing.
- *Winged-edge* (edge records with four wing pointers): no separate coedge record, but every
  traversal has to test which side it came from, and non-manifold extension is awkward. Coedges
  keep loop walking uniform.
- *Seam edges on periodic surfaces* (OpenCASCADE): makes every face a disk with holes in its
  parameter rectangle, which simplifies some classification code, but adds unnamed edges, and
  splits that later operations must merge back. Rejected for naming reasons above.
- *Separate ring-edge kind with no vertex* (Parasolid): removes the unnamed vertex, but every loop
  walk then has a vertex-free case. Deferred.
- *Structure-of-arrays for every field*: better for SIMD sweeps, worse for the record-at-a-time access
  that topology editing does. Records (array of structs) per entity kind now; split hot fields out
  when a profile says so (D-002 "where it pays").

## Consequences
- Every operation pays a copy of its input body. For machined parts (thousands of faces, not
  millions) this is small next to the geometry work; measured when `ops` lands.
- Without seams, code that walks a face's parameter domain must handle periodic surfaces explicitly
  (a loop may wrap around a cylinder). Point-in-face classification has to do that.
- Euler–Poincaré checks assume each face is a disk with holes; a torus face whose loops don't cut it
  into one is not, so the checker skips that count for shells with such a face (see
  docs/algorithms/brep-validity-and-euler.md).
- Non-manifold bodies (sheets, wires, edges with more than two faces) are out of scope for M3; the
  `partner` field can become a radial cycle later without changing the rest.

## Enforcement
The validity checker (`cad/topo`) tests every rule above that can be tested; every `ops` test runs
it on its output. Review checks that no code compares or orders entities by address.
