# Boolean operations on B-rep bodies

Design note for `cad/ops` booleans (M5; SPEC §8: "B-rep booleans" is the second-riskiest part of the
kernel). Read docs/decisions/D-009-brep-layout-and-handles.md and
docs/algorithms/brep-validity-and-euler.md first. This note fixes the method, the data each stage
hands to the next, the restrictions of each phase, and the task split.

References: M. Mäntylä, *An Introduction to Solid Modeling* (1988), ch. 15 (set operations on
half-edge solids); A. Requicha and H. Voelcker, "Boolean operations in solid modeling: boundary
evaluation and merging algorithms" (Proc. IEEE, 1985); C. Hoffmann, *Geometric and Solid Modeling*
(1989), ch. 4 (robustness); J. Shewchuk, "Adaptive precision floating-point arithmetic" (1997).

## What it is for
Every bracket op is a boolean with a tool body: `face_mill` subtracts a slab, `pocket` subtracts a
prism over its profile, `hole` subtracts a cylinder. Later, `extrude` adds, and the `boolean` op of
SPEC §4.1 exposes union, intersection and difference directly. One implementation serves them all:
`boolean(A, B, op)` with op in {unite, intersect, subtract}.

## Method: split, classify, select, rebuild
Mäntylä's ch. 15 algorithm edits the two solids in place with Euler operators (splitting edges,
inserting null edges, joining them). It is elegant but its vertex–vertex classifier is long and
fragile, and an error leaves a half-edited body. We use the *boundary evaluation* method instead,
which works on copies and rebuilds the result from scratch:

1. **Intersection points.** For every edge `e` of one body and face `f` of the other, the point where
   `e` crosses `f`, if it does. Each point gets one id, keyed by the pair `(e, f)`, and is computed
   once. This is what makes the rest consistent: both faces that meet along an intersection segment
   use the *same* point ids for its ends, so the pieces fit together exactly, by id, never by
   comparing coordinates.
2. **Intersection segments.** For every face pair `(fa, fb)`, the segments where they meet: on the
   line where their planes meet, the ends are intersection points of step 1 (an edge of `fa` crossing
   `fb`, or an edge of `fb` crossing `fa`); sorted along the line, they pair up into segments.
3. **Face splitting.** Each face is split by the segments that lie on it into *pieces*: polygons with
   holes, whose vertices are original vertices, intersection points on its edges, and segment ends.
   This is a 2D problem in the face's plane (an arrangement of the face's rings and the segments).
4. **Classification.** Each piece is inside or outside the other body: a point strictly inside the
   piece is classified against the other body (a ray crossing count over its triangles, with exact
   `orient3d` signs).
5. **Selection.** `unite`: pieces of A outside B and of B outside A. `intersect`: inside and inside.
   `subtract`: pieces of A outside B, and pieces of B inside A with their orientation reversed.
6. **Rebuild.** The selected pieces, with vertex ids shared between them, become a new body: a
   builder makes the topology from the polygons (every edge used once in each direction), then each
   face takes its source face's plane and each edge a line. Faces of the same source face that end up
   adjacent are not merged in phase 1 (they cannot arise in generic position; see below).

Every output face knows its source face (body A or B, face index): that is the history record SPEC
§8.1.2 asks for, from which `naming` derives `cable_slot.floor`, `top_face.floor{...}` and so on.

## Phase 1: planar faces, generic position
Phase 1 handles bodies whose faces are all planar (polyhedra, like everything `make_prism` and
`make_plate` build) and refuses *degenerate* configurations with an error that names the entities:
- a vertex of one body on a face plane of the other (exact `orient3d` == 0 with three vertices of the
  face's outer ring);
- an edge of one body meeting an edge of the other;
- an intersection point on a face's boundary (point_in_polygon gives `boundary`);
- coplanar faces.
The ops that use booleans make their tool bodies overshoot (a pocket's tool starts above the top
face, a through hole's tool runs past both faces), so the bracket is in generic position. Degenerate
cases are phase 3: they need a tolerance-based "on" classification (SPEC §8.1.4) and the face merges
of SPEC §3.3.

Exactness: every decision that has a sign — which side of a plane a vertex is, whether a point is
inside a face, which way a segment turns — is an exact predicate (`orient3d`, `orient2d`,
`point_in_polygon`) on stored coordinates, or on intersection points computed once and stored. The
only rounding is in computing intersection points, and a point is computed once and then used by id,
so no two stages can disagree about it.

## Phase 2: cylinders
Holes and pocket corners lie on cylinders whose axis is the setup direction, so phase 2 adds faces
on cylinders with axis perpendicular to the planes they meet, and circle edges. Intersection curves
are then lines (plane–plane, cylinder side vs a plane parallel to the axis) and circles (plane
perpendicular to the axis); steps 3 and 6 work in each face's own parameter space (plane: u, v;
cylinder: angle, height). The phase 1 interfaces are written so that a face is "a region bounded by
rings of edges in a parameter space", not "a polygon", to keep this extension local. A separate note
section will be added before phase 2 tasks start. The bracket's own curved features (round holes,
pocket corners) do not wait for phase 2: docs/algorithms/recess.md builds a feature that lies strictly
inside one planar face directly with Euler operators ("phase 1b").

## Phase 1 data and tasks
Each line is one task, in dependency order; 1 to 3 are independent of each other.

1. **`topo` builder** (`cad/topo/build.hpp`, `build_body`): a body from polygons with holes over a
   vertex table: `points` (Point3), and faces as rings of vertex indices (outer ring first, then
   holes). Each undirected edge must be used by exactly two rings in opposite directions (else an
   error naming the edge); edges, coedges, loops and faces are created in a fixed order (faces in
   input order, rings in order, edges at first use), so the same input gives the same body. Topology
   only; one lump, one shell per connected component. Also turns a closed mesh into a body.
2. **Point in solid** (`cad/mesh/point_in_mesh.hpp`): inside / outside / on for a point and a closed
   oriented triangle mesh, by counting crossings of a ray with exact `orient3d`; a ray that touches an
   edge or vertex exactly is replaced by the next ray in a fixed list of directions.
3. **Splitting a polygon with holes by segments** (`cad/math/split_polygon.hpp`): 2D, exact
   predicates on the given coordinates. Input: rings of vertex ids with coordinates, and segments
   between vertex ids (ends on the rings or inside; no two segments crossing; generic position).
   Output: the pieces, each an outer ring and its holes as vertex ids. Method: a planar graph of ring
   edges and segments; faces of the graph by turning to the next edge around each node (angle order
   by exact orientation tests); rings nested by point_in_polygon. Fixed output order.
4. **Intersection points** (`cad/ops/boolean_points.hpp`): for two planar bodies, every edge–face
   crossing with its id, or the first degenerate configuration found.
5. **Segments per face pair** (`cad/ops/boolean_segments.hpp`).
6. **Pieces per face** (uses 3) and **classification** (uses 2).
7. **`boolean`** (`cad/ops/boolean.hpp`): selection, rebuild (uses 1), geometry, history record.
8. **Bracket ops on top**: `face_mill`, `pocket` (polygonal profile in phase 1), then `hole` and
   rounded corners after phase 2.

## Testing strategy
- Volumes: for every boolean of two prisms, vol(A ∪ B) + vol(A ∩ B) = vol(A) + vol(B) and
  vol(A − B) = vol(A) − vol(A ∩ B), against closed-form volumes of axis-aligned boxes and random
  convex prisms in generic position.
- Validity: every result passes check_topology and check_geometry, meshes closed and oriented.
- Determinism: the same inputs give the same body record for record; swapping the order of faces in
  an input changes nothing but the order of the output.
- Degenerate inputs are refused with the documented error, never crash or return an invalid body.
- Mutation testing of every task's reference implementation, as for all tasks.
