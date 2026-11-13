# Recesses: holes and round-cornered pockets inside one planar face

Design note for `cad/ops` (M5). Read docs/algorithms/booleans.md and
docs/algorithms/brep-validity-and-euler.md first. Status: proposal; tasks are written from it once
the planar booleans (T-113 to T-117) and face_mill / pocket (T-123, T-125) are merged.

## Why this exists
The SPEC §0 bracket's `cable_slot` has `corner_radius 3` and `mount[1..4]` are round holes: both need
faces on cylinders. booleans.md "Phase 2" plans general booleans with cylinders, and that is a large
job: closed intersection curves with no vertices on them (a hole's circle in a face), arcs in the
2D splitting, curved faces in classification. Every curved feature of the bracket, though, has the
same simple shape: a profile of lines and arcs lying strictly inside one planar face, pushed straight
into the body along the face's inward normal, with nothing else of the body near it. For that case
the result can be built directly with the Euler operators, exactly and without any intersection
computation, the way add_through_hole (T-096) builds a plate's holes. This note calls such a feature
a *recess*.

The general cylinder boolean stays the plan for features that cross edges or other features
(booleans.md phase 2); a recess that does not meet the conditions below is refused with an error
that says which condition failed, so nothing is silently wrong.

## What a recess is
Inputs: a body, a live planar face F of it, a closed profile ring R in F's plane, a depth d > 0.
- R is a list of n >= 1 edges in order, anticlockwise seen from outside the body (along F's outward
  normal): each a line segment or a circular arc (center, radius, start and end angle, anticlockwise
  or clockwise). A full circle is one arc with one vertex (a closed edge). A rounded rectangle is 4
  lines and 4 quarter arcs; a hole is one circle.
- The removed volume is R swept by d along -N (N = F's outward normal).
The result: F gets one more hole loop (R); the recess gets one wall face per edge of R (a plane for a
line, a cylinder with axis N for an arc), and a floor face (a plane parallel to F at depth d, bounded
by R moved by -d·N). Volume: vol(body) - area(R)·d.

## Conditions (checked in this order; each failure is its own error)
1. F is live and planar; d is finite and > 0; R is a valid ring: n >= 1, consecutive edges meet
   exactly (the end point of edge k is the start point of edge k + 1, as stored values), every line
   is longer than and every arc's radius larger than the body's tolerance, R is simple (no two edges
   meet except consecutive ones at their shared point) and anticlockwise (signed area > 0).
2. **R strictly inside F.** Every edge of every loop of F has a bounding box (lines: the two ends;
   arcs: geom/bounds.hpp) that does not overlap R's bounding box padded by the tolerance; and one point
   of R is inside F's outer loop and outside each of F's hole loops (a ray crossing count against the
   loops' edges, lines and arcs, with exact orientation tests for lines). Conservative: an F edge
   whose box overlaps R's box is refused even if it does not touch R.
3. **Nothing else nearby.** The recess box (R's box in F's plane, swept from F to depth d, padded by
   the tolerance) overlaps the bounding box of no live face of the body other than F. Conservative in
   the same way. Since no other face enters the box and R is inside F, the swept volume lies inside the
   body on F's inner side.
These conditions hold for the bracket: the holes at (10, 10) ... with a tap drill radius of 2.1 mm and
the pocket 40 x 12 with corners of radius 3 sit well inside `top_face.floor`, far from its edges, from
each other and from the bottom.

## Construction (topology with Euler operators, then geometry)
With m vertices on R (a full circle has m = 1):
1. mev from a vertex of F's outer loop to R's first point (a bridge), then m - 1 mev along R, then mef
   closing R: the cap face C inside R. (For m = 1 the closing mef makes the closed circle edge.)
2. kemr kills the bridge: R is now a hole loop of F, and C is a face of its own bounded by R.
3. m mev from R's vertices along -d·N: the vertical edges (for m = 1, one seam edge).
4. m mef join the lower ends: the m wall faces split off; C, now bounded by the lower ring, is the
   floor.
This is add_through_hole's steps 1 to 6 (T-096) with the cap kept as the floor instead of merged into
a bottom face, and with closed edges for circles. Geometry: walls get a plane through the line and N,
or a cylinder (axis through the arc's center along N, the arc's radius); the floor the plane of F
moved by -d·N (same frame, normal N); vertical edges lines; ring edges lines or circles at both levels.
The new entities are created in a fixed order (R's edges in order), so names and output are
deterministic (D-004).

## Ops on top
- `hole` (SPEC §4.1, drilled and tapped): R = one circle of the drill radius (tapped: the tap drill
  diameter from a thread table, the thread itself an attribute), F = the face the hole starts on (the
  body's face at the hole position on the access side), d = depth. Phase 1b holes have flat floors; the
  drill-point cone is a later task (it changes the volume and adds a `tip` face). Roles: `bore` (the
  wall), `floor`.
- `pocket` with `corner_radius r > 0`: R = the rounded rectangle; roles `floor`, `wall[<side>]`,
  `corner[<side><side>]` (naming.md). With r = 0 the planar boolean pocket (T-125) is used as now.
- Patterns: one recess per instance, in index order.
- Finding F: the face of the body whose plane contains the profile's plane at the access side's top
  and whose region contains R (the face with N equal to the access direction at that level).

## Phase 1b tasks (after T-123 / T-125)
1. 2D ring of lines and arcs: validity (condition 1) and area; point in a ring with arcs.
2. Arc and circle bounding boxes in a plane frame (geom/bounds has 3D ones), and the conditions 2, 3.
3. Topology of a recess (Euler sequence, steps 1 to 4), including the m = 1 circle case; checked by
   check_topology.
4. Geometry of a recess; volume by a formula test (polyhedron_volume does not handle cylinders: a
   test computes vol from the mesh with a fine tessellation or from the divergence theorem per face).
5. `hole` (flat floor) and the rounded `pocket` on top; names (`bore`, `corner[...]`).
