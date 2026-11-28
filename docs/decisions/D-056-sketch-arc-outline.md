# D-056: the outline of a sketch with arcs, and the ops that use it

Date: 2026-11-28. Decided by the supervisor (Nick 2026-11-23: open design questions are the
supervisor's to decide and record). Follows D-020, D-050 and D-055. Design note:
docs/algorithms/sketch.md.

## Context
D-055 lets a sketch hold arcs but refuses them where a profile is read (`sketch_arc`), because a
profile today is a polygon: corners only. The kernel already has rings of lines and arcs
(geom/ring2.hpp), anticlockwise and clockwise arcs (D-020), the prism over such a ring
(make_ring_prism, used by every extrude and contour with corner_radius) and the recess cut into a face
from a ring with anticlockwise arcs (add_recess, check_recess). What is missing is the ring of an
arbitrary loop of lines and arcs — with its direction and a test that it does not cross itself — and
the paths from a sketch profile to those builders.

## Decision
1. The outline of a sketch is read as edges in loop order (sketch_loop's walk): for edge k, its start
   point (solved, mm), whether it is an arc, and for an arc its center (solved, mm) and its turn as
   walked — anticlockwise when the walk passes the arc from its first point to its second (D-055's
   own direction), clockwise when it passes it the other way. A model reader gives this
   (`read_sketch_outline`); the polygon reader stays as it is for loops of lines.
2. A new ring constructor, `outline_ring(edges, tol)` (geom), turns such edges into a Ring:
   - checks, in order: fewer than 2 edges, or 2 with no arc (`too_few`); a coordinate that is not
     finite (`bad_point`); an edge whose start is its end (`degenerate`); an arc whose two ends are
     not at one radius from its center within `tol`, or whose radius is not > `tol` (`bad_arc`); two
     edges that meet anywhere except at the vertex they share (`crossing`); a zero or non-finite area
     (`degenerate`);
   - each arc: radius = the distance from the center to its start; t0 = atan2 of the start about the
     center, folded into [0, 2 pi); the sweep from t0 to the end's angle, in (0, 2 pi] when
     anticlockwise and in [-2 pi, 0) when clockwise; t1 = t0 + sweep (D-020's signed sweep);
   - direction: the signed area (ring_area, signed sweeps included) decides; a clockwise loop is
     reversed exactly as polygon_ring reverses a clockwise polygon, edge 0 still starting at the first
     point, each arc's turn flipped. The result says whether it reversed, so callers can name faces by
     the file's edges.
   `tol` is the caller's (the body tolerance), as everywhere a length is compared (AGENTS.md rule 4).
   atan2, like cos and sin in D-054, may differ by one unit in the last place across C libraries
   (D-004 accepts it); the start points are stored, so neighbouring edges still share their vertex
   bit for bit.
3. The crossing test needs, per pair of edges, the points where two segments, a segment and an arc,
   or two arcs meet, and an angle-on-arc test (geom/arc_extent.hpp's on_arc). Two edges cross when
   they share a point farther than `tol` from the vertex they share (any point for edges that are not
   neighbours). Touching counts as crossing, as for polygon_ring.
4. `op extrude` and `op contour` with `profile sketch(<name>)` whose loop holds an arc build the prism
   over that ring (make_ring_prism, which already takes clockwise arcs). Faces: `end`, `start`, then
   `side[k]` for the edge from the loop's k-th point, k = 1, 2, ..., whatever its kind (a plane under
   a line, a cylinder under an arc). `corner_radius` with such a profile is refused for now: rounding
   a corner between a line and an arc is a fillet the ring constructors do not make.
5. `op pocket` with such a profile cuts the ring with add_recess when every arc of the anticlockwise
   ring is anticlockwise (a convex bulge: slots, D shapes, rounded ends). A ring with a clockwise arc —
   a bump of material into the pocket — is refused by name until the recess code takes clockwise arcs,
   which is its own decision (the wall is a reversed cylinder, as D-020 made for the prism). Walls:
   `wall[k]` for the edge from the loop's k-th point, floor `floor`.
6. `op revolve` keeps refusing an arc (`sketch_arc`): an arc in a turned profile is a torus face, which
   the mesher, the STEP writer and the checks do not take.

## Alternatives
- Approximating arcs by chords: a different part from the one written, and faces that are not the
  cylinder the checks (corner radius, reach) need.
- Building the ring in the model layer: the constructor's checks and its direction rule are geometry
  and belong next to polygon_ring, where the recess and prism code already look.
- One general constructor replacing polygon_ring and the rounded ones: they are tested, named and
  used; a new one beside them changes nothing that works.

## Consequences
- A sketch profile with arcs builds in extrude, contour and (convex arcs) pocket; the names follow the
  sketch's loop as a polygon's follow its points.
- The crossing test is the first geometric predicate in the ring code that uses a tolerance; the
  polygon test stays exact.

## Enforcement
The tests of the tasks named in the design note.
