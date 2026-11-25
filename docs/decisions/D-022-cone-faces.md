# D-022: cone faces enter the kernel as frustum walls, one reader at a time

Date: 2026-11-25. Decided by the supervisor (Nick 2026-11-23: open design questions are the
supervisor's to decide and record).

## Question
Tapers and chamfers on turned parts (`op revolve`, D-021), countersinks, drill points and
chamfers on round edges are all cone faces. The geometry exists (`cad/geom/cone.hpp`,
`SurfaceKind::cone`, signed distance in `topo/geometry.hpp`), but the mesher, the STEP writer and
the checks refuse a cone face.

## Decision
1. The first cone face is a FRUSTUM WALL: one loop of two circle edges of different radii and
   a straight seam used twice — the topology of a cylinder wall from `make_cylinder_solid`, with
   a slanted seam. No apex: a cone that reaches the axis (radius 0) has a degenerate circle and
   is a later case.
2. The surface: `Cone{frame, radius, half_angle}` opens toward its frame's normal, so a wall
   that widens along the build axis takes its frame at the narrow end looking along the axis,
   and one that narrows takes its frame at the narrow end looking back — always "frame at the
   narrow end, radius the narrow radius, 0 < half_angle < pi/2".
3. Readers are taught one at a time, each its own task with its own test, in this order: the
   mesher (the cylinder strip works unchanged on a frustum wall), the STEP writer
   (CONICAL_SURFACE), then a tapered step in `make_shaft_solid` and the stair reader, then the
   checks that look at cylinders.

## Why frustums first
Checked 2026-11-25 with a prototype: a frustum built with the four Euler calls of the cylinder
passes check_topology and check_geometry as it is, and the mesher's cylinder strip — which only
looks at the loop's shape, not at the surface — gives a closed mesh whose volume converges to the
exact one. So the first cone needs no new algorithm, only the readers' permission.

## Tasks
- T-287: `mesh_body` meshes a cone wall.
- then: the STEP writer; tapered steps in the shaft and `taper` accepted by the stair reader;
  the checks.
