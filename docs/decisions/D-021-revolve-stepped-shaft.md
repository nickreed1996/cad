# D-021: `op revolve`, first version — a stepped shaft

Date: 2026-11-24. Decided by the supervisor (Nick 2026-11-23: open design questions are the
supervisor's to decide and record).

## Question
`revolve` is in the MVP op list (SPEC §4.1, §13) with no syntax. A general solid of revolution
has cylinder, plane, cone, torus and sphere faces, and a profile that does not touch the axis
makes a solid with a hole through it (a handle). The mesher and the STEP writer build plane and
cylinder faces only.

## Decision
1. Syntax (process-neutral, like `op extrude`; the first op of a part with no process):

       op revolve "shaft" {
         axis Z
         profile polygon((0, 0), (10, 0), (10, 20), (6, 20), (6, 50), (0, 50))
       }

   `axis` is X, Y or Z. The profile is in the half-plane (r, z): r the distance from the axis, z
   the position along it. A full turn only.
2. First version: the profile must be a STAIR — it starts and ends on the axis (r = 0), every
   edge is either radial (z constant) or axial (r constant), and z never goes back:

       (0, z0), (r1, z0), (r1, z1), (r2, z1), ..., (rn, z(n-1)), (rn, zn), (0, zn)

   That is a stepped shaft: n cylinders stacked along the axis, with a flat shoulder between
   each two. Any other profile is refused with its own error until cone faces (tapers,
   chamfers) and handles (bores) exist. A bore is `op hole` on the shaft's end, which works
   today.
3. Faces and roles: `start` (the end at z0), `end` (at zn), `side[k]` for step k = 1 .. n, and
   `shoulder[k]` between step k and step k + 1.
4. The solid is built directly with the Euler operators (`make_shaft_solid`), like the cylinder
   of a circle extrude: per step a seam and a closed circle; per shoulder a radial edge, a closed
   circle, and the radial edge removed again (kemr), which leaves the shoulder an annulus with
   two loops and no seam — the same kind of face a hole's opening makes, which every reader
   already handles.

## Why a stair first
It is the largest family of turned parts that needs no new surface kind anywhere: every face is
a plane or a cylinder, so the mesh, STEP export, the checks and the recess ops work on the result
unchanged. Checked 2026-11-24 with a prototype: shafts with steps down, up and a groove are valid
solids whose mesh volume matches the sum of the cylinders.

## Why not a general revolve that happens to accept stairs
It would promise shapes the kernel cannot mesh or export. A profile reader that names what it
cannot do yet (`taper`, `off_axis`) is honest and keeps the syntax ready for them.

## Tasks
- T-281: `make_shaft_solid`.
- then: the roles, the stair reader (polygon → steps, with its errors), the runner
  (`run_revolve`: axis, profile), the statement table and the build's dispatch, error names.
