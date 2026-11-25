# D-026: `type countersunk` is a drilled hole whose mouth is widened by a cone

Date: 2026-11-25. Decided by the supervisor (Nick 2026-11-23: open design questions are the
supervisor's to decide and record).

## Question
SPEC §4.1 lists countersunk holes among the hole kinds. How is one written, what does it cut,
what are its faces called, and how is the cone built in the kernel?

## Decision
1. Syntax: two more plain statements in the hole op, in the style of D-025:

       op hole "cover[1..4]" {
         setup top
         type countersunk
         diameter 5.5
         depth 15
         countersink_diameter 10.4
         countersink_angle 90deg
         pattern grid(...)
       }

   `diameter` and `depth` are the drilled hole's, as for `type drilled`. `countersink_diameter` is
   the diameter of the cone at the face — the number a drawing gives and a gauge measures.
   `countersink_angle` is the cone's included angle (between opposite sides), as drawings and
   cutters name it: 90deg for metric flat-head screws, 82deg for inch ones. It may be left out
   and is then 90deg. It must be above 0 and below 180deg, and it must carry an angle unit: a
   plain `90` could mean degrees or radians, and a guess would cut the wrong cone.
2. Refused, like D-025: `countersink_diameter` missing or bad (`countersink`); a bad
   `countersink_angle` (`countersink_angle`); a countersink not wider than the hole (`countersink_small`); either statement
   on a hole of another kind (`extra_countersink`).
3. Geometry: the hole is cut first, as a round recess. Its wall is then split by a circle at the
   depth where the cone reaches the hole's radius, `(countersink_diameter - diameter) / 2 /
   tan(angle / 2)` below the face; the part of the wall above the circle becomes a cone and the
   hole's opening widens to the countersink's diameter. No new operator: the split is one `semv`
   on the wall's seam and one `mef` across the wall (T-303). The cone must end above the hole's
   floor, so the hole must be deeper than its countersink.
4. Before the cut, the mouth is tested as if it were a round recess of the countersink's diameter
   and depth: the placement check then keeps the cone clear of edges and other faces with the test
   every recess gets, and no cone-specific test is needed. It is conservative by the volume
   between that cylinder and the cone.
5. Names: `countersink` (the cone), `bore` and `floor`.
6. Checks: `drill_depth_ratio` and `drill_size` apply to `diameter` and `depth` as for a drilled
   hole. Later, not now: a standard countersink size for the screw.

## Alternatives
- A cone recess first and the hole into its floor, as a counterbore is built: the cone's narrow
  end has the hole's radius, so there is no floor left to cut into — the hole's ring would lie on
  the floor's rim, which the placement check refuses by design.
- The angle as the half angle, or as a depth: neither is the number on a drawing or on the cutter.
- A required `countersink_angle`: nearly every metric part uses 90deg; a default keeps the common
  case short, and the value is still explicit in the built model.

## Consequences
A hole's wall may now be two faces, a cone above a cylinder, joined by a circle edge with one
vertex on the seam; code that walks a hole's faces by name (`bore`, `floor`) is unaffected.
The same split serves a chamfer on a hole's rim (`edge_break`, `chamfer`) later.

## Enforcement
`ops_countersink` (T-303) and the tasks that follow it (reading the type, statement table, the
cut with its placement test, runner and names).
