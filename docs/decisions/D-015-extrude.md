# D-015: `extrude`: a part with no process starts empty, and its first op makes the body
Status: Accepted
Date: 2026-11-23

## Context
SPEC §4.1 lists `extrude` among the process-neutral ops and in the MVP, and §5.1 allows a part with
no process ("only geometric checks run"), but the SPEC gives `extrude` no syntax and does not say
what such a part starts from. Until now every part needed `process mill_3axis { stock block(...) }`
and the build refused a part without one (`no_process`). Nick, 2026-11-23: decide open syntax
questions without asking, and record them.

## Decision
1. **Start.** A part with a process starts from its stock, as before. A part with no process starts
   with no body, and its first op must be one that makes a body: `extrude` (later `revolve`). Any
   other first op is the error "no body" at that op.
2. **Syntax.**

       op extrude "body" {
         plane XY                                   # XY, XZ or YZ; default XY
         offset 5                                   # the plane's position along its normal; default 0
         profile rect(center: (50, 30), size: (100, 60))
         height 20                                  # > 0, from the plane toward +normal
         corner_radius 3                            # optional, as for a pocket
       }

   The profile is any inline profile of §4.2.4 (later a sketch). Its two coordinates are part
   coordinates on the plane's axes in x, y, z order, exactly as D-012 fixed for setups: XY gives
   (x, y) and the normal +Z, XZ gives (x, z) and +Y, YZ gives (y, z) and +X. `height` is a
   statement with a length, like `depth`; it is not `depth` because nothing is cut.
3. **Roles** (§3.1.1). `start` is the face in the profile plane, `end` the face `height` away. The
   faces in between are named as a pocket names its walls, with `side` for `wall`: a rect gives
   `side[-Y]`, `side[+X]`, ... (the letters are the plane's axes) and `corner[+X+Y]` with a corner
   radius, a circle `side`, a slot `side[...]` and `end[...]`, a polygon `side[1]`, `side[2]`, ...
   `side` is the role the stock's faces already have, so the thickness and reach checks, which look
   at faces an op CUT, leave them alone.
4. **Onto a body.** An `extrude` when there is already a body (a boss) means a union. That needs
   the union boolean on curved bodies; until then it is the build error "extrude onto a body is not
   supported yet". With it comes §4.1.1's warning "no process assigned" for a neutral op in a part
   with a process.
5. **The other ops** of a part with no process (pocket, hole with a setup) work as they do now:
   setups belong to the part, not to the process. `cad check` on such a part runs with the default
   rule set (the checks are geometric).

## Alternatives
- An implicit stock from the profile's bounding box: hides the first body in a rule nobody wrote.
- `extrude` taking `setup` and `depth` like a pocket: a setup is a workholding, which a neutral op
  does not have (§4.3.2 asks it of process-native ops only).
- `direction -Z` or a negative height: one more way to write the same solid; `offset` already
  places it.
- top/bottom for the end faces: wrong for an extrude along X or Y; `start`/`end` say what they are.

## Consequences
A second way to get a first body, so every place that assumed the stock (the build's step order,
`cad explain`, the checks' rule levels) needs a look. Profiles with arcs need a prism builder with
cylinder sides; straight-sided profiles come first on make_prism.

## Enforcement
The acceptance tests of the extrude tasks (docs/roadmap.md).
