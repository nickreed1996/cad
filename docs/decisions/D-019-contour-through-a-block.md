# D-019: `op contour`, first version — a through cut around a block

Date: 2026-11-24. Decided by the supervisor (Nick 2026-11-23: open design questions are the
supervisor's to decide and record).

## Question
`contour` is in the MVP op list (SPEC §4.1, §13) and has no syntax and no semantics in the SPEC.
On a mill it is the cut around the OUTSIDE of the part: the stock is a block, the part's outline
is a profile, and everything outside the profile is machined away.

## Decision
1. Syntax, the pocket's statements without a depth:

       op contour "outline" {
         setup top
         profile rect(center: (50, 30), size: (90, 50))
         corner_radius 5
       }

   `profile` is any inline profile (`rect`, `polygon`, `slot`, `circle`); `corner_radius` as for
   `op extrude` (a rect or a polygon; refused on a slot and a circle). The profile's (u, v) are
   the two part axes other than the setup's access axis, in ascending order — the same meaning
   as for a pocket and for an extrude plane (D-015).
2. First version: the cut goes through the whole part along the access axis, and the body it
   cuts must be a block — the stock, or the stock after face mills (`not_block` otherwise). So a
   contour comes before the pockets and holes. The profile must lie strictly inside the block's
   cross-section (`outside` otherwise): a profile that leaves a stock side standing is a
   different cut.
3. The result is the solid of the profile between the block's two faces across the access axis —
   exactly what `op extrude` builds for that profile, offset and height. The two faces across the
   axis keep their names (`stock.top`, `top_face.floor`, ...); the block's four sides are gone;
   the new faces are `<op>.wall[...]`, `<op>.corner[...]`, and for a slot `<op>.end[±X]`, named
   by where they are like a pocket's walls.
4. Later, each its own task or decision: `depth` (a step: the profile stands as a boss on what
   is left of the block), a contour after pockets and holes, checks on a contour's inside
   corners.

## Why a special case and not a boolean
The general operation is body ∩ prism(profile). The phase-1 boolean cuts planar faces in generic
position only, so it would refuse every rounded outline — and a milled outline always has
rounded inside corners. Building the profile's solid directly gives arcs today, with the exact
geometry the extrude tasks already test. The block restriction is what makes "the solid of the
profile" the whole answer.

## Why through only
A through contour is the common case (the part is cut out of the stock) and needs no new
topology. A step needs a face with the profile as an inner loop standing UP from it (a boss),
which the recess code builds only downwards.

## Why the block's end faces keep their names
They are the same faces, smaller: a face that an op trims keeps its name (naming.md, "Splits").
The sides are removed entirely, so their names end; the identity diff reports that.

## Tasks
- T-271: `block_box` — is the body an axis-aligned block; its box and its six faces.
- then: the contour's roles from the extrude's, the profile solid shared by `run_extrude` and
  the contour runner, the runner, the statement table, the build's dispatch, the error names.
