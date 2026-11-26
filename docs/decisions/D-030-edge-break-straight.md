# D-030: `op edge_break` on a straight edge: equal setback, from a setup that looks at one of its faces

Date: 2026-11-26. Decided by the supervisor (Nick 2026-11-23: open design questions are the
supervisor's to decide and record).

## Question
D-027 gave `op edge_break` its syntax and built the round rim. What does the same op do on a
straight edge between two plane faces — the long edge of a plate, the upright edge of a prism?

## Decision
1. Same statements, nothing new to write:

       op edge_break "c" {
         setup top
         edge stock.top & stock.side[-Y]
         size 2
       }

   The runner looks at the edge the reference names: a full circle is cut as before (D-027), a
   straight edge as below. Anything else (an arc that is not a full circle) is still `bad_edge`.
2. `size` is the setback in BOTH faces, measured in each face square to the edge. Where the faces
   are square to each other that is a 45 degree chamfer with legs of `size`; where they are not,
   the chamfer leans equally to both (its normal is along the sum of the two faces' normals).
3. The setup must look straight at ONE of the two faces (its access direction is that face's
   outward normal): a chamfer cutter runs along the edge with its axis square to one of the faces.
   Otherwise `wrong_side`, at the setup statement. So an upright edge of a plate is chamfered from
   a side setup, not from the top.
4. The new face is the last face of the part and is named `<op>.chamfer`. No existing face is
   renamed; the two faces keep their names and get narrower.
5. Refused, each with its own word: an inside corner (`concave`); an end of the edge that is not a
   plain corner of three straight edges — an arc, four edges meeting, a face turning away —
   (`bad_corner`); a face on either side that is not a plane (`not_planes`); a setback that uses
   up an end edge (`too_big`); another face in the wedge of material removed (`blocked`).
6. One edge per op, as for rims.

## Alternatives
- Two sizes, or a size and an angle: nothing in SPEC asks for unequal chamfers yet, and `size`
  alone keeps the op the same for both kinds of edge. An `angle` statement can be added later
  without changing what is written today.
- Any setup may chamfer any edge: it would accept edges no 3-axis setup can reach with a chamfer
  cutter, which is the kind of thing the op is there to catch.
- Naming the chamfer after the edge (`stock.top&stock.side[-Y]`): names come from ops (SPEC §0),
  and the op already has one.

## Consequences
- Chamfers on two edges that meet in a corner: the second one's end is on the first chamfer, a
  plain corner of three straight edges, so it works; where three chamfers would meet in one point
  the last is refused (`bad_corner`) until that corner has its own cut.
- A chamfered edge next to a rounded corner, and the rim of a pocket, are refused (`bad_corner`).
- The clearance test is conservative (it judges curved faces by their boxes), so a chamfer close
  to a hole can be refused though it would fit.
- `cad check` treats the chamfer as a face like any other; there is no rule yet for the chamfer
  cutter itself.

## Enforcement
Tests of `add_edge_chamfer` (T-321), `wedge_clear` (T-322) and the runner (T-323), which builds
whole parts and compares exact volumes.
