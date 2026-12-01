# D-065: through holes, `depth through`

Date: 2026-11-30. Decided by the supervisor. Found 2026-11-30 while checking `cad render FILE.asm` by
hand: a drilled hole as deep as its 4 mm plate is refused (`recess: placement`), so a lid with
clearance holes cannot be modelled. SPEC §0's bracket has blind tapped holes; real parts are full of
through holes (clearance holes, dowel holes).

## Context
A recess (docs/algorithms/recess.md) is a profile pushed into one planar face to a depth, ending in a
floor, with nothing else of the body near it (condition 3). A hole as deep as the plate reaches the
bottom face, which condition 3 refuses. The kernel already makes through holes in one case: T-096's
add_through_hole kills the prism's end face into the face it lands on (kfmrh), which raises the genus.
Prototype 2026-11-30 (supervisor scratch): add_recess 20 deep into the top of a 100 x 60 x 20 block,
then kfmrh(bottom face, the recess floor): check_topology and check_geometry find no defect, the mesher
meshes it, and Open CASCADE reads the STEP file as one solid of 7 faces (6 planes, 1 cylinder) with
volume 119434.5133, the exact 120000 - 9 pi 20. With the full rule below: two holes in one block (119041.8142, exact) and a hole
landing on the floor of a 10 mm round recess cut 5 deep from below (118005.0887, exact).

## Decision
1. `op hole` takes `depth through` (the Name `through` in place of a length) for the types drilled,
   tapped and reamed. Counterbored and countersunk holes refuse it for now (`through_not_supported`).
2. The exit face E: among the body's live planar faces, not reversed, whose outward normal is exactly
   opposite the access face F's (the plane normals' dot product is -1 within 1e-12), whose plane lies
   at a distance d > tol below F's along F's inward normal, and whose region contains the ring's first
   point moved down by d (inside its outer loop, outside its holes): the one with the smallest d; ties
   by the lower face index. None: `no_exit`. A loop made of one circle edge (a disc's rim, an earlier
   hole) is tested against its circle (inside: distance to its centre < radius - tol; outside:
   > radius + tol), any other loop by its vertex polygon as recess condition 2b does.
3. The checks, in this order: E live, planar, not reversed, not F, exactly opposite and at depth d
   (a wrong exit makes the rest meaningless); F as for a recess (conditions 1, 2a and 2b) and
   condition 3 with depth d, except that its box stops tol above E's plane instead of tol below the
   floor (nothing at or under E is in the way, and E itself is then not in the box); then the ring
   moved down by d strictly inside E (2a: a disc rim's circle must hold the four corners of
   the moved padded box, any other edge's box must miss it; 2b as in point 2). Each failure on E is its
   own error, so the message says which face is in the way. Found with the prototype: a hole landing on
   the floor of a round recess cut from below needs both the rim rule and the box stopping above E.
4. The cut: add_recess(F, ring, d), then kfmrh(E, the recess floor): the floor's ring becomes a hole
   loop of E. The floor's loop already runs the way a hole of E must (anticlockwise about F's normal,
   so clockwise about E's).
5. Names: `<op>.bore` per instance (`<op>[k].bore` in a pattern); no `floor`. E keeps its name.
6. The hole depth used by the checks (SPEC §5.4: depth / diameter, thread depth) is d.
7. Pockets and slots `depth through` (windows, slots through a plate) use the same three pieces later;
   not in this decision's tasks.
8. The build compacts its result: a through hole is the first op that leaves a dead face in a finished
   part (the merged floor), and the face count, `cad names` and the floor-thickness check read every
   face record (found with the prototype: `lid: 14 faces`, the dead floors listed and failing
   `floor_thickness 0 < 1`). topo::compact (planned in body.hpp since T-055) removes dead records of
   every kind and renumbers the live ones in their order; build_part calls it on its state at the end,
   after success and after an op failure, and remaps the names. Tried on the whole suite: no other
   output changes (the writers already number what they write in visiting order).
9. The hole checks (SPEC §5.4) of a `depth through` hole use its depth d, which only the build knows.

## Tasks
T-430 check_through_recess; T-431 find_exit_face; T-432 add_through_recess; T-433 round_hole_through;
T-435 topo::compact; T-436 build_part compacts; T-434 `depth through` in run_hole; T-437 the hole
checks with the through depth.

## Alternatives
- A depth equal to the thickness meaning through: a typo in the depth would silently change the
  topology; `through` says the intent and does not change when the plate gets thicker.
- General booleans: the plan for features that cross edges (booleans.md phase 2); not needed here.

