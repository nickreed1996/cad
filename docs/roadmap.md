# Roadmap: from here to the whole SPEC

The plan for the rest of SPEC.md, as the supervisor works it, in the order the work is done. It is
kept up to date as tasks merge; `docs/architecture.md` has the status of each module and
`metrics/tasks.csv` the record of every task. Each line below becomes one or more tasks of the size
the local agent handles (one header or one behaviour; see CLAUDE.md). Items marked **design note**
get a document in `docs/algorithms/` (or a decision in `docs/decisions/`) before any task is written,
as SPEC §8 requires for the hard parts.

Nick's instruction (2026-11-12): use `=` for parameters (D-010) and keep going until the whole SPEC
is done.

## Where things stand (2026-11-12)
- M0, M1, M4 done. M2 nearly done (analytic surfaces and curves, closed-form intersections).
- M3: B-rep layout, validity checks (T1–T8, G1–G4), Euler operators and their inverses done; naming
  not started.
- M5 begun: prisms, through holes, plates (T-101, T-103), meshing, STL/3MF/OBJ export, STL/OBJ import.

## Where things stand (2026-11-21)
- **M6 is complete**: `cad mv` with the `was` record (T-185 to T-188; D-013,
  docs/algorithms/rename.md), the C API (T-190; docs/algorithms/c_api.md), and DXF export of a named
  planar face, `cad export --face NAME` (T-191 to T-194; docs/algorithms/dxf.md).
- M7 begun with the three-way merge (SPEC §7.2; docs/algorithms/merge.md): T-195 the order of a
  merged block, T-196 equal statements and block matching, T-197 the plan and the conflicts; then
  the merged text and `cad merge` (git merge driver), whose build finds semantic conflicts.
- Decided (D-014, Nick 2026-11-23): a recorded rename on one side and an edit of the same op on the
  other merge cleanly; a real collision is flagged by the semantic check. See merge.md.
- Merge chain written through `cad merge` (T-198 to T-202) with the semantic check (T-201); possible
  renames offered by the diff (SPEC §3.5.2; T-203, T-204).
- **Three-way merge works end to end** (T-195 to T-202). Checked 2026-11-22 as a real git merge
  driver in a scratch repository: two edits of the bracket's pocket on two branches merge to one
  `cad fmt`-clean file; two different depths give the conflict line, status 1, and git marks the path
  as conflicted. Fixed by T-205 (`-p %P`): under git the count line named git's temporary file
  (`.merge_file_XXXX`), not the path; git's `%P` could be passed through a new option.
- MVP gaps of SPEC §4 being closed without new syntax: the inline `circle` profile (T-206) and the
  round pocket it gives (T-207). Left of §4.2.4: the `polygon` profile. Left of §4.1/§4.4:
  `contour`, `edge_break`, `extrude`, `revolve`, circular patterns, the other hole types. Follow-up
  for checks, done: a round pocket's wall goes through the corner rules (T-208) and the wall
  thickness check (T-209).
- The `slot` profile is done: the ring (T-210, `slot_ring`), the reader `read_slot` (T-211), the
  recess op `slot_pocket` (T-212), the roles of its faces (T-213: the half-circle ends are
  `end[<side>]`), the pocket op (T-214) and the ends in the wall thickness check (T-215). Checked
  2026-11-22 on a part with a slot 2 wide, 18 deep, 0.5 from the stock side: `cad build` gives the
  expected volume and `cad check` fails both ends on corner_radius and corner_depth_ratio and the
  near end on wall_thickness. Syntax as built, open for Nick: `profile slot(center: (u, v), size:
  (length, width))`, the longer side the direction; the alternative is `slot(start:, end:,
  width:)`.
- Circular patterns are done for holes: the reader `read_circular` (T-216, `pattern
  circular(center:, radius:, count:, start:)`, start optional, a full circle only) and the hole op
  taking either pattern (T-218). Checked 2026-11-23: a part with `bolt[1..6]` on a bolt circle
  builds, names its faces `bolt[k].bore` / `.floor` and passes `cad check`. Open for Nick: the
  argument names, and whether an arc of instances is needed. Left of §3.4: `skip [k]` (below).
- The `polygon` profile is done (2026-11-23): the ring (T-217), the reader `read_polygon` (T-219,
  positional points), the recess op `polygon_pocket` (T-220), the roles (T-221) and the pocket op
  (T-222). The walls are `wall[1]`, `wall[2]`, ... in the order the file lists the points (edge k
  runs from point k to point k + 1), whichever way round they are listed and whichever side is cut.
  Checked: an L and a thin triangle build with the exact volume; `cad check` fails every inside
  corner on corner_radius (0 < 1.5) — right for milling, so the follow-up is rounded polygon
  corners (`corner_radius` is refused on a polygon for now). Open for Nick: the numbering scheme.
- `skip [k]` (SPEC §3.4.2) is done (2026-11-23): the list expression `[2, 5]` (T-223; at least one
  element, `[x]` is a list of one), the reader `read_skip` (T-224) and the hole op (T-226). The
  numbers are the instances' own (`mount[3..8]`: 3 to 8), a repeat and a list of everything are
  errors, the name's range still counts every place of the pattern, and a skipped instance is not
  cut at all. Checked: a bolt circle of six with `skip [2]` builds `bolt[1]`, `bolt[3..6]`.
- A statement an op kind does not take is a build error (T-225 the table, T-227 the build):
  `p.part:13:5: error: unknown statement in this op: skip`. Every op takes `was` (the rename
  record). Kinds with no runner yet take anything. The part block and its
  `process` and `setup` blocks have closed lists too (T-229, T-231): `unknown statement: parm`,
  checked first, before `units`.
- Check 2 of checks.md (SPEC §5.4: every cut face reachable from its setup, no undercuts) is
  done: `reach_results` (T-232), and run_checks calls it with each face's setup direction
  (T-233), so `cad check` reports it (the bracket: 45 results, all pass). It judges a face by its
  direction only; a face hidden behind other material (occlusion) is a later task.
- `pattern points((u, v), ...)` (§4.4's explicit list) is done: the reader (T-228) and the hole op
  (T-230); instance k is the k-th point written. Left of §4.4: `along_curve` (needs sketches or
  curves first).
- Standard drill sizes (SPEC §5.4 bullet 6): the built-in table `standard_drill` (T-234; metric
  0.1 steps 1 to 13 and 0.5 steps to 25, inch 1/64 steps to 1/2), and `cad check` gives every
  drilled hole a `drill_size` result against it (T-243). The report prints it as an equality with
  six decimals (T-245). The project table is decided (D-017): `drill <diameter>` statements in a rule file or process block, read into the rule set (T-250). The hole check uses the table when one is given (T-252; checked 2026-11-24 with `cad check --rules`). A part's process block takes `drill` and a malformed one is named in the error line (T-254). Drill sizes of SPEC §5.4 bullet 6 are done; a project thread table is a later decision.
- Rounded polygon corners: the ring (T-235; convex corners only, reflex ones stay sharp) and the
  op `rounded_polygon_pocket` (T-236), its roles (T-238: `wall[e]` by the file's edge, `corner[p]`
  by the file's point), and `corner_radius` on a polygon pocket (T-240). Checked 2026-11-23: an
  L-shaped polygon pocket with `corner_radius 3` builds (18 faces) and passes all 36 checks.
- `extrude` is decided (D-015; Nick 2026-11-23: open syntax questions are the supervisor's to
  decide and record). A part with no process starts empty and its first op makes the body:
  `op extrude "body" { plane XY; offset 0; profile ...; height 20 }`, roles `start`, `end`,
  `side[...]`. Tasks, in order: the prism of a straight-sided ring on a plane (ops/extrude.hpp),
  its roles, the statement table, the reader and runner (model/run_extrude.hpp), the build starting
  empty, `cad check` with no process; then profiles with arcs (a prism with cylinder sides), then
  extrude onto a body (union) with the "no process assigned" warning.
  Done: the prism of a polygon on a plane, `extrude_polygon` (T-237), its roles (T-239), the reader of `plane` and `offset` (T-241), the runner `run_extrude` (T-242), and the build starting empty (T-244). Checked 2026-11-23: a part with no process — extrude 100 x 60 x 20, a rounded pocket, two holes — builds (19 faces) and `cad check` runs on it. A part with no process gets no manufacturing checks (T-247, D-016). A failed extrude op is reported by its `ExtrudeError` name (T-246). `cad check` says that no manufacturing checks ran (T-248). Profiles with arcs: the solid over a ring with arcs, `make_ring_prism` (T-249), and its roles, `extrude_ring_roles` (T-251). A rounded rectangle on the extrude's plane: `extrude_rounded_rect` (T-253), and `corner_radius` on a rect extrude (T-255; checked 2026-11-24 end to end with a pocket and holes cut into the rounded plate). The solid for a polygon profile is `extrude_rounded_polygon` (T-256); `corner_radius` on a polygon extrude works (T-257). Found 2026-11-24: a pocket or hole near a rounded outer corner is refused (`recess: placement`), because the placement check bounds an arc edge by its whole circle's box, which reaches a diameter into the plate; fix in two tasks — the true extent of an arc, `arc_extent` (T-258) and recess_check using it (T-259). Fixed: checked 2026-11-24, a plate with corner radius 6 and 5 mm holes at (10, 10) builds (23 faces); all 264 tests pass under debug, asan and release. The slot solid is `extrude_slot` (T-260); the circle's is `make_cylinder_solid` (T-261). Found 2026-11-24 by probing: no recess can be placed on a disc (a cylinder's end face), because the rim's box covers the face; fix T-262 (judge a disc by its circle and skip the boss's own wall). The runner takes a `slot` profile (T-263). The disc placement fix (T-262) and `extrude_circle` (T-264) are merged. Found 2026-11-24: the recess ops look up their access face with a vertex-polygon test too, so a disc is never found (`no_face`) and a round hole's opening is never seen as a hole; fix T-266. T-265 and T-266 are merged. Checked 2026-11-24: a round post (circle profile, diameter 40, height 20) with a 16 mm bore builds end to end (5 faces) and `cad check` runs on it. Next in `check`: the project tap table (D-018; T-267 the `tap` statement, T-268 the report line, then the `tap_size` result in the hole check and `tap` in a process block). The tap table is done (T-267 to T-270). Checked 2026-11-24 with `cad check`: a part listing `tap "M4"` and `tap "M5"` passes its M5 hole and fails an M10x1.25 hole as `tap_size M10x1.25 not in project table`. SPEC §5.4's last bullet (standard thread and drill sizes from a project table) is complete. `contour` is decided (D-019): a through cut around a block, built as the profile's solid; `block_box` (T-271), the roles (T-272) and `read_profile_shape` (T-273) are merged; `profile_solid` (T-274), the runner (T-275) and the error names (T-277) are merged; the build's dispatch and statement table (T-276) too: `op contour` works on main. Checked 2026-11-24, first in a scratch build and then on main: an L-shaped plate (face mill, contour of a 6-point polygon with `corner_radius 2`, a rounded pocket, two tapped holes) builds (26 faces), exports to STEP, and `cad check` runs the corner, reach and thickness rules on the contour's faces without any change — it fails the L's inside corner (`outline.wall[3] & outline.wall[4]: corner_radius 0 < 1.5`), which is right: `corner_radius` rounds only the convex corners of a polygon (made for pockets, T-235), and on an outline the reflex corners are the ones a cutter cannot leave sharp. Next for contours: rounding reflex corners — a ring edge that is a CLOCKWISE arc (ring2's arcs are anticlockwise only), its prism side (a reversed cylinder), and what `corner_radius` means on an outline; needs its own decision and a design note, because the ring is read by the prism, the recess, the boxes, the mesh and the writers. Decided (D-020): on an outline `corner_radius` rounds every corner; a ring arc with t1 < t0 runs clockwise. Done: the ring (T-278), the prism over clockwise arcs (T-279) and `extrude_rounded_polygon` on the new ring (T-280). Checked 2026-11-24 on main: the L-shaped contoured plate with `corner_radius 3` builds (27 faces) and passes all 63 checks; with `corner_radius 2` the inside corner fails only `corner_depth_ratio` (9.5 > 8), as a 2 mm corner 19 mm deep should. Left for contours: `depth` (a step), a contour after pockets and holes. `revolve` is decided (D-021): a stair profile about an axis, a stepped shaft; Done (T-281 to T-286): `make_shaft_solid`, the roles, the stair reader, the runner, the error names and the build's dispatch. Checked 2026-11-25 on main: a four-step grooved shaft with an M3 tapped hole in its end builds (11 faces, `shaft.side[k]`, `shaft.shoulder[k]`, `bore.bore`), exports to STEP and STL, and a slanted profile edge is reported as `op "shaft": op: taper` at the profile statement. Read back 2026-11-25 with Open CASCADE (gmsh): the shaft is 1 solid, 11 faces (5 cylinders, 6 planes), volume 11936.4813 = the exact value; the contoured L plate with every corner rounded is 1 solid, 27 faces (15 planes, 12 cylinders), volume 65714.4779 = the exact value. Left for revolve: tapers and chamfers (cone faces in the mesher, the STEP writer and the checks), hollow profiles (a handle), an axis off the origin, a partial turn, a `turn_2axis` process with its own checks (SPEC §5 later). Cone faces are decided (D-022): frustum walls, each reader taught in its own task. Done: the mesher (T-287) and the STEP writer (T-288; Open CASCADE reads the reference frustum files back with the exact volume). Next: a tapered step in `make_shaft_solid`, `taper` accepted by the stair reader, the checks on cone faces. Tapers and chamfers on turned parts (D-023): the turned solid of cylinder and cone sections (T-289), the profile reader (T-291), the role names (T-292), the error name `no_corner` (T-293) and the switch of `op revolve` to them (T-294) are on main: a revolve profile may have slanted edges. A recess along a turned part's axis may be deeper than the end section: the placement check passes every coaxial wall and shoulder the recess is clear of (T-296, T-297, on main), so a centre hole can run through several sections; one that would break out of the far end is still refused. A recess may be cut in the floor of a round hole, the basis of a counterbore (T-298, on main). Counterbored holes (D-025) are on main: the type is read (T-299), the statements and error names are in (T-301), the cut is `counterbored_hole` (T-300) and `op hole` uses it and names the faces `counterbore`, `seat`, `bore` and `floor` (T-302). A plate with four of them builds, passes `cad check`, and Open CASCADE reads its STEP file back as one solid with the exact volume. Not yet: a check of the counterbore against a screw size. Countersunk holes (D-026) are on main: the countersink on a hole's wall (T-303), reading the type (T-304), the statements and error names (T-305), the cut with its placement test (T-306), `op hole` using it and naming the faces `countersink`, `floor` and `bore` (T-307), and the reach check's rule for cone faces (T-308). A plate with four countersunk holes and a counterbored one builds, passes `cad check` (30 checks), and Open CASCADE reads its STEP file back as one solid with the exact volume. So every hole kind of SPEC §4.1 builds. Not yet: a check of the countersink against a screw size; drill points. Next (D-027): edge references `a & b` (T-309) and a chamfer on a circular rim (T-310), the two halves of a first `op edge_break`. On main a shaft with a chamfer, two tapers, two shoulders and a 22 mm centre hole builds, and Open CASCADE reads its STEP file back as one solid with the exact volume. Before that a supervisor prototype of the whole chain built a shaft with a chamfer, two tapers and two shoulders, and Open CASCADE read its STEP file back as one solid with the exact volume. A recess in an end face bounded by a cone wall is accepted at the narrow end of the cone (T-295); at the wide end it is still refused (`too_close`) until the recess is tested against the cone itself. Reamed holes (T-290, D-024): `type reamed` cuts like a drilled hole; no fit and no reamer table yet. Still refused after T-262: a recess in the floor of an existing hole (a two-op counterbore), which needs its own decision. Then then round profiles (a full circle needs a one-edge ring solid).
- `op edge_break` on a straight edge between two plane faces is decided (D-030) and works on main (T-321 the cut, T-322 the clearance of the wedge, T-323 the runner): `size` is the setback in both faces, the setup must look straight at one of the two faces, the new last face is `<op>.chamfer`. Checked 2026-11-26: a plate 100 x 60 x 20 with a hole and three straight chamfers builds (11 faces), passes its 9 checks, and its STEP file reads back in Open CASCADE as one solid of volume 118648.3555 mm^3, the exact value. Not built: an arc that is not a full circle, a corner where three chamfers meet.
- `op chamfer` is decided (D-033) and works on main (T-330 the runner, T-331 the build): `edge_break`'s cut with no setup — `edge a & b`, `size` — so an upright edge needs no side setup and a part with no process can be chamfered; the face is `<op>.chamfer`. Checked 2026-11-26: a plate with a chamfered hole mouth and upright edge (10 faces, 6 checks pass) and a revolved shaft with a chamfered tip read back in Open CASCADE as one solid each, volumes 118963.4643 and 9658.3030 mm^3, the exact values.
- Still to decide (the supervisor's): `fillet` — it gets a decision before its first task. Decided and under way: `edge_break` on round edges
  (D-027); the edge reference `a & b` parses (T-309) the kernel cuts the chamfer on a round rim (T-310) and tests that the ring it removes is clear of the other faces (T-312; conservative: a coaxial cylinder by its radius and any other face by its box). `resolve_edge` finds the edge two face names stand for (T-311); the runner `run_edge_break` cuts it and names the new face `<op>.chamfer` (T-313); the build runs it (T-314). Checked 2026-11-26 on main: a plate with the mouth of a hole chamfered builds with 9 faces and passes `cad check`, and its STEP file reads back in Open CASCADE as one solid with volume 119053.4643, the exact value; a shaft with three chamfers reads back at 9473.8653, also exact. Limits: full-circle rims between a plane and a coaxial cylinder only; straight edges and fillets are later.
- `op slot` is decided (D-028): a tool path, `start (u, v)`, `end (u, v)`, `width`, `depth`, giving the same body and names as the pocket with the equivalent slot profile. Done: the point reader `op_point` (T-315), the runner `run_slot` (T-316) and the build (T-317): `op slot` works on main. Checked 2026-11-26: a plate with a 60 x 6 slot 8 deep builds (11 faces), passes `cad check` (14 checks), and Open CASCADE reads its STEP file back as one solid with the exact volume 117853.8053. Left: skew slots (`skew`).
- The machine envelope is decided (D-029): `envelope block(x, y, z)` in a rule file or process block, one `machine_envelope` result per setup. Done (T-318..T-320): the check of one setup, `envelope_check` (T-318), the statement reader in `apply_rules` (T-319). `cad check` reports it after the hole results, in setup order (T-320); a plate 100 x 60 x 20 under `envelope block(90, 400, 250)` prints `ok   top: machine_envelope 60 <= 90 (short side)`.
- Assemblies (SPEC §6) are decided as far as the file form (D-031): the statement grammar as it is, `use part <name> from "<path>" [rev "<text>"]`, no `@` token and no range index. Done: the reader of `use` statements, `collect_uses` (T-324). The instance form is D-032 (calls: `at(x, y, z)`, `rotate(Z, 180deg)`); its reader `collect_instances` is done (T-325). `instance_transform` turns them into a transform with exact quarter turns (T-326). The bill of materials is derived from them (T-327). `cad bom FILE.asm` prints it (T-328, T-329; checked 2026-11-26 on an enclosure of two brackets and a lid: `2    bracket  parts/bracket.part  v1.2  left, right`). Mates are decided (D-034: `mate concentric(base.mount[1].bore, lid.hole[1].bore)`, checked against the written positions, no solver) and their reader `collect_mates` is done (T-332). Fasteners are decided (D-035) and their reader `collect_fasteners` is done (T-333). The geometric test behind `mate concentric`, `faces_concentric`, is done (T-334). Fasteners are in the bill, one row per designation and a `4 fasteners of 2 kinds` line (T-335; checked 2026-11-26 with `cad bom`). The test behind `mate coincident`, `faces_coincident`, is done (T-336): face to face within a length tolerance, with `same_way` for two faces that are level but look the same way. The used part files are loaded by `load_used_parts`, with paths taken from the assembly file's directory (T-337, D-036). `check_mate` finds a mate's two faces by name in the placed parts and runs the test of its kind (T-338). `mates_report` writes the `ok` / `FAIL` lines and the count line (T-339, D-037). `place_instances` reads the assembly's units (millimetres when it has none, D-038) and params and places every instance (T-340). `run_asm_check` joins these: an assembly's text in, the exit status and the report out (T-341). `cad check FILE.asm` is in the program (T-343, D-039; checked 2026-11-27 by hand). Next: material and mass in the bill (each loaded part's material, volume and mass are done, T-342; the text with the two columns is done, T-344, D-040; `run_bom` joins them when given a reader, T-346; the `--mass` option's parser is done, T-347; `cad bom --mass` is in the program, T-349, checked 2026-11-27 by hand); the mates a part change breaks are found by `broken_mates` (T-345, D-041) and `mate_impact` gives their lines from an assembly's text, matching the part by path (T-348, T-350, D-042); `cad diff --asm FILE` prints them after the diff (T-351 to T-353, D-043; checked 2026-11-27 by hand: `breaks mate base↔dowel in ia/e.asm`), which is SPEC §6.4 for the plain form — the git driver form has no way to name assemblies yet (open, D-043). Fasteners: designations are read (T-354, D-044), one fastener is checked against its part (T-355, D-045) and reported (T-356); `cad check FILE.asm` runs it for every fastener (T-357; checked 2026-11-27 by hand: a screw into a face the lid does not have is a `FAIL` line and status 1). The git form of `cad diff` takes its assemblies from `CAD_ASM` (D-047; T-362, T-363), so SPEC §6.4 holds for `git diff` too. `asm_step_text` makes the export's STEP text (T-360); `cad export FILE.asm` is T-361. `fillet` is decided (D-048): the kernel step T-364, the runner T-365, the build T-366. Found 2026-11-27: SPEC §4.1.1's "no process assigned" warning for neutral ops in a part with a process is not printed by `cad check` for any op yet. That warning is decided (D-049) and is T-367. Sketches are designed (docs/algorithms/sketch.md, D-050); the first task is T-368. `op fillet` works on main (T-364 to T-366). Checked 2026-11-28 by hand: a block 100 x 60 x 20 with `edge stock.top & stock.side[-Y]`, `radius 5` builds with 7 faces, names the new face `soft.fillet`, a radius of 500 is refused as `too_big` at the radius, and Open CASCADE reads the STEP file back as one solid, 6 planes and 1 cylinder, volume 119463.4954, the exact value (`cad build` prints the mesh's 119460.343). Limits: one straight outside edge between two square plane faces. Sketches (D-050, D-051: a point is written `point a(0, 0)`; D-052 the build's numbers; D-053 the warning): merged — residuals and derivatives (T-368), solver (T-369), degrees of freedom (T-370), the points-and-lines reader (T-371), the constraint reader (T-372), `solve_sketch` (T-373), `sketch` as an op kind (T-374), the runner (T-375), `op sketch` in the build (T-376; checked 2026-11-28 by hand: `cad build` accepts a sketch, reports `distance b c 0` as `op "outline": op: not_positive` at its line, refuses `parallel` as an unknown statement), the closed loop (T-377), the under-constrained warning lines (T-380), printed by `cad check` (T-381; checked 2026-11-28 by hand: `warn op sketch "outline": under-constrained: 1 degree of freedom: d.u` after the chamfer's no-process line, status 0), `profile sketch(<name>)` read as a polygon (T-378). Sketch profiles in pocket and extrude (T-379) and in contour and revolve (T-382) are merged; checked 2026-11-28 by hand with `cad build`: a pocket of a solved 40 x 30 sketch with `corner_radius 4` (15 faces, 110510.5 mm^3, the exact value) and a two-step shaft revolved from a sketch (5 faces, the mesh volume 9660.6 = the exact 9676.1 times the 64-chord factor); the line constraints `parallel`, `perpendicular`, `equal`, `angle` (D-054): T-383 (residuals), T-384 (reader) and T-385 (the build) are merged. The line residuals are merged (T-383). Arcs are decided (D-055: `arc <from> <to> <center>`, an element `e<k>` like a line; its own row, `radius` and `tangent` are rows of existing kinds); merged: T-386 (the `arc` statement), T-387 (the arc's row, `not_a_line`), T-389 (a loop of two points with an arc), T-390 (`sketch_arc` where a profile is read), T-388 (`radius`, `tangent`), T-391 (the build; checked 2026-11-29 by hand: a slot drawn with two arcs, four tangents and a radius is fully constrained in `cad check`, without the radius `under-constrained: 1 degree of freedom: n.v`, and a pocket of it is `profile: sketch_arc` until T-401). The outline of a sketch with arcs is decided (D-056); merged: T-392 (`segment_circle`, `circle_circle`), T-393 (`outline_ring`), T-394 (its crossing test), T-395 (`read_sketch_outline`). Merged: T-396 (`extrude_outline`: make_ring_prism over the ring, roles `side[k]` by the outline's edges; on XZ the u/v swap mirrors, so each arc's turn flips too), T-397 (make_ring_prism takes two edges with an arc: a D shape, a lens; merged). T-398 (`op extrude` using extrude_outline; merged). T-399 (`op contour`: ProfileKind outline; merged), T-400 (`outline_pocket`, a clockwise arc refused as `clockwise_arc`; merged), T-401 (`op pocket` using it; merged). D-056 is complete (2026-11-29; checked by hand with `cad build` and `cad export`: the slot drawn with arcs pocketed 5 deep in a 100 x 60 x 20 block gives 11 faces `win.floor`, `win.wall[1..4]`; a D shape extruded on XZ 4 faces; the slot as a contour 6 faces `outer.wall[1..4]`; Open CASCADE reads each STEP file back as one solid with the exact volume — 114429.2037 (9 planes, 2 cylinders), 6283.1853 (3 planes, 1 cylinder), 22283.1853 (4 planes, 2 cylinders); `corner_radius 2` on the slot is `profile: sketch_arc` and a bump into the pocket `recess: clockwise_arc`, each at its line, status 1). `pattern along_curve` is decided (D-057: `pattern along_curve(sketch(<name>), count: n)`, equal lengths along an open chain or a closed loop); merged: T-403 (`path_points`, geom), T-404 (`sketch_path`), T-405 (`find_op_sketch`), T-406 (`read_along_curve`), T-407 (the hole op). D-057 is complete (2026-11-29; checked by hand with `cad build` and `cad export`: five 6 mm holes along an L-shaped open chain of 120 mm build with 16 faces `h[1..5].bore`/`.floor`, and Open CASCADE reads the STEP file back as one solid of volume 118586.2833, the exact value, with hole centres (10, 10), (40, 10), (70, 10), (90, 20), (90, 50), 30 mm apart along the path; an unknown sketch, `count: 1` and a branching sketch are `pattern: unknown_sketch`, `not_count` and `not_a_path` at the word to fix, status 1). `cad render` is decided (D-058); merged: T-408 (PNG), T-409 (raster), T-410 (views and shading); T-411 (arguments and run); T-412 (the command), T-413 (`draw_outlines`, D-059); checked 2026-11-30 by hand: `cad render examples/bracket.part` writes an 800 x 800 PNG (1.9 MB, stored blocks) that shows the plate, its four holes and the slot pocket from the iso view; a bad size is status 2 with the usage, a missing part file or an unwritable OUT status 1; T-414 (`cad render` outlines); D-060 (`cad render FILE.asm`) and D-061 (deflate for the PNG) decided; merged: T-418 (`deflate_fixed`); T-415 (`render_png`), T-416 (`run_asm_render`); T-422 (raster cracks on shared edges, found by hand in the bracket's top view, D-058 note), T-420 (`zip_deflate`); T-417 (`cad render FILE.asm`; D-060 complete, checked 2026-11-30 by hand: an assembly of two brackets and a lid renders whole, 29 KB PNG, the parts where the assembly puts them, one turned 90 degrees); T-421 (3MF deflated; D-062 complete, checked 2026-11-30 by hand: the bracket's 3MF is 20.8 KB, its model part 98,722 bytes deflated to 20,041, and Python's zipfile reads every entry back with a matching CRC); found while checking: a drilled hole as deep as its plate is refused (`recess: placement`), so through holes need a decision; D-063 (SPEC §3.3.2, removed-face references: T-423 the history, T-424 the line; complete, checked 2026-11-30 by hand with `cad build`: `op "c": op: unknown_face: stock.top was removed by op "top_face"; candidates: top_face.floor`, and `no face named stock.topp` for a typo; mates and fasteners naming a removed face still say only `has no face`); D-064 (SPEC §7.1.1, `cad render --diff`: T-425 the shared fit, T-427 the argument and T-426 `diff_image`, T-428 `run_render_diff` and T-429 `cad render --diff OLD` merged: done); D-065 (through holes, `depth through`: T-431 `find_exit_face`, T-432 `add_through_recess` and T-430 `check_through_recess`, T-436 (build_part compacts the part), T-433 `round_hole_through` and T-434 (`depth through` in run_hole) merged; T-437 written; prototyped in scratch with exact volumes in Open CASCADE; it needs topo::compact, planned since T-055 and merged as T-435, because a through hole leaves a dead face in the part); found 2026-11-30 while checking the through-hole reference: a hole pattern's check results name skipped instances too (`h[3].bore` in `h[1].bore & h[2].bore & h[3].bore & h[4].bore` with `skip [3]`), fixed by T-438 (written); D-066 (STEP import, SPEC §11.2: layers 1 to 3, text to a validated Body, decided from a scratch prototype that read the bracket's export back byte for byte; T-439 `lex_step`, T-440 `step_decode_string` and T-441 `parse_step` merged, T-442 to T-445 written; layer 4, the `import` op and weak names, not yet decided), T-420, T-421 (3MF deflated, D-062); merged T-419 (the PNG compressed), T-419 (the PNG compressed). corner_radius with arcs stays `sketch_arc`; revolve keeps refusing arcs (D-056 point 6). T-402 (names of the two RingError values T-393 adds; merged). The 363 finished task clones in ~/src/.tasks/cad were removed with Nick's permission (2026-11-27), which freed about 10 GB. Export (D-046): a body moved by a transform (T-358) and several solids in one STEP file (T-359), then `cad export FILE.asm`.

## Where things stand (2026-11-15, later)
- **M6 exit reached in the CLI** (T-174): `cad export examples/bracket.part` writes bracket.step, the
  bracket as an AP242 solid (planes, cylinders, lines, circles) with its 23 generative face names in
  the faces' name attribute; -o picks STL, 3MF or OBJ by extension. The STEP writer is T-164 to T-169,
  the command T-170, T-171, T-174. Checked 2026-11-15 with Open CASCADE (gmsh 4.15.2's STEP import):
  one solid, 23 faces (15 planes, 8 cylinders), volume 109667.6284 mm^3, equal to the exact volume of
  SPEC §0's bracket, and it meshes. Not yet checked: that a CAD GUI shows the face names (OCC imports
  sub-shape names only with read.stepcaf.subshapes.name on; gmsh leaves it off).
- Diff levels (SPEC §7.1): source (T-148 to T-152, T-162), identity `cad diff --faces` (T-172, T-173,
  T-175), checks `cad diff --checks` (T-176, T-177), geometry `cad diff --geometry` with volume and
  mass from a table of nominal densities (T-181, T-182).
- `cad names` (T-179, T-180) and `cad explain` (T-183, T-184: creating statement, surface, the check
  results that name a face; what a face absorbed needs history records, later).
- M6 left: `cad mv` (SPEC §3.5; needs a design note: how a rename is recorded in the source), the C API
  (include/cad/cad.h), the DXF writer for 2D profiles.

## Where things stand (2026-11-15)
- M6 `diff` and `check` commands done: `cad diff` (T-162, both forms) and `cad check` (T-159 to T-161,
  T-163); `cad check examples/bracket.part` runs 27 checks, 0 failed.
- STEP AP242 writer (docs/algorithms/step.md): value text T-164, file text T-165, geometry T-166
  merged; T-167 (refusal, vertices, curves, edges), T-168 (faces, shell, solid), T-169 (the whole part
  file) written in that order. `cad export`: T-170 the argument decisions; the command after T-169.
- Not yet checked: a STEP file opened by a real reader (no reader on the build machine).

## Where things stand (2026-11-14)
- **M5 exit reached** (T-147): `cad build examples/bracket.part` (SPEC §0 verbatim) prints
  `bracket: 23 faces, volume 109668.881 mm^3`, `--names` lists the 23 generated names, `-o` writes a
  binary STL. Every task of the chain below passed review; most in one round.
- M6: the source diff is merged up to `run_diff` (T-148 to T-152); the checks are merged up to the hole
  ratios (T-153 to T-158). Left: T-159 to T-161 and the commands T-162 (`cad diff`) and T-163
  (`cad check`).

## Where things stand (2026-11-13)
- Planar booleans (T-113 to T-117), stock, face_mill and the square-cornered pocket (T-121 to T-125),
  names through an op and split names (T-127, T-128), patterns (T-126) and rings (T-129) are merged.
- The rest of the M5 exit is written as tasks, each with its acceptance test checked against a
  reference, in dependency order:
  - recesses (holes and round-cornered pockets inside one face; docs/algorithms/recess.md): T-130
    topology (merged), T-131 geometry, T-132 placement checks, T-133 `rounded_pocket` / `round_hole`;
  - names and threads: T-134 hole types and the metric thread table, T-135 op roles;
  - meshing curved faces: T-137 edge samples, T-138 `mesh_body`;
  - the build: T-136 the face_mill runner and the part state, T-139 pocket, T-140 hole, T-141
    `build_part`;
  - `cad build`: T-142 / T-143 error words, T-144 the error line, T-145 options, names and mesh,
    T-146 `run_build`, T-147 the command, end to end on examples/bracket.part (SPEC §0 verbatim:
    23 named faces, mesh volume 109668.881 mm^3 with arcs as 64-per-turn chords).

- Known limit of phase 1: the planar boolean (face_mill, the square pocket) cannot cut a body that
  already has cylinder faces, so those ops must come before any hole or rounded pocket in a part file.
  The general boolean with cylinders (booleans.md phase 2) lifts it.
- M6 written so far: source diff T-148 to T-152 (docs/algorithms/diff.md); checks T-153 to T-161
  (docs/algorithms/checks.md: rules and tools, inside corners, corner rules, ray cast, thickness,
  hole ratios, run_checks, the report, `run_check`); the commands in app/cad.cpp: T-162 `cad diff`
  (both forms, after T-147) and T-163 `cad check` (after T-161 and T-162), the M6 exit end to end.

## The critical path: the §0 bracket (M5 exit)
"The §0 bracket builds with correct names and volume." What it needs, in order:

1. **Parameters and units** (`model`, SPEC §2.4–2.5)
   - statement values `param x = expr` (D-010, T-106)
   - the parameter table: evaluate `param` statements in file order with `evaluate` (T-097); errors
     for duplicates, unknown names, forward references
   - file units: `units mm` sets the unit of unit-less numbers; lengths converted to the file unit
2. **The op list** (`model`, SPEC §2.7, §4.1)
   - op statements → typed op records (type, name, setup, evaluated arguments); unique op names;
     pattern names `mount[1..4]` expanded (§3.4)
   - process and stock: `process mill_3axis { stock block(x, y, z) }` → the stock body
   - setups: `setup top { access +Z }` → named access directions
3. **Booleans on polyhedra, then with cylinders** (`ops`, SPEC §8; **design note**
   docs/algorithms/booleans.md)
   - planar face–face intersection segments; splitting faces along them; classifying pieces in/out
     (point_in_polygon on faces, ray parity in 3D); assembling the result with the Euler operators
   - then cylinders bounded by circles (holes, pocket corner radii): plane–cylinder intersections
     exist (T-049); faces on cylinders; meshing curved faces
4. **The bracket ops** (`ops`): `face_mill` (subtract a slab from the top of the stock to a depth),
   `pocket` (subtract a prism over an inline profile, with corner radius), `hole` (subtract a
   cylinder; drilled and tapped share geometry; thread data kept as attributes), grid and circular
   patterns
5. **History and names** (`topo` history records, `naming`; SPEC §3, §8.1.2; **design note**
   docs/algorithms/naming.md)
   - each op returns a history record (generated / modified / deleted per output entity)
   - roles per op type (prism: top, bottom, side[k]; pocket: floor, wall[...], corner[...]; hole:
     bore, ...); stock roles; edges and vertices named by their faces
   - splits (§3.2) and merges (§3.3); `cad names`
6. **`cad build`**: file → syntax tree → params → ops → body; exports via `cad export` (STL, 3MF, OBJ)

## M6: checks, diff, export
- `check`: mill_3axis rules (§5.4) as plain-text rule files with thresholds; results name entities
  (§5.5); `cad check`
- `diff`: source-level diff of two syntax trees by op identity (start early: needs only `lang`);
  identity diff (names appeared / disappeared / moved); geometry diff (volume, mass); check diff;
  `cad diff`; git diff driver via `.gitattributes`
- `io`: STEP AP242 writer (**design note**: the entity subset for planar and cylindrical B-rep),
  DXF writer for 2D profiles
- `cli`: `cad build`, `check`, `diff`, `names`, `explain`, `mv`, `export`
- `api`: the C11 API (`include/cad/cad.h`) over build, names, export

## M7: hard features
- sketches and the 2D constraint solver (**design note**), `sketch` module
- fillets and chamfers (**design note**: rolling-ball blends on analytic surfaces)
- assemblies (`.asm`), mates, BOM, fasteners by designation
- three-way merge with the conflict types of §7.2; git merge driver

## M8: beyond
- front end (viewer first, then editing), NURBS, STEP import with weak identity (§3.6), analysis
  (§9: path equivalence, feature recognition, route enumeration), `cad render`

## Parallel tracks kept busy
Two agents run at once. While the critical path waits on a merge, the other agent takes a task from a
track that does not depend on it: `io` readers/writers, `diff` on syntax trees, `check` rule-file
parsing, `geom` intersections still missing, `cli` commands over finished pieces.
