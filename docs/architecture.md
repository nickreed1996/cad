# Architecture

How the backend is divided, what may depend on what, how data flows, and where each part stands.
Rules referenced here are explained in `docs/decisions/`.

## Modules and layer order
All library code lives in `src/cad/<module>/`, in namespace `cad::<module>`. A module may include
its own headers and those of modules with a **strictly lower rank**; never the same rank or higher.
`tests/policy/check_sources.cmake` enforces this table, so change both together.

| Rank | Module | Responsibility | Status |
|---|---|---|---|
| 0 | `core` | Version, assertions, memory arenas, job system (thread pool, deterministic `parallel_for` / `parallel_reduce`), timing | version, chunking (T-006), FunctionRef (T-009), thread pool (T-010), parallel_for and ordered parallel_reduce (T-013), arena (T-019), hash (T-020), CRC-32 (T-092), timing (T-024), bench measure (T-025), benchmark program (T-027, bench/) |
| 1 | `math` | `Vec3`, `Point3`, transforms, intervals, robust (adaptive exact) predicates, small dense and sparse linear algebra, polynomial roots | Vec3/Point3 (T-001), scalar (T-002), Vec2/Point2 (T-003), Mat3 (T-004), EFT (T-005), expansions (T-007), orient2d (T-008), transform (T-011), segment intersection (T-015), intervals (T-014), orient3d (T-016), quadratic roots (T-021), dense solver (T-022), bounding box Box3 (T-051), polynomial roots of degree <= 4 in an interval (T-059), simple-polygon test (T-076), point in polygon (T-098), polygon-with-holes layout check (T-100), polygon with holes split by segments (T-110) |
| 1 | `lang` | Lexer, parser, canonical formatter and syntax tree for `.part` / `.asm` files (SPEC §2; grammar in docs/lang/grammar.md) | lexer (T-012), syntax tree and to_sexpr (T-017), expression parser (T-018), statement parser (T-023), expression formatter (T-026), expression size limit (T-028), statement end positions (T-029), file formatter (T-031), comments in the formatter (T-032; rule 1a refined T-047), canonical form documented with checked examples (T-048), statement values `param x = expr` (T-106, D-010), the list expression `[2, 5]` (T-223) |
| 2 | `geom` | Curves (line, circle, ellipse; NURBS later), surfaces (plane, cylinder, cone, sphere, torus; NURBS later): evaluation, derivatives, projection, intersections | plane (T-030), line and line-plane intersection (T-033), circle (T-034), ellipse without projection (T-046), cylinder (T-035), line-cylinder intersection (T-036; closest-approach form T-038, D-008), sphere (T-037), torus (T-045), cone (T-050), line-sphere intersection (T-039), plane-plane intersection (T-040), plane-sphere intersection (T-041), circle-plane intersection (T-044), plane-cylinder intersection (T-049), line-cone intersection (T-052), bounding boxes of segment, circle, ellipse, sphere, torus (T-053), closest point on an ellipse (T-057), line-torus intersection (T-064), rounded-rectangle and circle rings (T-129), the slot ring (T-210), the polygon ring (T-217), rounded polygon ring (T-235) |
| 3 | `sketch` | 2D sketch geometry and the constraint solver (SPEC §4.2) | not started |
| 3 | `topo` | B-rep: bodies, shells, faces, loops, edges, vertices, by handle; validity checks; Euler operators; history records (D-003) | typed handles (T-054), entity records and Body with add/at/in_range (T-055), validity checker T1 handle check (T-056), T2 ring and T3 chain (T-060), T4 partner and T5 manifold (T-061), T6 owner (T-063), T7 connected (T-066), T8 euler (T-068), geometric checks G4 kinds and G1 range (T-071), G2 ends (T-072), G3 on face (T-074), geometry lookup by reference (T-058), Euler operators mvfs and mev (T-062), mef (T-065), semv (T-067), kemr (T-069), kfmrh (T-070), kev (T-079), kef (T-082), jekv (T-085), mfkrh (T-088), mekr (T-090), kvfs (T-094), polyhedron volume (T-077), body from rings of vertex indices (T-108) |
| 4 | `naming` | Generative names from operation history: roles, splits, merges, patterns (SPEC §3) | design note docs/algorithms/naming.md; names carried through an op and face adjacency (T-127), split pieces named by gained neighbours (T-128) |
| 4 | `mesh` | Tessellation of B-rep for display and STL/3MF; triangle meshes for the boolean tests (rank 4 since D-011) | ear-clipping triangulation of a simple polygon (T-080), triangle mesh of a polyhedral body (T-081), mesh volume and closed-mesh check (T-083), ear clipping of bridged-hole rings (T-087), hole bridging (T-089), faces with holes (T-091), point in closed mesh (T-109), triangle-to-face and point-to-vertex maps (T-112), edge sampling (T-137), mesh of bodies with recess walls (T-138), ray casting (T-156), part mesh moved from cli (T-189) |
| 5 | `ops` | Modeling operations: extrude, revolve, pocket, hole, face mill, booleans, fillets, chamfers, patterns | prism topology from the Euler operators (T-073), make_prism with input checks, planes and lines (T-075), self-crossing base rejected (T-078), through-hole topology (T-096), plate hole checks (T-101), make_plate: prism with through holes (T-103), boolean step 1: edge-face crossings (T-113), step 2: face-pair segments (T-114), step 3: faces cut into pieces (T-115), step 4: pieces classified in/out (T-116), steps 5-6: boolean_op selection and rebuild (T-117), stock block and face roles (T-121), face_mill (T-123), pocket with square corners (T-125), recess topology (T-130), recess geometry (T-131), recess placement checks (T-132), rounded pocket and round hole (T-133), op face roles (T-135), error names (T-143), slot pocket op (T-212), slot face roles (T-213), polygon pocket op (T-220), polygon face roles (T-221), rounded_polygon_pocket (T-236), extrude_polygon (T-237; D-015), rounded_polygon_roles (T-238), extrude roles (T-239) `make_ring_prism` (T-249): the solid over a ring of lines and arcs on any plane — plane ends, a plane side per line, a cylinder side per arc (3 or more ring edges). |
| 6 | `model` | Part/assembly model: syntax tree → operation graph → incremental build; parameters and units | expression evaluation with units and dimensions (T-097), parameter table (T-107), file units and lengths in mm (T-111), op statements: kinds, names, pattern ranges (T-118), process and block stock size (T-119), setups and access directions (T-120), op setup reference and length arguments (T-122), inline rect profile (T-124), grid pattern (T-126), hole types and the metric thread table (T-134), part state and the face_mill runner (T-136), pocket runner (T-139), hole runner (T-140), build_part (T-141), error names (T-142), material densities (T-181), build error report moved from cli (T-189), inline circle profile (T-206), round pocket from a circle profile (T-207), the inline slot profile reader (T-211), slot pocket from a slot profile (T-214), circular pattern reader (T-216), hole op with a circular pattern (T-218), the inline polygon profile reader (T-219), pocket op with a polygon profile (T-222), the skip statement reader (T-224), the statements each op kind takes (T-225), unknown op statements refused by the build (T-227), hole op with skip (T-226), the points pattern reader (T-228), the statements the part and its process and setup blocks take (T-229), hole op with the points pattern (T-230), unknown part-level statements refused by the build (T-231), corner_radius on a polygon pocket (T-240), read_plane for extrude (T-241) `run_extrude` (T-242): the runner of `op extrude` — plane, rect or polygon profile, height; names `<op>.end`, `<op>.start`, `<op>.side[...]`; refuses a part that already has a body. `build_part` builds a part with no process whose first op is `extrude` (T-244; D-015): no stock, the extrude makes the body; `op_takes` lists extrude's statements. The build error line names an extrude op's `ExtrudeError` (T-246). |
| 7 | `check` | Design rules and manufacturing checks (SPEC §5) | design note docs/algorithms/checks.md; rule sets from tool and rule statements (T-153), inside corners (T-154), check results and corner rules (T-155), wall and floor thickness (T-157), hole depth ratios (T-158), run_checks (T-159), report text (T-160), round pocket walls in the corner rules (T-208) and the wall thickness check (T-209), slot ends in the wall thickness check (T-215), the reachability check reach_results (T-232), run by run_checks with each face's setup direction (T-233), the built-in drill size table standard_drill (T-234) `hole_results` adds a `drill_size` result per drilled hole (T-243): diameter against `standard_drill`. The report prints a `drill_size` result as `=` / `!=` with six decimals (T-245). `run_checks` runs nothing on a part with no process and says so in `ChecksRun::has_process` (T-247; D-016). `cad check` prints "no process: manufacturing checks not run" for such a part (T-248). |
| 7 | `diff` | Semantic diff and three-way merge (SPEC §7) | design note docs/algorithms/diff.md; canonical statement text (T-148), statement keys (T-149), tree diff (T-150), text form (T-151), identity diff (T-172), identity text (T-173), recorded renames for the face and check levels (T-186), renames in the source diff (T-185), three-way merge design note docs/algorithms/merge.md, order of a merged block (T-195), equal statements and block matching (T-196), merge plan and conflicts of three trees (T-197), merged text from whole lines (T-198), conflict report lines (T-199), possible rename hints (T-203); cad diff decisions in cli (T-152) |
| 7 | `io` | STEP AP242, STL, 3MF, DXF readers and writers (SPEC §11) | STEP design note docs/algorithms/step.md; binary STL writer (T-084), ASCII STL writer (T-086), stored-entry ZIP writer (T-093), 3MF writer (T-095), binary STL reader (T-099), OBJ writer (T-102), ASCII STL reader (T-104), OBJ reader (T-105), STEP design note docs/algorithms/step.md, STEP value text (T-164), STEP instances and file text (T-165), STEP geometry instances (T-166), STEP refusal, vertices, curves and edges (T-167), STEP faces, shell and solid (T-168), the whole AP242 part file (T-169), DXF design note docs/algorithms/dxf.md, DXF R12 writer (T-191), DXF profile of a planar face (T-192) |
| 8 | `api` | C11 API over everything below (`include/cad/cad.h`) (D-002) | design note docs/algorithms/c_api.md; build a part from text, name, face names, volume, export to caller memory as STEP, STL, 3MF or OBJ (T-190) |
| 9 | `cli` | The `cad` command-line tool (SPEC §10) | cad fmt core: format_source and parse_fmt_args (T-042), the cad program with fmt (T-043, app/cad.cpp), cad diff decisions: parse_diff_args and run_diff (T-152), --faces identity level (T-175), check results diff (T-176), --checks level (T-177), --geometry level (T-182), cad names decisions (T-179), the cad names command (T-180), cad explain decisions (T-183), the cad explain command (T-184), cad build error line (T-144), options, names, summary and mesh (T-145), run_build (T-146), the cad build command (T-147), the cad diff command (T-162) with --faces and --checks (T-178), cad check decisions: parse_check_args and run_check (T-161), the cad check command (T-163), cad export arguments (T-170), run_export (T-171), the cad export command (T-174), cad mv decisions: parse_mv_args and rename_op (T-187), the cad mv command (T-188), DXF text of a named face: dxf_export (T-193), cad export --face NAME to .dxf (T-194), cad merge decisions: parse_merge_args and merge_sources (T-200), semantic conflicts of a merge (T-201), the cad merge command (T-202), possible renames in cad diff (T-204), cad merge -p PATH (T-205) |

`lang` sits low on purpose: parsing and formatting part files needs no geometry, so it can be built
and tested in parallel with the kernel.

## Data flow
```
.part text ──lang──▶ syntax tree ──model──▶ operation graph
                                               │  (incremental, parallel where independent)
                                               ▼
                       ops (using geom, topo, sketch) ──▶ B-rep + history records
                                                              │
                                     naming ◀─────────────────┘
                                        │
                     named B-rep ──▶ check (rules) / diff (versions) / mesh (display) / io (export)
```

## Cross-cutting design
- **Reproducibility** (D-004): fixed formulas, fixed chunking, ordered reductions, stable output
  order. Thread count never changes a result.
- **Memory**: entities in contiguous arrays referenced by 32-bit handles (D-002). Short-lived scratch
  memory from per-thread arenas (planned, `core`).
- **Tolerances**: always passed explicitly; project values come from the part file (SPEC §8.5).
- **Errors**: returned as values; operations that fail report which named entity and why, so the
  message can be shown to a person and acted on.
- **History**: every `ops` function returns a history record alongside its result; `naming` is the
  only consumer that turns it into names (D-003).

## Milestones
See SPEC §13, and docs/roadmap.md for the plan through the rest of the SPEC.
- **M1 (math and core): exit criteria met 2026-11-09.** Bit-identical parallel results at 1, 2, 4
  and 8 threads (tests/unit/core/parallel_test.cpp); every non-pending test passes under the tsan
  preset; first benchmark baseline in bench/baselines/. Sparse linear algebra is deferred until a
  profile asks for it (T-022).
- **M4 (language): exit criteria met 2026-11-10.** lexer, syntax tree, expression and statement parsers,
  the file formatter with comments, and `cad fmt` (app/cad.cpp) are done. Fuzzing (ctest lang_fuzz,
  2026-11-10): 50,000 random, mutated and generated inputs plus nesting to depth 100,000 under
  ASan/UBSan, no crash, every parsed input round-trips; statement and expression nesting are limited
  with a diagnostic. The canonical form is documented in docs/lang/grammar.md (T-048), and every
  example there is checked by ctest docs_grammar_examples (```part blocks pass `cad fmt --check`).
  Parameters and units belong to `model`.
- **M3 (topology and naming), started 2026-11-10:** the B-rep layout and handle rules are decided in
  D-009; validity checks and Euler operators are specified in
  docs/algorithms/brep-validity-and-euler.md. Tasks follow that note: handles, the Body records,
  the checker, then the Euler operators one or two at a time.
- Next focus: finish M2 (bounding boxes, remaining intersections) alongside M3.
