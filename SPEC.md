# CAD Suite Specification — v0.1 (Draft)

> Working title and CLI name are placeholders: the tool is called `cad`, part files use `.part`,
> assembly files use `.asm`. Everything marked **(non-normative)** is illustrative and may change.

**Status:** Draft for discussion · **Scope:** 3D mechanical parts and assemblies · **Date:** 2026-11-08

**Constraints:** zero third-party dependencies; C++20 core with a C11 API; parallel but bit-for-bit
reproducible. Reasons are in `docs/decisions/` (D-001 to D-006).

Requirement keywords: **MUST** = required for conformance, **SHOULD** = expected unless there is a
documented reason not to, **MAY** = optional.

---

## 0. Core thesis

1. **Identity first.** Every entity — operation, sketch element, generated face/edge/vertex, assembly
   instance — has a deterministic, human-readable name derived from *what created it*
   (`cable_slot.floor`, `mount[3].bore`). The topological naming problem in CAD and the
   "identity = path + line text" problem in git are the same problem. Both are solved by deliberate,
   richer enumeration of identity, not by heuristics after the fact.
2. **The source is a readable recipe; geometry is a build artifact.** A part file is an ordered,
   declarative list of operations that reads top to bottom like a process sheet. B-rep and meshes are
   cached outputs, the way a compiled binary is to source code.
3. **Version control operates on entities, not lines.** Diff and merge are defined over the identity
   graph. Storage and transport are pluggable: git is the first backend, but the semantics don't depend
   on it.
4. **Two layers of truth: geometry (what) and intent (how).** Two versions can be geometrically
   identical but built differently, or built the same way with different geometry. Tools report both.
5. **Designed for manufacture.** A part declares the process it is meant to be made by. Operations can
   express that process directly (`pocket`, `hole tapped M5`, setups with access direction), and
   manufacturability is checked against it.
6. **Human-centric, AI-legible, AI-optional.** Everything is readable and explainable by a person. The
   same properties make it easy for an AI to read and edit, but no feature requires AI.
7. **Owned end to end, fast, and open to modification.** No third-party code: the geometry kernel,
   solvers, parsers and test harness are written here in C/C++ and documented so that anyone can hand
   the repository to their own AI and change it. Speed comes from data layout and deterministic
   parallelism across all cores (D-001, D-004).

### Worked example (non-normative)

```
part "bracket" {
  units mm
  material "6061-T6"
  process mill_3axis { stock block(100, 60, 20) }

  setup top { access +Z }

  op face_mill "top_face"   { setup top; depth 1 }
  op pocket    "cable_slot" {
    setup top
    profile rect(center: (50, 30), size: (40, 12))
    depth 8
    corner_radius 3        # >= 6mm endmill radius; checked by mill_3axis rules
  }
  op hole "mount[1..4]" {
    setup top
    type tapped M5x0.8; depth 10
    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))
  }
}
```

Hand trace: the stock is 20 tall; `top_face` removes 1, so `top_face.floor` is at Z=19. `cable_slot`
cuts 8 down from there, so `cable_slot.floor` is at Z=11, leaving 11 mm of material underneath.
`mount[1..4]` are at (10,10), (90,10), (10,50), (90,50) (row-major from the origin, see §3.4).

Changing the pocket depth from 8 to 10 produces a semantic diff (non-normative):

```
~ op pocket "cable_slot": depth 8 → 10
    cable_slot.floor              moved −2.0 Z
    cable_slot.wall[*]            height 8.0 → 10.0
    min wall under cable_slot.floor: 11.0 → 9.0   (mill_3axis.min_wall ≥ 2.0 ✓)
```

---

## 1. Vision, principles, non-goals

**Purpose.** A parametric mechanical CAD suite whose files a person can read, review and reason about
as easily as source code, with version control and manufacturing intent built into the data model
rather than added later.

**Principles**
- P1. The file says *what was made and how*, in that order, without needing the app to interpret it.
- P2. Every entity can answer "who made you?" (`cad explain <name>`).
- P3. Same input + same toolchain version → same names, same geometry (within tolerance), same checks.
- P4. Every change is reviewable as a meaningful diff before it is accepted.
- P5. The GUI is one way to edit the source, never a separate source of truth.

**Non-goals (v1)**
- CAM toolpath generation and G-code output. Manufacturing *intent* is modeled; toolpaths are not.
- Photorealistic rendering, surfacing for Class-A automotive work, FEA/CFD solvers.
- A general-purpose programming language. Scripting exists (§10), but part files are not programs.
- Requiring AI or a network connection for any core function.

**Open questions**
- Product name, file extensions, license model (open source core? which license?).

---

## 2. Source format

**Purpose.** Define the text format of `.part` and `.asm` files.

**Requirements**
- 2.1 MUST be UTF-8 plain text with a formal grammar published in this spec.
- 2.2 MUST be declarative: an ordered list of operations with parameters. No unbounded loops, recursion
  or user-defined functions. Repetition is expressed with patterns (§4.4).
- 2.3 MUST have exactly one canonical formatting. `cad fmt` rewrites any valid file to it, and all tools
  write canonical output, so diffs contain only meaningful changes.
- 2.4 MUST declare units at file level. Numeric literals MAY carry units (`10mm`, `0.5in`, `30deg`);
  mixing units is converted explicitly and shown in diffs.
- 2.5 MUST support named parameters (`param wall = 2mm`) and arithmetic expressions over parameters.
  Expressions MUST NOT reference measured geometry in v1, which keeps the dependency graph acyclic and
  easy to read.
- 2.6 Comments MUST be preserved through every tool round-trip, including GUI edits. Comments are where
  designers record intent ("clears the M5 SHCS head").
- 2.7 Operation names MUST be unique within a part and are the operation's identity (§3).
- 2.8 SHOULD keep one statement per line for anything a reviewer would want to see change on its own.
- 2.9 SHOULD avoid opaque values in the file: no UUIDs, hashes or base64 in the human-edited source.
  Machine bookkeeping, if any is needed, lives in a separate sidecar file (see open questions).

**MVP:** grammar, parser, `cad fmt`, params, units (mm/in/deg), comments preserved.

**Decision (2026-11-08):** brace-delimited syntax, as in the worked example.

**Open questions**
- Is a sidecar file needed for anything (e.g. rename history), or can the version history carry it all?

---

## 3. Identity and naming model

**Purpose.** Give every entity a stable, readable, deterministic name. This is the foundation of
version control, references between operations, mates, rules and diffs.

### 3.1 Name structure

A full name is a path: `<op>.<role>[<qualifier>]`, for example:

| Entity | Example name | Derived from |
|---|---|---|
| Operation | `cable_slot` | user-given op name |
| Generated face | `cable_slot.floor` | op + role defined by the op type |
| Face from a profile edge | `cable_slot.wall[+X]` | op + role + profile element |
| Corner blend | `cable_slot.corner[+X+Y]` | op + role + the two profile elements it joins |
| Pattern instance | `mount[3].bore` | op + pattern index (§3.4) + role |
| Stock face | `stock.bottom` | process stock + role |
| Edge | `cable_slot.floor & cable_slot.wall[+X]` | the two faces it separates |
| Vertex | `{a, b, c}` | the faces meeting there |

**Requirements**
- 3.1.1 Every operation type MUST document the roles of every face it can generate (e.g. `pocket`
  generates `floor`, `wall[...]`, `corner[...]`). This table is part of the operation's specification.
- 3.1.2 Edges and vertices MUST be named by their adjacent faces, so they never need numbering of their
  own.
- 3.1.3 Name derivation MUST NOT depend on kernel-internal indices, memory order or float noise.

### 3.2 Splits

When a later operation cuts a face into several pieces, each piece needs its own name.

- 3.2.1 A fragment's canonical identity MUST be its parent name plus the set of entities that bound it
  and that did not bound the parent, e.g. `top_face.floor{cable_slot.wall[-X]}`. This doesn't depend on
  the order fragments are produced in.
- 3.2.2 Tools MUST also give a short display alias (`top_face.floor/1`, `/2`…) ordered by a documented
  deterministic key (initial proposal: fragment centroid, sorted by the parent face's U then V
  parameter). Aliases are for display only; references in files MUST store the canonical form, or a form
  that resolves to exactly one canonical form.
- 3.2.3 A reference to an unsplit name that has since been split MUST be a build error listing the
  fragments. It MUST NOT silently pick one.

### 3.3 Merges and deletions

- 3.3.1 When faces fuse (e.g. coplanar faces after a boolean), the result MUST keep the name of the face
  from the earliest operation and record the others as `absorbed` (visible in `cad explain`).
- 3.3.2 A reference to a face that no longer exists MUST be a build error naming the operation that
  removed it and suggesting candidates (faces with the same role, nearby geometry).

### 3.4 Patterns

- 3.4.1 Pattern instances MUST be indexed from 1 in a documented order per pattern type. `grid`:
  row-major starting at the origin, X then Y. `circular`: counter-clockwise from the start angle about
  the axis.
- 3.4.2 Removing or skipping an instance (`skip [2]`) MUST NOT renumber the others.

### 3.5 Renames

- 3.5.1 Renaming an operation MUST be an explicit action (`cad mv cable_slot wire_slot` or the GUI
  equivalent). It updates every reference in the project and is recorded so diffs and merges show a
  rename rather than delete + add.
- 3.5.2 A rename found by a diff without that record SHOULD be offered as "possible rename" (same type,
  same parameters), but MUST NOT be assumed.

### 3.6 Fallback matching

- 3.6.1 Geometry with no generative history (imported STEP, §11) gets names from a geometric signature
  (surface type, area, centroid, normal, adjacency), marked as *weak identity* in all tool output.
- 3.6.2 Weak identities MUST never be silently re-bound after a change. A changed import produces a
  rebinding report for the user to accept.

**MVP:** 3.1 through 3.4 for the MVP operation set. Renames (3.5) as a CLI command. Fallback (3.6) can be
a stub.

**Open questions**
- Is the bounding-set rule (3.2.1) stable enough when a split piece changes which faces bound it? Needs
  adversarial test cases (fillets that run across splits, shelling).
- How should names read when an op generates freeform faces with no obvious role (lofts, sweeps)?
- Edge names by face pairs are ambiguous when two faces meet along more than one edge. Proposal: add a
  disambiguating qualifier using 3.2.2's ordering.

---

## 4. Operation model

**Purpose.** Define the operations a part is built from.

### 4.1 Two kinds of operations
- **Process-native ops** describe how the feature is made: `face_mill`, `pocket`, `contour`, `slot`,
  `hole` (drilled / tapped / reamed / counterbored / countersunk), `edge_break`. They carry
  manufacturing parameters (setup, tool assumptions, thread spec) and the process rules check them.
- **Process-neutral ops** describe shape only: `extrude`, `revolve`, `sweep`, `loft`, `shell`, `fillet`,
  `chamfer`, `boolean`, `mirror`.

**Requirements**
- 4.1.1 A part MAY mix both kinds. Neutral ops in a part with a declared process MUST appear in
  `cad check` as "no process assigned" (a warning, not an error), so intent gaps are visible.
- 4.1.2 Each op type MUST specify: parameters (with units and defaults), required references, generated
  roles (§3.1.1), and which processes it is native to.

### 4.2 Sketches
- 4.2.1 Sketches are named ops. Their elements have user-given or deterministic names (`e1`, `e2`… in
  file order).
- 4.2.2 Constraints MUST be written out explicitly (`coincident`, `tangent`, `distance 10mm`, …). The
  solved positions are build output, not source.
- 4.2.3 The constraint solver MUST be deterministic. An under-constrained sketch SHOULD warn and list its
  degrees of freedom.
- 4.2.4 Simple profiles (`rect`, `circle`, `slot`, `polygon`) MAY be written inline without a sketch, as
  in the worked example.

### 4.3 Setups
- 4.3.1 A setup names a workholding orientation, with at least an access direction (`access +Z`).
- 4.3.2 Process-native subtractive ops MUST name their setup, which lets the tool check that the feature
  is reachable from that direction.

### 4.4 Patterns
- `grid`, `circular`, `along_curve`, and an explicit list of points. Pattern rules follow §3.4.

**MVP:** `face_mill`, `pocket` (inline profile or sketch), `hole` (drilled, tapped), `contour`,
`edge_break`, `extrude`, `revolve`, `fillet`, `chamfer`; grid and circular patterns; sketches with basic
constraints.

**Open questions**
- Additive processes (FDM, casting) and forming (sheet metal) have different native verbs. How much of
  the op model is shared?

---

## 5. Manufacturing intent

**Purpose.** Let a part declare how it is meant to be made, and check the design against that.

**Requirements**
- 5.1 A part MUST be able to declare zero or more target processes. With none, only geometric checks run.
- 5.2 A process declaration MUST be able to give stock (shape, size, material) and assumptions (tool
  library, machine envelope, minimum tool diameter).
- 5.3 Design-for-manufacturing rules MUST live in plain-text rule files (like KiCad's `.kicad_dru`),
  versioned with the project, and overridable per project or per part.
- 5.4 Initial `mill_3axis` rule set, each with a configurable threshold:
  - internal corner radius ≥ smallest tool radius that can reach it
  - pocket depth / corner radius ≤ tool reach ratio
  - every face of a subtractive op is reachable from its setup's access direction (no undercuts)
  - minimum wall and floor thickness
  - hole depth ≤ N × diameter for drilled holes; thread depth within the tap's limits
  - standard thread and drill sizes only (from a project table)
- 5.5 Every check result MUST name the entities involved (`cable_slot.corner[+X+Y]: radius 3.0 < 3.175
  required by tool "1/4in endmill"`).
- 5.6 Check results MUST be part of the diff output when they change (§7).

**MVP:** `mill_3axis` with the rules in 5.4, stock as a block, a simple tool table.

**Later:** lathe (`turn_2axis`), sheet metal, FDM, multi-process parts (e.g. turned then milled).

**Open questions**
- Should a part support "made by A *or* B" (alternate processes) in v1, or only one at a time?

---

## 6. Assemblies

**Purpose.** Combine parts into assemblies whose structure, mates and bill of materials are readable
and versionable.

**Requirements**
- 6.1 An `.asm` file MUST list part references (path + optional pinned revision), named instances, and
  mates.
- 6.2 Mates MUST reference generative names: `mate concentric(base.mount[1].bore, lid.hole[1].bore)`.
- 6.3 The bill of materials MUST be derived from the source (instances + part metadata), never edited by
  hand.
- 6.4 A part change that breaks a mate reference MUST be reported in the part's diff as a downstream
  impact (`breaks mate base↔lid in enclosure.asm`).
- 6.5 Purchased parts (fasteners etc.) SHOULD be expressible by standard designation (`ISO 4762 M5x12`)
  without modeling them by hand.

Example (non-normative):

```
assembly "enclosure" {
  use part "bracket" from "parts/bracket.part" @ v1.2
  instance bracket "left"  at (0, 0, 0)
  instance bracket "right" at (200, 0, 0) rotate z 180deg
  fastener "ISO 4762 M5x12" "screw[1..4]" into left.mount[1..4]
}
```

**MVP:** none (milestone M3).

---

## 7. Version control semantics

**Purpose.** Define what "what changed" and "combine two changes" mean, independent of where the
history is stored.

### 7.1 Diff levels
A diff between two versions MUST be able to report each level separately:

| Level | Answers | Example |
|---|---|---|
| Source | Which ops/params changed? | `~ cable_slot.depth 8 → 10` |
| Identity | Which named entities appeared, disappeared, moved, split? | `cable_slot.floor moved −2.0 Z` |
| Geometry | How did the solid change? | volume −945 mm³; mass −2.55 g; added/removed regions highlighted |
| Checks | Which rule results changed? | `min wall 11.0 → 9.0 ✓` |
| Downstream | What depends on this? | `breaks mate base↔lid` |

- 7.1.1 Geometry diffs MUST be viewable in 3D: removed material, added material and unchanged material
  shown distinctly.
- 7.1.2 The tool MUST detect and report "geometry identical, recipe changed" and "recipe identical,
  geometry changed" (e.g. after a kernel upgrade).

### 7.2 Merge
- 7.2.1 Three-way merge MUST operate on the op list and parameters, using op names as identity.
- 7.2.2 Conflict types, each reported by entity name:
  - *Parameter conflict*: both sides changed the same parameter differently.
  - *Structural conflict*: one side deletes or renames an op the other side references or edits.
  - *Order conflict*: both sides insert ops at the same point and the order changes the result.
  - *Semantic conflict*: the merged source is valid but fails to build, or fails checks that both
    parents passed. Merge MUST build the result to detect this.
- 7.2.3 Changes that don't overlap MUST merge automatically, even when they are on adjacent lines.

### 7.3 History model
- 7.3.1 Branches represent design variants; tags represent released revisions. A revision tag SHOULD
  carry a part number / revision letter that the BOM uses.
- 7.3.2 The semantics in 7.1–7.2 MUST be defined over pairs/triples of source trees, so any storage
  backend can provide them.

### 7.4 Storage backends
- 7.4.1 **Git (first backend):** projects are ordinary git repos. `cad` installs a git diff driver and
  merge driver via `.gitattributes`, so `git diff` and `git merge` use the semantic engine. Build caches
  are not committed; imported binaries (STEP) use Git LFS.
- 7.4.2 A native backend MAY come later if git proves limiting (e.g. for real-time collaboration or
  rename tracking). It MUST keep the 7.1–7.2 semantics.

**MVP:** source + identity + check diff levels in the CLI, git diff driver. Geometry diff as volume and
mass numbers.

**Later:** merge driver (M3), 3D visual diff (M2), native backend (if needed).

**Open questions**
- Does git's lack of first-class renames (only guessed from similarity) cause real problems once §3.5
  records renames in-project, or is it a non-issue?
- Locking for teams that don't want to merge CAD at all: support it, or deliberately not?

---

## 8. Geometry kernel and build

**Purpose.** Turn source into B-rep geometry reproducibly and fast, with a kernel written in this
project (docs/decisions/D-003).

**Requirements**
- 8.1 The kernel is written here in C++20 with no third-party code (D-001, D-003). OpenCASCADE,
  Parasolid, ACIS and others are prior art to learn from, not dependencies.
- 8.1.1 **Analytic surfaces first.** The MVP kernel supports planes, cylinders, cones, spheres and tori,
  bounded by lines, circles, ellipses and the intersection curves of those surfaces. This covers the
  large majority of 3-axis machined parts, and their pairwise intersections are closed-form or
  well-conditioned, which makes booleans tractable. NURBS come later; no MVP feature may need them.
- 8.1.2 **Naming is native.** Every kernel operation MUST return, with its result, a history record:
  for each output face, edge and vertex, the input entity or profile element that generated or
  modified it, and which inputs were deleted. §3 names are built from this record, never
  reconstructed afterwards.
- 8.1.3 **Robust predicates.** Orientation, side-of and in-circle tests MUST use adaptive exact
  arithmetic (Shewchuk-style), written here, so topological decisions don't flip on rounding.
- 8.1.4 **Explicit tolerances.** No hidden global epsilon: every function that compares geometry takes
  its tolerance as a parameter, sourced from project settings (8.5).
- 8.2 The project MUST record the `cad` version that built it (the kernel is part of it). Builds with a
  different version MUST warn, and `cad diff --rebuild` MUST show any geometry differences it causes.
- 8.3 Builds MUST be deterministic (P3), including parallel builds: results MUST NOT depend on thread
  count or scheduling (D-004). Golden-file tests MUST cover names and geometry for every op type.
- 8.4 Builds SHOULD be incremental: an op is rebuilt only when it or something upstream changed, keyed
  by a hash of its inputs. Independent ops, faces and checks SHOULD build in parallel. The cache is
  disposable.
- 8.5 Tolerances (linear and angular) MUST be explicit project settings, used both for modeling and for
  "geometry identical" comparisons.
- 8.6 Performance: hot data in contiguous arrays (structure-of-arrays where it pays), entities
  referenced by integer handles rather than pointers (D-002), and a benchmark suite with recorded
  baselines so regressions are caught (D-005).

**Hardest parts, in order of risk:** surface–surface intersection (especially torus–cylinder), B-rep
booleans, fillets and blends, the 2D constraint solver. Each gets a design note in `docs/algorithms/`
before implementation.

**Open questions**
- When NURBS arrive: subdivision, marching, or algebraic methods for their intersections?
- Bit-identical results across platforms need our own transcendental functions (sin, cos, atan2).
  Worth it, and when? (D-004)

---

## 9. Analysis (later phase)

**Purpose.** Answer the "how many ways" questions: different construction paths to the same part, and
different ways to manufacture it.

- 9.1 **Construction-path equivalence.** Given two recipes, decide whether they produce the same
  geometry within tolerance (§8.5). Given one, propose equivalent recipes (e.g. a pocket vs. an
  extrude-cut with the same result) and report their trade-offs (fewer ops, sturdier references, more
  process-native ops).
- 9.2 **Feature recognition.** Given a B-rep (including imported STEP), recognise process-native
  features (pockets, holes, slots) and turn them into a recipe. This upgrades weak identities (§3.6) to
  generative ones.
- 9.3 **Manufacturing-route enumeration.** For a part and a process, enumerate feasible setups, assign
  features to setups, and order them, with accessibility pruning. Rank by setup count, tool changes, and
  other measurable cost proxies. This is classic computer-aided process planning (CAPP); STEP AP224
  machining features are useful prior art.
- 9.4 Results MUST be expressed in the same readable source format, so an alternative recipe can be
  diffed against the original like any other change.

**Open questions**
- How big is the search space for realistic parts, and what pruning keeps it tractable? Early research
  spike recommended before committing to a milestone.

---

## 10. Tooling

**CLI** (MUST, MVP unless marked):

| Command | Purpose |
|---|---|
| `cad build` | Build parts, write caches |
| `cad check` | Run geometric and process rules |
| `cad fmt` | Canonical formatting |
| `cad diff A B` | Semantic diff (§7.1) |
| `cad names <part>` | List every generated entity name, with its creating op |
| `cad explain <name>` | Show what created an entity, what it absorbed, what references it |
| `cad mv <old> <new>` | Recorded rename (§3.5) |
| `cad export` | STEP / STL / 3MF / DXF |
| `cad merge` | Three-way merge (M3) |
| `cad render` | Headless images for reviews and CI (M2) |

**GUI** (M2 viewer, M4 editing):
- Hovering or selecting an entity shows its generative name and creating op.
- Every GUI edit is a source edit and shows as a diff before saving. Comments and formatting are
  preserved.
- Source text and 3D view open side by side, with selection linked both ways.

**Scripting API:** read and edit the op list programmatically (for generators, batch edits, AI agents).
Scripts produce source edits; they are never a hidden second model.

**C API:** `include/cad/cad.h`, a stable C11 interface over the kernel, so any language or front end
can bind to it without C++ ABI issues (D-002).

**CI:** `cad build && cad check` in a pipeline; review platforms show the `cad diff` output and renders
on pull requests.

---

## 11. Interop

- 11.0 Every reader and writer is written here (D-001).
- 11.1 Export MUST support STEP AP242 (geometry; PMI and entity names later), STL and 3MF (meshes), and
  DXF (2D profiles and sections).
- 11.2 Import MUST support STEP as an opaque `import` op whose faces have weak identity (§3.6), so they
  can still be referenced, with clear warnings.
- 11.3 Export SHOULD write generative names into STEP entity labels where the format allows, so
  downstream tools (CAM, inspection) can see them.
- 11.4 SHOULD import KiCad board outlines and component STEP models for enclosure design.

---

## 12. Prior art and differentiation

| Tool | What it gets right | Gap this project targets |
|---|---|---|
| KiCad (ECAD) | Plain-text formats, UUID links, headless CLI, rules as text | Merges are line-based; no semantic diff; not mechanical |
| Onshape | Built-in branching/merging, cloud collaboration | Closed, cloud-only, opaque data, names not exposed |
| FreeCAD | Open, OCCT-based, full parametric | Topological naming breakage; binary-ish files; weak VC story |
| CadQuery / build123d | Code-CAD on OCCT, git-friendly | A programming language, not a readable recipe; selectors are queries, not stable names |
| OpenSCAD | Text source, simple, deterministic | CSG only, no B-rep faces to name, no manufacturing model |
| Zoo (KCL, Text-to-CAD) | Text language designed for AI generation | AI-first; no manufacturing intent model; identity model not a centerpiece |
| SolidWorks / Fusion / NX | Mature modeling, CAM integration | Binary files, PDM-style locking, no reviewable diffs |
| STEP AP224 / STEP-NC | Standard machining feature vocabulary | Exchange formats, not authoring tools; vocabulary worth reusing |

**Positioning:** the only tool where identity is explicit and readable, diffs are semantic at every
level, the recipe is written in the language of manufacturing, and the whole stack, kernel
included, is dependency-free and documented for anyone to modify.

---

## 13. MVP and milestones

The backend comes first; the front end starts after the kernel can build, check and export real parts.

| Milestone | Deliverable | Exit criteria |
|---|---|---|
| **M0: Foundations** | Build presets, own test harness, policy checks, decision records, AI-facing docs, local-agent workflow | Done 2026-11-08: main builds clean under every preset |
| **M1: Math and core** | Vectors, points, transforms, intervals, robust predicates, polynomial roots, small linear algebra; job system with deterministic `parallel_for` / `parallel_reduce`; benchmark harness | Exact-reproducibility tests pass at 1, 2 and N threads; tsan clean; benchmark baselines recorded |
| **M2: Analytic geometry** | Curves and surfaces (plane, cylinder, cone, sphere, torus): evaluation, derivatives, projection, closed-form intersections | Intersection tests, including degenerate and tangent cases, pass within stated tolerances |
| **M3: Topology and naming** | B-rep by handle, validity checker, Euler operators, history records, generative names | Names stable under the §0 example edits; validity checker catches every planted defect |
| **M4: Language** (parallel with M1–M3) | Lexer, parser, canonical formatter, syntax tree, parameters and units | `cad fmt` round-trips every example; parser fuzzing finds no crashes |
| **M5: Prismatic operations** | Extrude, revolve, pocket, hole, face mill, booleans on analytic B-rep, tessellation, STL export | The §0 bracket builds with correct names and volume |
| **M6: Checks, diff, export** | mill_3axis rules, semantic diff (all levels), git diff driver, STEP AP242 writer, `cad` CLI | A pull request on a part shows a meaningful diff; STEP opens in other CAD tools |
| **M7: Hard features** | Fillets and chamfers, sketch constraint solver, assemblies and mates, three-way merge | Fillets on the example set; scripted merges resolve or conflict as specified |
| **M8: Beyond** | Front end, NURBS, STEP import, analysis (§9) | Defined later |

**MVP = M1 through M6:** a part file with prismatic operations builds into a named B-rep, is checked
against 3-axis milling rules, diffs semantically, and exports STEP and STL, on a kernel with no
third-party code.

---

## 14. Open questions (consolidated)

1. ~~Syntax family~~ — decided: braces. (§2)
2. Is a sidecar metadata file ever needed? (§2, §3.5)
3. Stability of the split rule under adversarial edits; naming freeform faces; multi-edge face pairs. (§3)
4. How much of the op model is shared across subtractive, additive and forming processes? (§4)
5. Alternate processes per part in v1? (§5)
6. Is git sufficient long-term, or is a native backend needed? Locking support? (§7)
7. ~~Core implementation language~~: decided, C++20 core with a C11 API (D-002).
8. Size of the analysis search space. (§9)
9. Product name, license, open-source strategy. (§1) A license is needed before publishing, or
   nobody may legally modify the code.

---

## Glossary

- **Generative name** — an entity name derived from the operation and role that created it.
- **Weak identity** — a name derived from geometric signature only (no creation history).
- **Role** — a named kind of face an operation type generates (`floor`, `wall`, `bore`…).
- **Setup** — a workholding orientation with an access direction for subtractive operations.
- **Process-native op** — an operation phrased as a manufacturing feature for a declared process.
- **Semantic conflict** — a merge that is valid as text but fails to build or fails checks.
