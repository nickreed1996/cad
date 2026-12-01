# Decision records

One file per decision: `D-NNN-short-name.md`. A decision is recorded whenever a choice has
alternatives a reasonable person might pick. Accepted records are not rewritten; when a decision
changes, a new record supersedes the old one and both stay.

| ID | Decision | Status |
|---|---|---|
| [D-001](D-001-zero-dependencies.md) | Zero third-party dependencies | Accepted |
| [D-002](D-002-languages-and-conventions.md) | C++20 core, C11 API, data-oriented value types | Accepted |
| [D-003](D-003-own-kernel-analytic-first.md) | Own geometry kernel, analytic surfaces first | Accepted |
| [D-004](D-004-deterministic-parallelism.md) | Parallel but bit-for-bit reproducible | Accepted |
| [D-005](D-005-strict-testing.md) | Strict testing: own harness, sanitizers, tests first | Accepted |
| [D-006](D-006-documentation-for-ai.md) | Documentation written for the next AI or person | Accepted |
| [D-007](D-007-mit-license.md) | MIT license | Accepted |
| [D-008](D-008-line-surface-intersection-shift.md) | Line-surface intersections solve from the closest approach | Accepted |
| [D-009](D-009-brep-layout-and-handles.md) | B-rep layout (coedges, no seams), typed handles, no slot reuse | Accepted |
| [D-010](D-010-statement-value.md) | A statement may end in `= expression` (parameters) | Accepted |
| [D-011](D-011-mesh-below-ops.md) | `mesh` moves to rank 4, below `ops` | Accepted |
| [D-012](D-012-profile-plane-and-depth.md) | Profile coordinates and depth of setup-based ops | Accepted |
| [D-013](D-013-rename-record.md) | A rename is recorded in the source as `was "<old name>"` in the op | Accepted |
| [D-014](D-014-rename-and-edit-merge.md) | A recorded rename and an edit of the same op merge; a real conflict is flagged | Accepted |
| [D-015](D-015-extrude.md) | `extrude`: a part with no process starts empty and its first op makes the body | Accepted |
| [D-016](D-016-checks-without-a-process.md) | A part with no process gets no manufacturing checks; `cad check` says so | Accepted |
| [D-017](D-017-project-drill-table.md) | The project drill table is `drill <diameter>` statements; with any, it replaces the built-in table | Accepted |
| [D-018](D-018-project-tap-table.md) | The project tap table is `tap "<thread>"` statements; with any, a tapped hole must use a listed thread | Accepted |
| [D-019](D-019-contour-through-a-block.md) | `op contour`, first version: a through cut around a block, built as the profile's solid | Accepted |
| [D-020](D-020-outline-corners.md) | On an outline `corner_radius` rounds every corner; a ring arc with t1 < t0 runs clockwise | Accepted |
| [D-021](D-021-revolve-stepped-shaft.md) | `op revolve`, first version: a stair profile about an axis, a stepped shaft of cylinders and flat shoulders | Accepted |
| [D-022](D-022-cone-faces.md) | Cone faces enter as frustum walls (a cylinder wall's topology), one reader at a time: mesher, STEP, shaft, checks | Accepted |
| [D-023](D-023-turned-profile.md) | A revolve profile is a chain of cylinder and cone sections, with a shoulder only where two do not meet; walls stay `side[k]` | Accepted |
| [D-024](D-024-reamed-holes.md) | `type reamed` takes a `diameter`, cuts like a drilled hole, keeps the depth ratio and gets no drill-size check | Accepted |
| [D-025](D-025-counterbored-holes.md) | `type counterbored` adds `counterbore_diameter` and `counterbore_depth`; cut as a recess in a recess; faces `counterbore` and `seat` | Accepted |
| [D-026](D-026-countersunk-holes.md) | `type countersunk` adds `countersink_diameter` and `countersink_angle` (included, default 90deg); the hole's wall is split and its upper part becomes a cone; face `countersink` | Accepted |
| [D-027](D-027-edge-references-and-edge-break.md) | An edge is the expression `face & face` (lowest precedence, never a number); `op edge_break` starts with a 45 degree chamfer on a full-circle edge between a plane and a coaxial cylinder | Accepted |
| [D-028](D-028-op-slot.md) | `op slot` is a tool path: `start (u, v)`, `end (u, v)`, `width`, `depth`; same body and face names as the pocket with the equivalent slot profile; along one profile axis only at first | Accepted |
| [D-029](D-029-machine-envelope.md) | The machine envelope is `envelope block(x, y, z)` in a rule file or process block; `cad check` adds one `machine_envelope` result per setup: stock along the access axis against Z travel and the other two against X and Y in either order | Accepted |
| [D-030](D-030-edge-break-straight.md) | `op edge_break` on a straight edge between two plane faces: `size` is the setback in both faces; the setup must look straight at one of the two; the new last face is `<op>.chamfer` | Accepted |
| [D-031](D-031-assembly-syntax.md) | Assembly files use the statement grammar as it is: `use part <name> from "<path>" [rev "<text>"]`; no `@` token and no range index | Accepted |
| [D-032](D-032-instance-form.md) | An instance is `instance <part> "<name>" at(x, y, z) [rotate(<axis>, <angle>)]`: calls, so a negative angle cannot become a subtraction | Accepted |
| [D-033](D-033-op-chamfer.md) | `op chamfer` is `edge_break`'s cut without a setup: `edge a & b`, `size`; the same refusals minus `wrong_side`; face `<op>.chamfer` | Accepted |
| [D-034](D-034-mate-form.md) | A mate is `mate <kind>(<instance>.<face>, <instance>.<face>)`, kinds `concentric` and `coincident`; a mate is checked against the written positions — no solver moves anything | Accepted |
| [D-035](D-035-fastener-form.md) | A purchased part is `fastener "<designation>" "<name>" into <instance>.<face>`, one per statement; the designation is kept as written | Accepted |
| [D-036](D-036-used-part-files.md) | A used part's path is taken from the assembly file's directory; each use is read and built on its own; errors in a part file point into that file | Accepted |
| [D-037](D-037-mate-report.md) | A checked mate is one `ok` / `FAIL` line with the statement's place and a short reason; every mate is reported, then a count line | Accepted |
| [D-038](D-038-assembly-units.md) | An assembly is in millimetres unless it has a `units` statement, and may have params | Accepted |
| [D-039](D-039-check-assembly-by-name.md) | `cad check` checks an assembly's mates when the file name ends in `.asm`; `--rules` is refused for it | Accepted |
| [D-040](D-040-bill-mass.md) | The bill with masses adds `material` and row `mass` columns and a total line that counts the rows it leaves out; the plain bill is unchanged | Accepted |
| [D-041](D-041-mate-impact.md) | A part change breaks a mate when a face the mate names on that part existed before and does not after; geometry is left to `cad check` | Accepted |
| [D-042](D-042-path-text.md) | Two paths name the same file when their normalised text is equal: lexical, `/` only, no file-system lookup | Accepted |
| [D-043](D-043-diff-asm-option.md) | `cad diff --asm FILE` names the assemblies to look at for broken mates; none is searched for; the git form is open | Accepted |
| [D-044](D-044-fastener-designation.md) | A fastener designation is read as `<ISO|DIN> <number> <size>`, the size `M5x12`, `M6`, `5` or `4x20`; anything else does not parse | Accepted |
| [D-045](D-045-fastener-check.md) | A fastener is checked for the face it goes into (it exists and is round), not for its size | Accepted |
| [D-046](D-046-placed-export.md) | An assembly is exported flat: each instance's body moved into the assembly's coordinates, one solid per instance | Accepted |
| [D-047](D-047-git-diff-assemblies.md) | The git form of `cad diff` takes its assemblies from the environment variable `CAD_ASM`, a `:`-separated list | Accepted |
| [D-048](D-048-fillet.md) | `op fillet` rounds one edge: `edge a & b`, `radius`, face `<op>.fillet`; first a straight outside edge between square plane faces, built on the chamfer cut | Accepted |
| [D-049](D-049-no-process-assigned.md) | `cad check` prints `warn op <kind> "<name>": no process assigned` for each neutral op of a part with a process; not counted, status unchanged | Accepted |
| [D-050](D-050-sketch.md) | A sketch is an op of named points, lines (`e1`, `e2`, ...) and one constraint per statement, used as `profile sketch(<name>)`; damped Gauss-Newton in file order | Accepted |
| [D-051](D-051-sketch-point-form.md) | A sketch point is written `point a(0, 0)` (a call, as the parser reads it); a point may not be named like a line (`e1`); amends D-050 | Accepted |
| [D-052](D-052-sketch-in-the-build.md) | The build solves a sketch only to report its errors and changes nothing; tolerance = body tolerance x 1e-3, 100 steps, pivot 1e-6; one list of error numbers | Accepted |
| [D-053](D-053-under-constrained-warning.md) | `cad check` prints one `warn op sketch "<name>": under-constrained: N degree(s) of freedom: a.u, ...` line per such sketch; not a check, status unchanged | Accepted |
| [D-054](D-054-line-constraints.md) | `parallel`, `perpendicular`, `equal`, `angle` name two lines; residuals divided by the mean drawn length L so each is a length; angle counter-clockwise, modulo 180, strictly between 0 and 180 degrees | Accepted |
| [D-055](D-055-sketch-arcs.md) | `arc <from> <to> <center>` runs anticlockwise and is an element `e<k>` like a line; its own residual, `radius` and `tangent` are rows of the existing kinds; a profile with an arc is refused until the ring path exists | Accepted |
| [D-056](D-056-sketch-arc-outline.md) | A sketch outline with arcs becomes a Ring through `outline_ring(edges, tol)` (direction, radii, crossing test); extrude and contour build its prism, pocket cuts it when its arcs are convex; revolve still refuses arcs | Accepted |
| [D-057](D-057-pattern-along-curve.md) | `pattern along_curve(sketch(<name>), count: n)`: instances spaced equally by length along a sketch's open chain or closed loop | Accepted |
| [D-058](D-058-render.md) | `cad render`: an orthographic, flat-shaded PNG of the part's mesh, sampled at pixel centres with a top-left rule; PNG with stored deflate blocks written here | Accepted |
| [D-059](D-059-render-outlines.md) | `cad render` outlines drawn pixels next to the background or a surface more than 4 pixels' width farther away | Accepted |
| [D-060](D-060-render-assembly.md) | `cad render FILE.asm` draws every instance placed as the assembly puts it, meshes appended in instance order, one image rendered and outlined as a part's | Accepted |
| [D-061](D-061-deflate-fixed.md) | Deflate written here with one fixed-Huffman block and greedy LZ77 over a 32768-slot one-entry hash table, every detail pinned; PNG will use it | Accepted |
| [D-062](D-062-zip-deflate.md) | `zip_deflate` writes each ZIP entry deflated with `deflate_fixed` when that is shorter, else stored; 3MF uses it | Accepted |
| [D-063](D-063-removed-face-references.md) | The build keeps which op removed each face name; a reference to a removed face says so and lists up to five candidates | Accepted |
| [D-064](D-064-render-diff.md) | `cad render --diff OLD FILE`: both parts drawn with one fit; per pixel, unchanged grey, added material green, removed red, by depth | Accepted |
| [D-065](D-065-through-holes.md) | `depth through` on holes: the exit is the nearest opposite plane holding the ring; add_recess to it then kfmrh the floor into it; names `bore` only | Accepted |

## Template
```
# D-NNN: <decision in a few words>
Status: Proposed | Accepted | Superseded by D-MMM
Date: YYYY-MM-DD

## Context        what forced the choice
## Decision       what we do
## Alternatives   what else was considered and why not
## Consequences   costs, risks, what it makes easier or harder
## Enforcement    how it is checked (test, review rule), if at all
```
