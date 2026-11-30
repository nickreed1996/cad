# D-060: `cad render FILE.asm` draws an assembly

Date: 2026-11-29. Decided by the supervisor (Nick 2026-11-23: open design questions are the
supervisor's to decide and record). Follows D-058 and D-059. SPEC §10: renders for reviews and CI; an
assembly (SPEC §6) is what a reviewer most wants to see whole.

## Decision
1. `cad render` takes an assembly file as well as a part file, with the same arguments. A FILE whose name
   ends in ".asm" is an assembly, decided by the name as for `cad check` and `cad export` (D-039,
   D-046).
2. The assembly is read as `cad export FILE.asm` reads it (D-046): parse; the root must be `assembly`;
   the `use` statements; the `instance` statements; at least one instance ("nothing to render: the
   assembly has no instance"); the placements; then the used parts, read from the assembly's folder and
   built. The same steps give the same error lines, so a mistake reads the same in every command.
3. The picture: every instance's part, moved where the assembly puts it, meshed as `cad build` meshes a
   part, and the meshes appended in the order the instances are written into one mesh (the points of
   instance i after those of instances 0 .. i - 1, its triangles' indices shifted by that many). That
   mesh is drawn as a part's is (D-058) and outlined (D-059). One grey per orientation for every
   instance: where two instances meet, the outline shows the depth step; colours per instance are
   later.
4. A part whose mesh fails is named by its instance: "<FILE>: error: instance <name>: <reason>".
5. Success prints "<assembly name>: wrote <OUT>".
6. The render steps a part and an assembly share (render_mesh, draw_outlines, png_rgb, the error lines)
   are one function in render_cmd.hpp, so the two images are made the same way.

## Alternatives
- One image per instance: a reviewer wants to see how the parts sit together.
- Per-instance colours now: needs a palette decision and changes the grey rule D-058 fixes; later.
- Detecting assemblies by the root keyword: `cad check` and `cad export` decide by the name; one rule.

## Consequences
- `cad render` reads files other than FILE (the used parts), as `cad export FILE.asm` does.
- An assembly whose instances overlap is drawn as it is; `cad check FILE.asm` is where fit is checked.

## Tasks
The shared render step in render_cmd.hpp (T-415); `run_asm_render` (T-416); the command (T-417).
