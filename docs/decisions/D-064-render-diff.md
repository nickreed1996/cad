# D-064: `cad render --diff OLD FILE`, removed and added material in one image

Date: 2026-11-30. Decided by the supervisor. SPEC §7.1.1: "Geometry diffs MUST be viewable in 3D:
removed material, added material and unchanged material shown distinctly." `cad diff` reports volume
and mass; nothing shows where the material changed. `cad render` (D-058, D-059) gives the pieces.

## Decision
1. `cad render --diff OLD [-o OUT.png] [--view ...] [--size N] [--] FILE` draws FILE (the new version)
   against OLD (the old one), both parts, from one view, into one PNG. Several views give the 3D
   picture; a viewer can be built on the same images later.
2. The fit: both meshes are drawn with one fit, the box of both meshes' points together, scaled and
   centred as D-058 point 2 says for one mesh, so a pixel of one image is the same place as in the
   other and their depths compare.
3. The diff is image space, per pixel, with the two depth images (OLD drawn alone, FILE drawn alone)
   and tol = 1 / scale mm (one pixel's width):
   - neither drawn: background (white);
   - both drawn and |d_new - d_old| <= tol: unchanged, FILE's pixel as drawn (grey);
   - otherwise, when d_new < d_old (FILE's surface is nearer, or OLD has nothing there): added
     material, FILE's grey g drawn green: (g * 9 / 20, g, g * 9 / 20) in integers;
   - otherwise: removed material, OLD's grey g drawn red: (g, g * 9 / 20, g * 9 / 20);
   the result's depth is the nearer of the two. The outlines (D-059) are drawn on the result.
   A deeper pocket seen from the top is red (the old floor was nearer); a new boss is green; a new hole
   is red at its mouth.
4. Only what the view sees: a change hidden behind other material in this view shows in another view.
   This is the price of not needing solid booleans between versions, which the kernel does not have
   for arbitrary bodies.
5. The rest as `cad render`: the same arguments, the same error lines (OLD's errors name OLD), the
   line `<FILE's part>: wrote <OUT>`. Assemblies with --diff are refused for now (usage error).

## Alternatives
- Solid booleans OLD - NEW and NEW - OLD drawn in colours: true 3D regions, but needs general
  booleans; later, if the kernel gets them.
- Two images side by side: the reader has to find the change; colour shows it.
- Transparency: needs sorting and blending, and is harder to read in a static image.

## Consequences
- render_mesh is split into a fit and a draw with a given fit; render_mesh itself gives the same bytes.

## Tasks
fit_view and render_mesh_fit (T-425); diff_image (T-426); run_render_diff and --diff (T-427); the
program (T-428).
