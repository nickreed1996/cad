# D-058: `cad render`, a headless shaded image of a part as PNG

Date: 2026-11-29. Decided by the supervisor (Nick 2026-11-23: open design questions are the
supervisor's to decide and record). SPEC §10 lists `cad render` ("headless images for reviews and CI",
M2); nothing renders yet.

## Decision
1. `cad render [-o OUT.png] [--view iso|top|front|right] [--size N] [--] FILE` builds the part and
   writes one PNG image of it. Defaults: OUT is FILE with ".png", view iso, size 800 (an N x N image,
   N from 16 to 4096).
2. The picture: an orthographic view of the part's mesh (the same mesh `cad build` and STL export use),
   white background, every triangle flat-shaded grey by one fixed light. The part's bounding box, seen
   from the view, is fitted to the image with a margin of 5% on each side, centred. Views (looking
   direction, image right, image up): iso from (+1, -1, +1) toward the part, right = (1, 1, 0)/sqrt 2,
   up = Z's part perpendicular to the look; top looking down -Z, right +X, up +Y; front looking +Y,
   right +X, up +Z; right looking -X, right +Y, up +Z.
3. Rasterising: each pixel is sampled once at its centre; a triangle covers a pixel when the centre is
   inside it or on a top or left edge (the usual top-left rule, so two triangles sharing an edge never
   both or neither cover a pixel); the nearest depth wins, and on equal depth the triangle drawn first
   (mesh order) stays. The shade of a triangle: grey = 60 + round(170 * max(0, n . l)) with n its unit
   normal toward the viewer side and l a fixed unit light direction; back faces are not culled (the
   depth test decides).
4. Reproducible (D-004): only + - * / and sqrt, fixed orders, so the same file gives the same image
   bytes on every machine and run; a CI job can compare renders by hash.
5. PNG is written here (D-001): 8-bit RGB, no interlace, filter 0 on every row, one IDAT whose zlib
   stream holds stored (uncompressed) deflate blocks of at most 65535 bytes, then Adler-32; chunk
   CRCs with core's CRC-32. Images are larger than compressed ones (3 N^2 bytes); compression can come
   later without changing a pixel.
6. Where: the PNG writer in `io` (io/png.hpp); the rasteriser, the views and the shading in `mesh`
   (they read meshes and points, nothing above rank 4); the command in `cli`.

## Alternatives
- Perspective: distorts sizes that reviewers compare; orthographic is what drawings use.
- Edges drawn as lines: useful, a later task (the B-rep edges are known); faces alone already show the
  shape.
- A compressed PNG (deflate with Huffman codes): more code to get right first; stored blocks are valid
  PNG every reader opens.
- An image format with no compression at all (PPM): not shown by review platforms.

## Consequences
- A render needs a part that meshes; a mesh error is reported as for STL export.
- Images are large until compression comes; 800 x 800 is about 1.9 MB.

## Tasks
io png_rgb (T-408); mesh raster_triangle; the view and the shading; render_mesh; the command.

## Note 2026-11-30: point 3, a shared edge evaluated one way
Point 3 promises that a centre on a shared edge is drawn by exactly one of the two triangles. The first
rasteriser (T-409) computed the edge value from the edge's start in each triangle, so the two triangles
got values that are not exact negatives once the end points are not exact (cos and sin), and a centre
on the edge could be refused by both: a crack, seen 2026-11-30 as outline pixels in the bracket's top
view, where the plate's corner projects to whole pixel coordinates and a face edge leaves it at 45
degrees. The rule is now: an edge (p, q) is evaluated as E(p, q, s) when p comes first — p.y < q.y, or
p.y == q.y and p.x < q.x — and as -E(q, p, s) otherwise, so both triangles compute the same product and
one negates it exactly. Ownership of a zero value is unchanged (T-422).
