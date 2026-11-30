# D-059: `cad render` outlines silhouettes and depth steps

Date: 2026-11-29. Decided by the supervisor. Follows D-058.

## Context
D-058's flat shading gives every face of one orientation the same grey, so a view straight at a part
shows nothing of its features: from the top, the bracket's top face, its pocket floor and its hole
floors are one grey rectangle (checked by hand 2026-11-29 on a render of SPEC §0's bracket). D-058 left
edges for later.

## Decision
1. After the triangles are drawn, a pixel that was drawn is outlined (set to the colour (40, 40, 40))
   when one of its four neighbours inside the image was not drawn, or is farther from the viewer by more
   than `step`: depth(neighbour) - depth(pixel) > step. The test reads the depths as they were before
   any outline was drawn, rows top to bottom, each left to right. Pixels at the image's side do not look
   past it.
2. step = 4 pixels' width in the part's units: 4 / scale, scale being render_mesh's pixels per mm. A
   face seen at an angle changes depth by less than that from pixel to pixel unless it is within about
   14 degrees of edge-on, so faces are not striped, while a step of a pocket floor or a hole is.
3. Only the nearer side of a step is drawn, so a line is one pixel wide.
4. The image-space rule needs no B-rep edges and no angle between triangles: a cylinder's facets meet
   with no depth step and get no lines.

## Alternatives
- B-rep edges projected and drawn as lines: needs hidden-line removal, more code; later if wanted.
- Edges between triangles whose normals differ: lines on every facet of a curved face.
- Shading by depth: a gradient is harder to read than a line and changes every grey.

## Consequences
- Renders change: tests that pin render bytes (cli_render) are updated with the task that turns it on.
- A thin wall seen edge-on may come out as a line only, which is what it is at that size.

## Tasks
mesh draw_outlines (T-413); render_mesh reports its scale and `cad render` outlines (T-414).
