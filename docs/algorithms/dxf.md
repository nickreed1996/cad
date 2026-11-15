# DXF export: the profile of one named face

Design note for the DXF writer in `cad/io` (M6, SPEC §11.1 "DXF (2D profiles and sections)", SPEC §10
`cad export`). Status: phase 1 tasks written (see the end).

## What a 2D profile is before sketches
Sketches (§4.2) are M7, so in M6 there is no 2D object in a part file to export. What a part does
have is named planar faces, and the outline of one is the 2D profile a person wants from a milled or
cut part: `stock.bottom` is the plate outline with its through holes, `cable_slot.floor` the slot's
rounded rectangle, `top_face.floor` the top with the pocket and hole openings in it.

So phase 1 writes **the boundary of one named planar face**: every edge of every loop of the face,
as DXF LINE, ARC and CIRCLE entities. The face is chosen by its generative name, which makes the
export as stable as the name (SPEC §3): `cad export -o slot.dxf --face cable_slot.floor bracket.part`
keeps giving the slot outline after edits that do not touch the slot.

Sections (a plane cut through the body) are phase 2: they need a plane-body intersection, and the
face outline needs none.

## Which faces
- The face's surface is a plane, and the plane's normal is along X, Y or Z: its two other components
  are exactly 0 (a kernel plane built from an axis direction is exact). Other faces are refused
  (`face NAME is not a plane perpendicular to X, Y or Z`). The faces of polygon pockets' slanted
  walls are therefore refused in phase 1.
- Every edge is a line or a circle. An ellipse edge is refused (`face NAME has an edge that is not a
  line or circle`); a face perpendicular to an axis only gets ellipses from a slanted cylinder, which
  phase 1 parts do not have.

## 2D coordinates
The normal's axis k picks the two drawing axes, in right-handed order: k = Z → (x, y), k = X →
(y, z), k = Y → (z, x). A point's 2D coordinates are its world coordinates along those two axes,
unchanged.
- The same mapping is used whichever way the face faces (+Z or −Z): every profile of a part is
  drawn as seen from the + side of its axis, so the outline of `stock.bottom` lies exactly under the
  one of `top_face.floor` and the two can be overlaid. A bottom face is therefore drawn as seen
  through the part; turning it over is the reader's choice.
- No offset, no rotation: the coordinates are the part's, so a CAM setup that uses the part origin
  lines up with the DXF.

## Entities, in order
Loops in the face's loop order, and in each loop the coedges in loop order from `first`; one entity
per coedge.
- Line edge: LINE from the coedge's start vertex to its end vertex (2D).
- Circle edge, closed (v0 == v1): CIRCLE at the projected centre with the circle's radius.
- Circle edge, open: ARC with the projected centre, the radius, and two angles in degrees. DXF arcs
  run counter-clockwise from the start angle to the end angle. With s = the circle normal's
  component along +k: when s > 0 the arc runs from the angle of the edge's v0 to that of v1,
  otherwise from v1 to v0. The angle of a point p is atan2(pb − cb, pa − ca) · (180 / π), plus 360
  when negative, (pa, pb) and (ca, cb) the 2D point and centre. Using the vertices' own points makes
  every ARC end exactly where the neighbouring LINE ends.

## The file (ASCII DXF, R12)
R12 (AC1009) is the version every DXF reader opens, and it is the smallest: no handles, no object
section. The file is a sequence of group code / value pairs, each on two lines: the code right-
aligned in 3 characters, then the value. Lines end with "\n".

    999                    a comment: "cad export: face NAME of PART"
    0 SECTION  2 HEADER    9 $ACADVER 1 AC1009   9 $INSUNITS 70 4   0 ENDSEC
    0 SECTION  2 ENTITIES  ...entities...                          0 ENDSEC
    0 EOF

- $INSUNITS 4 says millimetres (the kernel's unit); R12 readers that do not know it ignore it.
- Every entity is on layer "0" (group 8). LINE: 10/20/30 start, 11/21/31 end. CIRCLE: 10/20/30
  centre, 40 radius. ARC: the CIRCLE groups, then 50 start angle and 51 end angle. The 30/31 values
  are 0: the profile is 2D. The face's level along k is in the comment, not in the coordinates.
- A real is std::to_chars(x, std::chars_format::fixed): the fewest digits that read back as the same
  double, never in exponent form (some DXF readers do not take exponents); −0 is written 0.
- Same face, same bytes (D-004); atan2 may differ by one unit in the last place across C libraries
  (D-004, "Across platforms").

Face names cannot be layer names in R12 (letters, digits, `$`, `-`, `_` only), so the name goes in
the comment. Layers per loop (outer, holes) are a later choice.

## `cad export`
- `--face NAME` selects the face; OUT must then end in `.dxf` (case-folded like the others), and
  without `-o` the default OUT is FILE with `.dxf`.
- `.dxf` without `--face`: `a DXF export needs --face NAME`; `--face` with another format:
  `--face is only for .dxf`. `--face` twice or without a name are refused like `-o`.
- Errors after the build: `no face named 'NAME'` (the lowest live face with the name, as in
  `cad explain`), then the two refusals above.

## Phase 1 tasks
1. T-191 `io/dxf.hpp`: the entity structs and the file text (no topology).
2. T-192 `io/dxf_face.hpp`: a face's profile entities from the body (the rules above).
3. T-193 `cli/export_cmd.hpp`: `.dxf` and `--face`.
4. T-194 `cli/export_run.hpp`: the DXF branch; `cad export`'s usage line.
