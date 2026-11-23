# Generative names for faces, edges and vertices

Design note for `cad/naming` (M5; SPEC §3, §8.1.2). Read SPEC §3 and docs/algorithms/booleans.md
("Every output face knows its source face") first. This note fixes how a face of a built part gets its
name, how names survive later ops, how edges and vertices are named, and the task split.

## What it is for
Every reference in a part file, every rule result and every line of a semantic diff talks about faces
by name: `top_face.floor`, `cable_slot.wall[+X]`, `mount[3].bore`, `stock.bottom`. A name must come out
the same on every machine and every build of the same file (SPEC §3.1.3: never kernel indices, memory
order or float noise), and must stay the same when an unrelated op changes.

## Where names come from
A part is built op by op from the stock (T-121). Each op is a boolean of the current body with a tool
(face_mill: a slab, T-123; pocket: a prism, T-125; hole: a cylinder, later). boolean_op (T-117) returns,
for every face of its result, its source: `which` (0 the current body, 1 the tool), the source face's
index and whether it was flipped. So the build keeps one name per face of the current body, and after
each op computes the names of the new body's faces from the old names and the sources:

- `which == 0`: the face is (a piece of) a face the body already had. It keeps that face's name.
- `which == 1`: the face is (a piece of) a tool face. It gets the op's name and the role the op type
  assigns to that tool face.

That is the whole rule for generated names; everything else is about pieces (splits) and about edges
and vertices.

### Roles (SPEC §3.1.1)
Each op type documents the roles of its tool faces. The phase 1 table:

| Op | Tool face | Role | Example |
|---|---|---|---|
| stock (block) | 0, 1 | `top`, `bottom` | `stock.top` |
| stock (block) | 2, 3, 4, 5 | `side[-Y]`, `side[+X]`, `side[+Y]`, `side[-X]` (outward normal) | `stock.side[+X]` |
| face_mill | the slab's cut face | `floor` | `top_face.floor` |
| pocket (rect) | 1 (base) | `floor` | `cable_slot.floor` |
| pocket (rect) | 2 + k (side over rect edge k) | `wall[<side>]` | `cable_slot.wall[+X]` |
| pocket (corner radius, later) | the corner cylinders | `corner[<side><side>]` | `cable_slot.corner[+X+Y]` |
| pocket (circle, T-207) | the one cylinder wall | `wall` | `boss_seat.wall` |
| pocket (circle, T-207) | the bottom | `floor` | `boss_seat.floor` |
| pocket (slot, T-213) | the two straight sides; the two half-cylinder ends | `wall[<side>]`; `end[<side>]` | `key_slot.wall[-Y]`, `key_slot.end[+X]` |
| pocket (polygon, T-221) | the wall under the file's edge k (point k to point k + 1, the closing edge last) | `wall[<k>]`, k from 1 | `wedge.wall[1]` |
| hole (later) | the cylinder, the cone tip | `bore`, `tip` | `mount[3].bore` |

A round pocket (`profile circle(...)`) has one wall, so the role is `wall` with no side; it is a
pocket's wall, not a hole's `bore`: the op type decides the role names (SPEC §3.1.1), and a check that
asks for a pocket's walls finds it. Its faces are made in the order wall, floor.

`<side>` of a pocket wall names the profile element: the rectangle's edge on the + or - side of a
profile axis, written with the part axis it maps to under D-012. The wall on the u1 side of a rect in a
+Z setup is `wall[+X]`; on the v0 side, `wall[-Y]`. (The face's outward normal points into the pocket,
the opposite way: the qualifier names the profile edge, not the normal. Stock faces have no profile,
so their qualifier is the normal.) A face mill never generates walls: its slab overhangs every side.

Patterned ops add the instance index after the op name: `mount[3].bore` (SPEC §3.4).

### Splits (SPEC §3.2)
In phase 1 a face of the body is cut into pieces when a later op's tool crosses it: the stock's
`side[-Y]` loses its top strip to `top_face` (one piece, same name), the bracket's `top_face.floor`
gets a hole from `cable_slot` (one piece with a hole, same name), and a slot right across the top
splits `top_face.floor` into two pieces. When several faces of the new body carry the same name:

1. **Canonical name** (3.2.1): the name, then `{...}` with the names of the faces adjacent to this piece
   that were not adjacent to the parent face before the op, sorted by byte order and joined by `, `.
   Example: `top_face.floor{slot.wall[-X]}` and `top_face.floor{slot.wall[+X]}`. If two pieces still
   get the same canonical name (a face cut into three by two parallel tools of the same op), the
   display order below decides, and both get `#<n>` after the braces; this is recorded as a known
   limit (SPEC §3 open questions).
2. **Display alias** (3.2.2): `name/1`, `name/2`, ... in order of the piece's centroid, compared by its
   coordinates along the parent face's plane frame: u (x_dir) first, then v (y_dir), using the exact
   double values (ties cannot happen for disjoint pieces of one plane).

A face that is cut into one piece (a strip removed, a hole made) keeps its name unchanged: it was not
split. A face entirely removed loses its name; a later reference to it is a build error (SPEC §3.3.2)
naming the op that removed it.

### Merges (SPEC §3.3)
Phase 1 booleans refuse coplanar faces, so faces never fuse and no name is absorbed. Phase 2 must
implement 3.3.1 (the earliest op's name wins, the others are recorded as absorbed).

### Edges and vertices (SPEC §3.1.2)
An edge is named by its two faces: `<a> & <b>` with the two face names (canonical forms) in byte order.
A vertex is named by the faces around it: `{a, b, c}` in byte order, joined by `, `. When two faces meet
along more than one edge (possible after a split), the edges get `#1`, `#2` by the display order of
their midpoints along the first face's frame (SPEC §3 open question, the proposal there).

## Determinism
Every step above is a function of names (strings), the source records and exact coordinates:
- the face order of a boolean result is fixed (D-004) but never used for names, only to find sources;
- sorting is by byte order of names or by exact doubles from the kernel, both identical on every
  build (the kernel's results are bit-identical, D-004);
- nothing depends on hash order or pointers.

## Data
`cad/naming` (rank 4: it sees `math`, `geom` and `topo`, not `ops`). It defines its own plain record
`FaceOrigin {which, face}`; the build (`model`, rank 6) copies each op's `FaceSource` into it:
- `FaceNames`: `std::vector<std::string>` parallel to a body's faces.
- `stock_names(n)`: the six stock names.
- `carry_names(old_names, sources, tool_role)`: the new body's base names (before splits), with
  `tool_role(tool_face)` giving `<op>.<role>` for which == 1.
- `split_names(old_body, old_names, new_body, base_names, sources)`: canonical names and aliases.
- `edge_name`, `vertex_name`: from face names.

## Phase 1 tasks
1. `carry_names` and `stock_names` (no splits): names for the bracket without the cable slot crossing
   anything.
2. Face adjacency (the faces across each edge) and `split_names`.
3. Pocket wall roles (`wall[<side>]` from D-012 and the tool face index).
4. Edge and vertex names; `cad names` (lists every name of a built part).
