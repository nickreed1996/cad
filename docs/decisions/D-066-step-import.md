# D-066: STEP import, phase 1: reading ISO 10303-21 text

Date: 2026-12-02. Decided by the supervisor (Nick, 2026-12-02: "stick to the backend for now and keep
working through tasks"). SPEC §11.2 (import MUST support STEP as an opaque `import` op whose faces
have weak identity) and §3.6 (fallback matching) are the last MUSTs of SPEC §11 and §3 not started.
Feature recognition (§9.2) also needs a B-rep read from a file.

## Context
`cad export` writes STEP AP242 (docs/algorithms/step.md, T-164 onward). Nothing reads it back: the
export is checked by hand in Open CASCADE (memory of the project: the gmsh wheel). An importer has four
layers, from text to an op:
1. the ISO 10303-21 tokens;
2. the instances of the DATA section, each an entity name and its parameters, by instance number;
3. the B-rep: the entities of step.md's subset (and the analytic ones other CAD tools write) turned
   into a topo::Body that passes check_topology and check_geometry;
4. the `import` op, its weak names (§3.6.1) and the rebinding report (§3.6.2).

Layers 1 and 2 depend on nothing but ISO 10303-21 and are decided here. Layers 3 and 4 are decided in
this file's later sections before their tasks are written, after a prototype in the supervisor's
scratch reads the bracket's export back and an Open CASCADE export of the same part.

## Decision: layer 1, the tokens (`io/step_lex.hpp`)
1. A token is a kind and the exact span of the source it came from (its text), with the line and
   column of its first character (both counted from 1; a column counts bytes). The lexer copies
   nothing and decodes nothing: a string token's text keeps its quotes and its escapes, which a separate
   function decodes (layer 1b).
2. The kinds follow ISO 10303-21 §5 (the "basic tokens"), with the reader's latitude for files in
   circulation spelled out:
   - keyword: a letter or '_', then letters, digits, '_' and '-'. Lower-case letters are accepted
     (the standard says upper case; some writers do not) and kept as written. The '-' admits the
     standard's own `ISO-10303-21` and `END-ISO-10303-21`;
   - user keyword: '!' then the keyword characters (an extension entity; read so it can be refused by
     name later rather than as a bad character);
   - integer: an optional sign, then digits;
   - real: an optional sign, digits, '.', digits (none is fine: `3.`), then optionally 'E' or 'e', an
     optional sign and at least one digit. A real always has its '.': `1E5` is the integer `1`
     followed by the keyword `E5`, as the standard's grammar gives;
   - string: from one "'" to the next "'" that is not doubled (`''` stands for one quote inside);
     anything between, line ends included (writers wrap long lines inside strings);
   - binary: '"', hexadecimal digits, '"';
   - entity reference `#` digits, and enumeration `.` letter-or-'_' then letters, digits, '_', then `.`;
   - the single characters `(`, `)`, `,`, `;`, `=`, `$`, `*`;
   - end: one at the end of the text, always last.
3. Between tokens: ' ', '\t', '\r', '\n', and comments from `/*` to the next `*/` (which may span
   lines). Nothing else.
4. Errors, the first in text order ending the call with its line and column: a character that starts
   no token, a string, binary or comment with no end, a sign with no digit after it, an 'E' with no
   digit after it in a real, a `#` with no digit, a `.` that is not a whole enumeration. On an error
   there are no tokens: a reader never works from part of a file.
5. Strings are decoded (layer 1b, `step_decode_string`) by Part 21's rules into UTF-8: `''` to `'`,
   `\\` to `\`, `\X\hh` (ISO 8859-1), `\X2\...\X0\` (UTF-16 code units, 4 hex digits each, surrogate
   pairs joined, only within one run), `\X4\...\X0\` (8 hex digits each); `\S\c` is c + 0x80 in
   ISO 8859-1; `\PA\` selects that page and `\PB\` .. `\PI\` are refused by name (no file seen
   uses them, and eight more alphabets would need tables); `\N\` and `\F\` are print controls and
   dropped; '\r' and '\n' dropped (line wrapping is not content); hex digits in either case; U+0000
   is a code point like any other (step_string writes a NUL byte as `\X2\0000\X0\`). It is the inverse
   of step_string (step.md: what we write reads back as the same UTF-8).

## Decision: layer 2, the instances (`io/step_parse.hpp`)
6. The file is `ISO-10303-21;` HEADER `;` header entities `ENDSEC;` DATA `;` instances `ENDSEC;`
   `END-ISO-10303-21;`. Only one DATA section is read; a second is refused (AP242 files carry one).
7. An instance is `#n=` then either a simple entity `NAME(params)` or a complex one `(NAME(params)
   NAME(params) ...)`, then `;`. Its parameters are a tree: integer, real, string (still encoded),
   enumeration, binary, reference, `$`, `*`, a list `( ... )`, or a typed value `NAME(param)`
   (`LENGTH_MEASURE(0.01)`). The tree is stored flat in one array, children by index, so a file of a
   million instances is a few allocations.
8. Instance numbers may appear in any order and may be referenced before their definition (Part 21
   allows forward references; our writer does not use them, other writers do). A number defined twice
   is an error; a reference to a number never defined is an error, found after the whole DATA section
   is read.
9. Errors name the token's line and column.

## Decision: layer 3, the B-rep (`io/step_units.hpp`, `io/step_geom_read.hpp`, `io/step_brep_walk.hpp`,
`io/step_brep_read.hpp`)
The prototype (supervisor scratch, 2026-12-02) read `cad export` of examples/bracket.part through the
layer 2 reference into a Body by the rules below: 23 faces, 28 loops, 96 coedges, 48 edges, 32
vertices; check_topology and check_geometry found nothing; step_part_text of that body with the decoded
face names gave the input file byte for byte. A file from another writer (Open CASCADE) is not yet
tested: running the gmsh library was not permitted in that session. The rules for what other writers
add (points 12, 14, 16) are from ISO 10303-42 and not yet tried on such a file.

10. Units (`step_units`). Exactly one LENGTH_UNIT instance (a complex instance with a LENGTH_UNIT
    record): SI_UNIT(prefix, .METRE.) with prefix $, .MILLI., .CENTI., .DECI., .KILO., .MICRO. gives
    1000, 1, 10, 100, 1e6, 0.001 mm; a CONVERSION_BASED_UNIT named 'INCH' gives 25.4, 'FOOT' 304.8 (the
    name compared without case; its conversion factor is not read, since files in circulation get it
    wrong). The plane angle unit: .RADIAN. gives 1, CONVERSION_BASED_UNIT 'DEGREE' gives pi/180; none
    at all gives radians. The uncertainty: the UNCERTAINTY_MEASURE_WITH_UNIT whose unit is that length
    unit, scaled to mm; absent gives 1e-6 mm. Anything else is refused by name.
11. The solid: exactly one MANIFOLD_SOLID_BREP; its CLOSED_SHELL. None, several, BREP_WITH_VOIDS, or an
    ORIENTED_CLOSED_SHELL are refused (one shell per body, as the writer: step_brep_check).
12. Geometry (`step_geom_read`), each read by instance number and scaled to mm: CARTESIAN_POINT,
    DIRECTION, VECTOR (its magnitude ignored: only the direction counts), AXIS2_PLACEMENT_3D (axis $ is
    +Z, ref_direction $ is +X; make_plane builds the frame), LINE, CIRCLE, ELLIPSE, PLANE,
    CYLINDRICAL_SURFACE, CONICAL_SURFACE (half angle in the angle unit), SPHERICAL_SURFACE,
    TOROIDAL_SURFACE. SURFACE_CURVE and SEAM_CURVE are read as their curve_3d; their pcurves are not
    read. Every other curve or surface (B-splines first) is refused with its entity name and instance
    number.
13. Records in file order (D-004): the body's vertices, curves, edges and surfaces are created in the
    order of their instances in the file, among those the solid reaches; then one lump, one shell, the
    faces in the shell's list order, each face's loops, each loop's coedges in its order. Reading our
    own export and writing it again gives the same file, except that a direction not along an axis
    may change in its last bit (make_plane normalizes it again); from the second writing on the file
    is stable. The bracket, all of whose directions lie along axes, comes back byte for byte.
14. Edges. EDGE_CURVE(name, start, end, curve, same_sense): an Edge runs along its curve (body.hpp),
    so with same_sense .F. v0 is the end vertex and v1 the start. t0 and t1 are the projections of v0
    and v1 on the curve (geom project); on a circle or ellipse t1 gets + 2 pi when it is not above t0,
    and a closed edge (v0 == v1) has t1 = t0 + 2 pi. A line edge with t1 <= t0 is refused.
15. Orientation. A coedge's `reversed` is true when its direction differs from its edge's: the
    ORIENTED_EDGE's orientation, its bound's orientation and its EDGE_CURVE's same_sense, each .F.
    flipping it once. A bound with orientation .F. also lists its coedges in reverse order. A face's
    `reversed` is !same_sense of its ADVANCED_FACE.
16. Loops. FACE_OUTER_BOUND first (the mesher takes the first loop as the outer ring), then the other
    bounds in list order. A face with one FACE_BOUND takes it as the outer one. A face with several
    bounds and no FACE_OUTER_BOUND, or with two, is refused for now: finding the outer loop by area
    waits for a file that needs it. VERTEX_LOOP is refused.
17. Partners. Every EDGE_CURVE must be used by exactly two coedges; then they are each other's partner
    and the edge's coedge is the first created. Any other count is refused (not a closed manifold
    shell), with the EDGE_CURVE's instance number.
18. Tolerances: the body's tol, and every vertex's and edge's, is the uncertainty of point 10. The
    finished body goes through check_topology, then check_geometry; the first defect is the error,
    with the instance number of the record it names.
19. Face names are the decoded name attribute of each ADVANCED_FACE, kept for layer 4; layer 3 does
    not judge them.

## Decision: layer 4, the `import` op, weak names and rebinding (SPEC §11.2, §3.6)
A second prototype (supervisor scratch, 2026-12-02) named the faces of the imported bracket by the
signature below: 15 planes and 8 cylinders, numbered by height, then y, then x, each name distinct and
the order the one a reader expects (`plane[1]` the bottom, `plane[15]` the top face).

20. The op: `op import "<name>" { file "<path>" }`, a process-neutral op kind `import`. The path is
    relative to the part file's directory (as D-036 for assemblies). It must be the part's first op,
    and the part must have no process: its body becomes the part's body, as a first extrude's does.
    Elsewhere, or in a part with a process, it is refused (machining an imported blank is later).
21. No file I/O in the build. The model lists the import ops' paths (`import_paths`); the caller (the
    CLI) reads those files and passes their texts to build_part, whose existing form passes none. A
    file it could not read, and every error of layers 1 to 3, is reported at the op's `file` statement
    with the STEP position or instance: `op "lid": import: lid.step:12:5: bad_param`,
    `op "lid": import: lid.step: #145 B_SPLINE_SURFACE_WITH_KNOTS: unsupported`.
22. Weak names (§3.6.1). Each face of the import is named `<op>.<kind>[k]`: kind is plane, cylinder,
    cone, sphere or torus, k counts from 1 within the kind in signature order. The signature: the
    kind; the area and centroid from mesh_body at 64 segments per turn (the sum over the face's
    triangles); for a plane, its outward normal; for the others, the axis. The order: by centroid z,
    then y, then x, then area, each compared as std::llround(value / 1e-3) (D-004: a fixed grid, so
    rounding noise in a re-exported file does not reorder faces). The file's own face labels are not
    names (they are no history); `cad names` prints them beside the weak name as a hint.
23. The weak mark: every output that prints a weak name (`cad names`, check reports, error messages,
    the rebinding report) prints ` (weak)` after it. The source writes the name without the mark.
24. Rebinding (§3.6.2). `cad import accept FILE.part` writes `<path>.names` beside each imported STEP
    file: one line per face, `<name> <kind> area <a> centroid (<x>, <y>, <z>) <normal|axis> (<i>, <j>,
    <k>)`, numbers in step_real form. It is committed with the STEP file. On every build, when the
    file exists, each recorded name binds to the face whose signature matches it: same kind, centroid
    within 1e-3 mm on each axis, area within 1e-3 mm^2 + 1e-6 of the larger, direction dot >= 1 -
    1e-9. A recorded name with no match or several, or a face matched by no name, fails the build with
    the rebinding report (each such name or face, old and new signature) and status 1, until `cad
    import accept` is run again: matched faces keep their names, new faces get the next free numbers
    of their kind. So a changed STEP file never re-binds a name silently. Without the file, names come
    from the order of point 22 and `cad check` warns `weak names not recorded: run cad import accept`.

## Later
SPEC §11.4 (KiCad board outlines), voids, B-splines, and finding a face's outer loop by area (point
16) wait for files that need them.

## Tasks
T-439 the lexer; T-440 string decoding; T-441 the parser; T-442 units; T-443 geometry; T-444 the B-rep's structure (step_brep_walk);
T-445 the Body (step_read_brep). Layer 4 tasks: written after T-445 merges.
