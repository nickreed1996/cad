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

## Later layers
Layer 3 (the B-rep) and layer 4 (the op, names, report) get their sections here before their first
task. Expected shape, not yet decided: the analytic subset (plane, cylinder, cone, sphere, torus; line,
circle, ellipse), B-splines refused by name with the instance number; units from the
representation context (metre and inch converted to mm); a Body built from records rather than Euler
operators, then validated; `op import "name" { file "x.step" }` making the body of a part; weak names
from a geometric signature, printed with a weak mark.

## Tasks
T-439 the lexer; T-440 string decoding; T-441 the parser. Then layer 3, after its prototype.
