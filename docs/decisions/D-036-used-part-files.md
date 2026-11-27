# D-036: a used part's path is taken from the assembly file's directory, and each use is built

Date: 2026-11-26. Decided by the supervisor (Nick 2026-11-23: open design questions are the
supervisor's to decide and record).

## Question
`use part bracket from "parts/bracket.part"` (D-031) names a file. Relative to what, and what
happens when the file is missing or does not build?

## Decision
1. The path is taken from the directory of the assembly file, not from the directory the command
   runs in: `cad bom work/enclosure.asm` opens `work/parts/bracket.part`. The file path is the
   assembly path up to and including its last `/`, followed by the use's path as written; an
   assembly path with no `/` gives the use's path unchanged. Nothing is normalised (`..` stays).
2. Every `use` is read and built on its own, in the order of the `use` statements, also when two
   uses name one file.
3. The first use that fails ends the load with one compiler-style line:
   - the file cannot be read: at the `use` statement, in the assembly file —
     `enclosure.asm:3:3: error: use: cannot read 'parts/lid.part'`;
   - the file does not parse, is not a `part`, or does not build: at the place in the part file,
     with the part file's path — the line `cad build` would print for that file.
4. Code that loads the files takes a reader function (path in, text out) instead of opening
   files, so it is tested without a disk; only app/cad.cpp touches the file system.

## Why
A project is moved, cloned and built from other directories; paths that hang off the assembly
file keep working, paths that hang off the working directory do not. An error in a part file is
fixed in that file, so the line points there and an editor can jump to it. Reading each use
separately keeps the result one-to-one with the uses; the cost of a second build is small next to
the confusion of a cache keyed on path spelling.

## Alternatives
- Paths relative to the working directory: breaks as soon as the command runs elsewhere.
- Collecting every failing use: one line at a time is what every other command does, and later
  failures are often consequences of the first.

## Consequences
A part used under two names is built twice. A pinned `rev` is not checked against anything yet.

## Enforcement
`cli_asm_parts` (T-337).
