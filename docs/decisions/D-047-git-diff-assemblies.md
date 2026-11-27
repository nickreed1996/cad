# D-047: the git form of `cad diff` takes its assemblies from the environment variable `CAD_ASM`

Date: 2026-11-27. Decided by the supervisor (Nick 2026-11-23: open design questions are the
supervisor's to decide and record). Closes point 3 of D-043.

## Question
`cad diff --git ...` is called by git with a fixed argument list, so `--asm FILE` cannot reach it.
How does `git diff` show the mates a part change breaks (SPEC §6.4)?

## Decision
1. When the environment variable `CAD_ASM` is set, the git form reads it as a list of assembly files
   separated by `:` (empty pieces ignored) and treats them as `--asm` files, in that order. Paths are
   relative to the working directory, which for a git diff driver is the top of the working tree.
2. The part is matched by the path git names (the first argument), not by the temporary files.
3. The git form still always exits 0 and prints everything to stdout: an assembly that cannot be
   read or understood, or a side that does not build, is one line `cannot check mates: <reason>`
   after the diff, so one bad assembly never stops a `git diff`.
4. The plain form does not read the variable: it has `--asm`.

## Why
An environment variable is the one channel git passes through to a diff driver untouched. It can be
set once per shell, per CI job or per command (`CAD_ASM=enclosure.asm git diff`). The top of the
tree is where a driver runs, so project-relative paths in the variable and in `use` statements meet.

## Alternatives
- A project file listing the assemblies (e.g. `.cad/assemblies`): discoverable and versioned, but a
  new file format and a search for the project root; can be added later and feed the same code.
- `git config diff.cad.asm`: needs a `git` subprocess from inside the driver.
- Scanning the tree for `.asm` files: rejected in D-043.

## Consequences
Unset, nothing changes. A stale path in the variable shows as a `cannot check mates` line on every
part diff until fixed.

## Enforcement
ctest `cli_path_list` (the list); the wiring task's program test.
