# D-043: `cad diff` looks for broken mates in the assemblies named with `--asm FILE`

Date: 2026-11-27. Decided by the supervisor (Nick 2026-11-23: open design questions are the
supervisor's to decide and record).

## Question
SPEC §6.4 wants a part's diff to report the mates it breaks downstream. A part file does not know
which assemblies use it. How does `cad diff` find them?

## Decision
1. The plain form takes `--asm FILE`, any number of times. Each named assembly is read; where one of
   its `use` statements names the NEW file (D-042), the mates the change breaks (D-041) are printed
   as `breaks mate a↔b in FILE`, per assembly in the order given.
2. No assembly is searched for. Without `--asm` the diff is exactly what it is today.
3. The git driver form does not take the option (git fixes its arguments). Giving it assemblies is
   left open; an environment variable or a project file listing the assemblies are the candidates.

## Why
Output must not depend on what else lies in the folder (D-004), and a recursive search for `.asm`
files on every diff is slow in a large tree and surprising. A project has few assemblies; a script
or CI job names them once.

## Alternatives
- Search the part's folder and its parents for `*.asm`: implicit, depends on the working directory
  and on stray files, needs directory listing in the program.
- A separate `cad impact` command: SPEC says the report belongs in the part's diff.

## Consequences
The requirement is met only when the caller passes the assemblies; `git diff` through the driver
shows no impact lines until point 3 is decided. Flagged for Nick.

## Enforcement
ctest `cli_diff_asm_args` (the option); the tests of the later wiring tasks.
