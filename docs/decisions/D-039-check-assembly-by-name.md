# D-039: `cad check` checks an assembly when the file name ends in `.asm`, and refuses `--rules` for it

Date: 2026-11-26. Decided by the supervisor (Nick 2026-11-23: open design questions are the
supervisor's to decide and record).

## Question
`cad check FILE` checks a part's rules. How does a user check an assembly's mates (SPEC §6.2), and
what does `--rules FILE` mean then?

## Decision
1. No new command. `cad check FILE` checks an assembly when FILE's name ends in `.asm` (exact,
   lower case), and a part otherwise.
2. `--rules` with an assembly is a usage error (status 2, the message and the usage), reported
   before any file is read: `cad check: --rules does not apply to an assembly`.
3. `--all` prints the mates that hold too. The exit statuses are unchanged: 0 every mate holds, 1 a
   mate fails, 2 bad usage or the check could not run.

## Why
SPEC §8 lists one `cad check`, and the preamble fixes `.asm` for assembly files, so the name is a
reliable signal that is known before the file is opened. One command with one set of statuses lets
a pipeline run `cad check` over every file. A rule file is about one part's features; dropping the
option silently would hide a mistake, and an error now can be relaxed later, while a meaning
given now could not be taken back.

## Alternatives
- Decide by the root keyword: needs the file parsed first, so `--rules` could not be refused
  before reading, and a `.part` file that holds an assembly would change behaviour silently.
- A separate `cad mates` command: one more thing to remember and to wire into CI, for the same
  three statuses.
- Ignore `--rules` for assemblies: friendlier to a loop over all files, but silent.

## Consequences
A script that passes `--rules` to every file must skip assemblies. An assembly in a file not named
`.asm` gets a part's error message. If rules for the parts an assembly uses are wanted later,
`--rules` can be given that meaning without breaking anything that works today.

## Enforcement
ctest `cli_cad_check_asm` (tests/policy/check_cad_check_asm.cmake).
