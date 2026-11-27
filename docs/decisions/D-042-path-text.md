# D-042: two paths name the same file when their normalised text is equal

Date: 2026-11-27. Decided by the supervisor (Nick 2026-11-23: open design questions are the
supervisor's to decide and record).

## Question
To report the mates a part change breaks (SPEC §6.4, D-041), `cad diff` must know which `use` of an
assembly names the part being diffed. The use's path is relative to the assembly file (D-036); the
part's path is whatever the user or git passed. When are they the same file?

## Decision
Both are brought to one spelling by `normal_path` and compared as bytes: `.` and empty parts are
dropped, `..` takes back the part before it (kept when a relative path has nothing to take back,
dropped at the root), `/` is the only separator, no case folding, no file-system lookup.

## Why
The answer must not depend on the machine or on files existing: the old side of a diff may be a
temporary file or gone. A lexical rule is reproducible (D-004) and testable without a disk.

## Alternatives
- `std::filesystem::canonical` / `equivalent`: follows links and needs both files to exist; gives
  different answers on different machines.
- Compare the texts as written: `./a.part` and `a.part` would differ.

## Consequences
A part reached through a symbolic link, or an absolute path against a relative one, is not matched:
the impact line is then missing rather than wrong. Running the commands from the project root with
relative paths, as git does, always matches.

## Enforcement
ctest `cli_path_text` (tests/unit/cli/path_text_test.cpp).
