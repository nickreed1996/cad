# D-013: A rename is recorded in the source as `was "<old name>"` in the op
Status: Accepted
Date: 2026-11-15

## Context
SPEC §3.5.1: renaming an operation must be an explicit action (`cad mv cable_slot wire_slot`), it
updates every reference, and it is recorded so diffs and merges show a rename rather than a delete
and an add. The op name is the op's identity (SPEC §2.7) and the root of its faces' names (§3.1), so
without a record a rename is indistinguishable from removing one op and adding another, and every
face of that op disappears and reappears in an identity diff. The record has to travel with the file
through git, review and merges.

## Decision
1. **The record is a statement in the op's block:** `was "<old name>"`, one String argument, the old
   op name as it was written (its base, without a pattern: `was "cable_slot"`, `was "mount"`).
   `cad mv FILE OLD NEW` adds it as the first statement of the block. Several renames give several
   `was` lines, newest first; they are never removed by the tools.
2. **The build ignores it.** An op reads its arguments by keyword and has no `was` argument, so the
   record changes nothing about the geometry or the face names (the faces are named after the op's
   current name).
3. **The diffs use it.** The source diff pairs an old op with the new op whose `was` names it (when
   no op kept the old name) and reports one `renamed` change instead of a removal and an addition;
   `was` statements themselves are not compared. The face and check levels map the old build's names
   through the records (`cable_slot.floor` is compared with `wire_slot.floor`).
4. **`cad mv` edits the text minimally**: the base of the op's name string and one inserted line. It
   does not reformat the file (`cad fmt` stays the user's choice), so a rename is a two-line diff in
   git.

## Alternatives
- A side file (`.cad/renames`) or git metadata: invisible in review, lost when a file is copied or
  merged on its own, and two sources of truth for one op's identity.
- A comment (`# was cable_slot`): comments carry no meaning by design (the formatter and the diff
  ignore them), so tools would have to parse comments.
- Guessing renames from similarity: SPEC §3.5.2 allows offering a "possible rename" but forbids
  assuming one.

## Consequences
- The grammar needs no change: `was "x"` is an ordinary statement (keyword, one argument).
- Old names stay in the file forever unless a person deletes the lines; that is the history the diff
  needs, and it is short.
- A `was` line that names an op still present in the same file is meaningless; the diff ignores it
  (an op that kept its name matches by name first). `cad mv` refuses to create one.
- Merges (M7) can use the same record to apply edits made under the old name.

## Enforcement
The diff tests (rename matching and the face and check levels) and the `cad mv` tests; the design
note docs/algorithms/rename.md lists the tasks.
