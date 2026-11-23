# D-014: A recorded rename and an edit of the same op merge; a real conflict is flagged
Status: Accepted
Date: 2026-11-23

## Context
SPEC §7.2.2 lists "renames an op the other side edits" among the structural conflicts, while §7.2.3
says changes that do not overlap merge. With the rename record of D-013 (`was "<old name>"`) the two
changes do not overlap: one side changes the op's name and adds the `was` line, the other changes a
statement inside the block. The merge (docs/algorithms/merge.md, T-195 to T-202) was built to merge
them, and the question of which SPEC paragraph wins was left open for Nick.

## Decision
Nick, 2026-11-23: merge them, as long as it causes no problem — "this is like renaming a file, and
changing a function in the file. They do not necessarily conflict with each other. If there is a
necessary conflict then we should operate differently and flag it."

1. A rename with its record on one side and an edit of the same op on the other merge cleanly: the
   head and the `was` line from the renaming side, the edit from the other.
2. A conflict is reported only when the two changes really collide:
   - both sides change the op's name to different names, or the same statement to different
     values (the ordinary rules of merge.md);
   - a rename WITHOUT a record, which is a deletion and an addition, against an edit: a structural
     conflict, as §7.2.2 says — the tool cannot know the two ops are one;
   - the merged file does not build or fails a check it passed before (the semantic check of
     `cad merge`, T-201) — for example the other side's edit uses the old name.
3. §7.2.2's line is read as the case without a record.

## Alternatives
- Always a conflict (§7.2.2 literally): safe, but it makes every rename expensive on a busy file,
  which pushes people not to rename — against SPEC §3.5.
- Merge silently with no semantic check: a reference to the old name added on the other side would
  slip through.

## Consequences
Renames are cheap to merge. The semantic check is what catches the rare real collision, so
`cad merge` must keep building the merged file.

## Enforcement
The merge tests of T-197 to T-202 (a recorded rename against an edit merges; an unrecorded one
conflicts) and the semantic check of T-201.
