# Three-way merge: combining two edits of one part file

Design note for `cad/diff` (M7, SPEC §7.2). Status: phase 1 tasks written (see the end).

## Why not git's line merge
A line merge conflicts when two edits touch neighbouring lines and silently accepts two edits that
do not touch but do not fit (both sides add an op with the same name; one side deletes an op the
other edited two lines further down). SPEC §7.2.1 asks for a merge on the op list and the
parameters, with the op name as identity: the same statement matching the source diff uses
(docs/algorithms/diff.md), applied to three trees — the common ancestor (**base**), **ours** and
**theirs**.

## Same statement, unchanged statement
- Two statements of two versions are the same statement when the source diff would pair them: equal
  key in their blocks, or an old `op` and the new `op` whose `was` record names it (D-013). The
  merge does not drop `was` statements from a block: they are ordinary statements here (key `was`),
  so a rename made on one side brings its record with it.
- The **signature** of a statement is its head text, plus the mark ` {` when it has a block. Two
  statements are **equal** when their keywords and signatures are equal and their blocks have the
  same number of statements, equal pairwise in order. Comments and layout never count.

## One statement, three versions
For a statement present in all three (so, sa, sb), the first rule that applies:
1. theirs equal to base: ours, whole. 2. ours equal to base: theirs, whole. 3. ours equal to
theirs: ours, whole (both made the same edit).
4. Otherwise both sides changed something inside it. The head comes from the side that changed the
   signature (ours if neither or both the same); when both changed it differently, that is a
   conflict — **structural** for an `op` (kind or name: two different renames), **parameter** for
   anything else (`depth 8` → `10` and → `12`) — and ours is kept. The blocks are then merged as
   below, whatever the head said.

## One block, three versions
With the base block's statements matched to ours and to theirs:
- deleted on both sides: gone. Deleted on one side and equal to base on the other: gone. Deleted on
  one side and changed on the other: **structural conflict** (SPEC §7.2.2: one side deletes an op
  the other edits); the changed statement is kept.
- present in all three: merged as above.
- added on one side: kept. Added on both sides with the same key: once when the two are equal, else
  a **structural conflict** (two different statements claim one name); ours is kept.

A rename with its record merges with an edit of the same op made on the other side: the head and the
`was` line come from the renaming side, the edit from the other. SPEC §7.2.2 lists "renames an op
the other side edits" among the structural conflicts; that is what happens without the record (the
rename is then a deletion and an addition). With the record the two changes do not overlap, and
§7.2.3 says changes that do not overlap merge. Decided by Nick 2026-11-23 (D-014): they merge; a
real collision — the merged file no longer builds — is flagged by the semantic check.

## The order of the merged block
The order of ops is the recipe, so the merge must not invent one.
- **Anchors**: statements present in all three that neither side moved (kept by the source diff's
  move rule, base → ours and base → theirs). They have the same relative order everywhere and cut
  each side's block into gaps: before the first anchor, between two anchors, after the last.
- Every other surviving statement is **placed** by one side or by both: by the side that added it or
  moved it; by both when both added it (equal) or both moved it. A statement that survives on one
  side only is placed by that side.
- Per gap, with the statements ours placed there (in ours' order) and those theirs placed there:
  a statement placed by both in the same gap is taken once; in two different gaps it is an **order
  conflict** and stays where ours has it. If only one side placed statements of its own in the gap,
  that side's order is the gap. If both did, ours' come first, then theirs'; when both lists hold an
  `op`, that is an **order conflict** (SPEC §7.2.2: both sides insert ops at the same point). Whether
  the two orders build the same solid is not tested in phase 1: two ops at one point always conflict.
  Other statements (the lines inside an op, parameters) do not: their order is not the recipe.
Two edits on adjacent lines — different statements, or different gaps — never conflict (§7.2.3).

## The merged text
The three inputs are first put in canonical form (format_file), so every statement starts its own
line and a block's `{` ends its header line. The merged file is then put together from whole lines:
- a statement taken whole from one side: that side's lines from the line after the previous
  statement of its block (or after the block's `{`) to its own last line — so the blank lines and
  own-line comments above a statement travel with it, and so do the comments on its lines;
- a statement merged inside: the header line of the side its head came from, cut at its `{`; the
  merged children; the closing line; the own-line comments ours has after its last child stay.
The result is parsed and formatted once more, which settles blank lines and empty blocks. When
there is any conflict nothing is written: phase 1 has no conflict markers, the conflicts are listed
by entity name and the file is left as ours.

## Conflicts
A conflict records its kind (parameter, structural, order), `where` (the enclosing statements, as in
the source diff), the keyword, and the head text of the statement in base, ours and theirs (each may
be absent). **Semantic conflicts** (§7.2.2: the merged source is valid but does not build, or fails
a check both parents passed) are found by `cad merge`, which builds the merged text.

## Phase 1 tasks
1. T-195 `diff/merge_order.hpp`: the order of one block from the two sides' placements (on ids).
2. T-196 `diff/block_match.hpp`: equal statements; the matching of two blocks with the kept marks.
3. T-197 `diff/merge3.hpp`: the merge plan and the conflicts of three trees.
4. T-198 `diff/merge_text.hpp`: the merged text from the plan; T-199 `diff/merge_report.hpp`: the
   conflict lines.
5. T-200 `cli/merge_cmd.hpp`: the arguments, and the merged text or the conflict report from three
   file texts. T-201 `cli/merge_check.hpp`: the semantic conflicts (the merged part does not build,
   or fails a check both parents passed). T-202 `cad merge [-o OUT] BASE OURS THEIRS` in app/cad.cpp.

## git
    git config merge.cad.driver "cad merge -p %P %O %A %B"    (-p: T-205; without it, "cad merge %O %A %B")
    echo '*.part merge=cad' >> .gitattributes
git hands the driver the ancestor, ours and theirs as files and expects the result in ours' file
(%A) and a status of 0 for a clean merge. With a conflict `cad merge` leaves that file as ours had
it and returns 1, so git marks the path as conflicted; the conflict lines on stderr say what to
resolve by hand. Statuses: 0 merged, 1 conflicts, 2 bad usage or a file that cannot be read or parsed.
