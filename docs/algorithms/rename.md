# Renames: `cad mv` and the `was` record

Design note for SPEC §3.5 (M6). Decision: D-013. Status: phase 1 tasks written (see the end).

## The record
    op pocket "wire_slot" {
      was "cable_slot"
      setup top
      ...
    }
`was` takes one String: the op's old base name (no `[1..4]` pattern). Newest first when there are
several. The build does not read it; the face names follow the current name (`wire_slot.floor`).

## `cad mv FILE OLD NEW`
OLD and NEW are base names (`cable_slot`, `mount`). The command:
1. parses FILE (the parse error line otherwise) and requires a part;
2. finds the op of the root block whose name's base (the text before '[', or all of it) is OLD
   (`no op named 'OLD'` otherwise);
3. checks NEW: a valid base name (a-z, 0-9, '_', not starting with a digit, not `stock`), different
   from OLD, and not the base of another op of the block;
4. edits the text, from the end of the file backwards so positions stay valid:
   - the record: when the op's `{` is the last thing on its line (a comment may follow), a new line
     `<indent>was "OLD"` after that line, indent = the op's column - 1 plus two spaces; otherwise
     (a one-line block) ` was "OLD";` right after the `{`;
   - the name: inside the op's String argument, the base OLD is replaced by NEW; a pattern such as
     `[1..4]` stays;
5. writes the file only if every step succeeded. Nothing else in the file changes: no reformatting.
"Every reference in the project" (SPEC §3.5.1) is, in phase 1, the op name itself: nothing else in a
part file refers to an op by name. Assemblies (M7) will add mates that name faces; `cad mv` will then
update them too.

## The source diff
In each block, after statements are matched by key: an old `op` whose key found no match pairs with
the first unmatched new `op` that has a `was` statement whose base equals the old op's base. That
pair is one change of kind `renamed` (old head, new head), written
`~ op pocket "cable_slot" → pocket "wire_slot" (renamed)`; its blocks are compared as usual and it
takes part in the move detection like any matched pair. `was` statements are left out of every
block before matching, so adding the record does not show as an added statement.

## The face and check levels
The renames of a part are the pairs (old base, new base) from every `was` line of every op of the new
version's root block. Before comparing, each old face name whose op part (the text before the first
'.' or '[') is an old base gets the new base instead (`cable_slot.corner[+X+Y]` →
`wire_slot.corner[+X+Y]`, `mount[2].bore` with `was "mount"` in op "hole_m5[1..4]" →
`hole_m5[2].bore`); the check results' entity names are mapped the same way. A renamed op whose
geometry did not change then shows no face or check changes.

## Phase 1 tasks
1. T-185 `diff/tree_diff.hpp`, `diff/diff_text.hpp`: the `renamed` change, `was` skipped.
2. T-186 `diff/renames.hpp`: op_renames and rename_face; `cad diff --faces` and `--checks` apply them.
3. T-187 `cli/mv_cmd.hpp`: parse_mv_args and rename_op (the text edit).
4. T-188 `cad mv` in app/cad.cpp.
