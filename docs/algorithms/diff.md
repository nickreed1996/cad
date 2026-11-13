# Source diff: what changed between two versions of a part file

Design note for `cad/diff` (M6, SPEC §7.1 "Source" level). Status: phase 1 tasks written (T-148 to
T-151, see the end of this note).

## Why not a line diff
A line diff reports formatting and position, not meaning: moving an op is a delete and an insert,
`depth 8.0` and `depth 8` differ, and a change inside an op is shown without the op it belongs to.
SPEC §2.7 makes the op name the op's identity and §7.1 asks for changes by entity:

    ~ op pocket "cable_slot": depth 8 → 10

The source diff compares two syntax trees statement by statement, matching statements by identity
(not by position) and comparing their canonical text (format_expr: one spelling per meaning), so the
result is the same however the files are laid out and whatever their comments say.

## Identity of a statement in its block
Each statement of a block gets a key:
- `op` whose second argument is a String: `op <base name>` (detail::parse_op_name's base, so
  `mount[1..4]` and `mount[1..6]` are the same op with a changed range); if the name does not parse,
  the whole string;
- `param` and `setup` whose first argument is a Name: `param <name>`, `setup <name>`;
- anything else: its keyword (`units`, `material`, `process`, `stock`, `depth`, ...).
Keys repeated in one block get `#2`, `#3`, ... on the second, third, ... occurrence, in block order,
so every key in a block is unique. Statements with the same key in the two versions are the same
statement. A changed keyword or a renamed op is a removal and an addition (renames are recorded with
`renamed from`, SPEC §3.5, a later task).

## Text of a statement
The head text of a statement is its arguments and value in canonical form: each argument with
format_expr, joined by one space, then ` = ` and the value when it has one (`wall = 2mm`, `8`,
`rect(center: (50, 30), size: (40, 12))`, `pocket "cable_slot"`). The keyword and the block are not
part of it. Two statements with the same key and the same head text are unchanged (their blocks are
compared separately).

## The diff of two blocks
For a block in each version (the part's body, then each matched statement's body, recursively):
1. Keys of both blocks. An old statement whose key is not in the new block is **removed**; a new one
   whose key is not in the old block is **added**. The rest are matched pairs.
2. **Moved**: the order of ops is the recipe (SPEC §2.2), so order changes are reported. With the
   matched pairs in old order and j[i] the new position of pair i, the pairs on one longest strictly
   increasing subsequence of j are kept in place and the others are moved. The subsequence is fixed
   exactly (D-004): len[i] = 1 + the largest len[k] over k < i with j[k] < j[i] (1 if none);
   prev[i] = the largest such k with len[k] == len[i] - 1 (none if len[i] == 1); the chain starts at
   the largest i with the greatest len and follows prev. Moving the first of three ops to the end
   reports one move, not two.
3. Each matched pair: **changed** if the head texts differ; then its blocks are compared the same way.
Output order: the removed statements in old order; then the new block in new order, each statement
giving its added or moved entry and then (for a matched pair) its changed entry and its children's
entries.

A change records: its kind; `where`, the enclosing statements below the root as `<keyword> <head>`
joined by ` / ` (`op pocket "cable_slot"`); the statement's keyword; the old and new head texts; and
the keys from the root down (for tools).

## Text form
One line per change:

    - <where>: <keyword> <old head>                 removed
    + <where>: <keyword> <new head>                 added
    ~ <where>: <keyword> <old head> → <new head>    changed
    > <where>: <keyword> <new head> (moved)         moved

(`<where>: ` is left out at the top level). An added or removed statement is one line; its block is
not listed (the op is new or gone as a whole).

## Later levels
- Identity (§7.1): build both versions and compare face names: appeared, disappeared, moved (the
  face's plane or axis shifted), split. Needs build_part (T-141).
- Geometry: volume and mass of both builds.
- Checks: rule results of both builds (after `check`).
- `cad diff A B` and the git diff driver (`.gitattributes`: `*.part diff=cad`, git calls the driver
  with the old and new files).

## Phase 1 tasks
1. T-148 `diff/stmt_text.hpp`: head_text and the display `<keyword> <head>`.
2. T-149 `diff/stmt_key.hpp`: statement keys and block keys with `#n`.
3. T-150 `diff/tree_diff.hpp`: Change, diff_trees (removed / added / moved / changed, recursive).
4. T-151 `diff/diff_text.hpp`: the text form.
Then `cad diff` and the identity level.
