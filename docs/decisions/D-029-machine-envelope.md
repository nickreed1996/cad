# D-029: the machine envelope is `envelope block(x, y, z)`, checked once per setup

Date: 2026-11-25. Decided by the supervisor (Nick 2026-11-23: open design questions are the
supervisor's to decide and record).

## Question
SPEC §5.2 lets a process declaration give assumptions, the machine envelope among them. Nothing
reads one yet. How is it written, and what does `cad check` do with it?

## Decision
1. One statement, in a rule file or in a part's process block, like `tool` and `drill`:

       envelope block(400, 300, 250)

   The three lengths are the machine's travel along its own X, Y and Z (Z is the spindle). `block`
   is the same word as the stock's shape: the envelope is the box a workpiece must fit in. A later
   `envelope` statement replaces an earlier one (the part's process block is read after the rule
   file, so a part can override the project).
2. With an envelope, `cad check` adds one result per setup, rule `machine_envelope`, entity the
   setup's name. In a setup the part stands with the setup's access direction along the spindle, so:
   - the stock's extent along the access axis must fit the Z travel;
   - the other two extents must fit X and Y, in either order (the vice can be turned a quarter
     turn): the longer against the longer travel, the shorter against the shorter.
   The result reports the pair that is worst (largest extent minus travel), with a note that says
   which: `Z travel`, `long side` or `short side`:

       FAIL side: machine_envelope 300 > 250 (Z travel)

3. The stock is what is measured, not the finished body: it is what goes on the table.
4. No envelope statement: no result. The rule has no default; a machine's size is not something
   to guess.

## Alternatives
- `rule max_stock_x 400` and so on, three threshold rules: it hides that the three belong to one
  machine and cannot say "in either order".
- One result per part, comparing sorted sizes: it passes a part whose tall setup does not fit under
  the spindle.
- Three results per setup: three lines where one says it.

## Consequences
- A necessary test, not a sufficient one: fixtures, tool length and the travel a tool needs past
  the stock are not counted.
- Parts with no process have no stock and get no result.

## Enforcement
Tests of `envelope_check` (T-318), of the statement reader, and of `cad check` end to end.
