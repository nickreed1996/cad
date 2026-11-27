# D-049: `cad check` warns once per neutral op of a part with a process: `warn op chamfer "c": no process assigned`

Date: 2026-11-27. Decided by the supervisor (Nick 2026-11-23: open design questions are the
supervisor's to decide and record).

## Question
SPEC §4.1.1: neutral ops in a part with a declared process MUST appear in `cad check` as "no process
assigned" (a warning, not an error). What exactly is printed, where, and does it affect the result?

## Decision
1. One line per process-neutral op (`extrude`, `revolve`, `sweep`, `loft`, `shell`, `fillet`,
   `chamfer`, `boolean`, `mirror`) of a part that has a `process` statement, in op order:
   `warn op <kind> "<name as written>": no process assigned`.
2. The lines come first in the report, with and without `--all`.
3. They are not checks: the count line and the exit status ignore them.
4. A part with no process keeps its single notice and gets no per-op line.

## Why
The SPEC wants the gap visible but not failing. A line per op points at the statement to revisit.
Printing it only with `--all` would hide it from the default run CI uses.

## Alternatives
- A check result of a new "warning" severity in the checks list: needs a third state through the
  check module, the report and `cad diff --checks`; more than the SPEC asks.
- Exit status 1: makes every chamfered milled part fail CI.

## Consequences
`cad check` output for parts that mix a process with neutral ops gains lines at the top; scripts
that compare the whole output see them. No way yet to acknowledge a warning (say "this chamfer is
intended").

## Enforcement
ctest `cli_check_neutral_ops` (tests/unit/cli/check_neutral_ops_test.cpp).
