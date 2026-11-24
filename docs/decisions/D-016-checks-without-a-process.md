# D-016: a part with no process gets no manufacturing checks

Date: 2026-11-23. Decided by the supervisor (Nick 2026-11-23: open design questions are the
supervisor's to decide and record).

## Question
SPEC §5.1: "A part MUST be able to declare zero or more target processes. With none, only
geometric checks run." Since D-015 a part with no `process` can be built (it starts from an
`extrude`). `run_checks` ran every check on it with the default `mill_3axis` thresholds, because a
missing process block only meant "no overrides".

## Decision
1. Every check of phase 1 (docs/algorithms/checks.md: internal corners, reachability, floor and
   wall thickness, hole ratios, drill sizes) is a `mill_3axis` rule. A part that declares no process
   has not said it is milled, so none of them runs: `run_checks` gives no results and `ok` is true.
2. `ChecksRun::has_process` says which case it is, so `cad check` can print
   `no process: manufacturing checks not run` instead of a bare "0 checks, 0 failed", which would
   read as "all clear".
3. A project rule file is still read, and its errors are still reported: a broken rule file is
   wrong whichever part is checked.
4. "Geometric checks" has no members yet. The body's validity (closed, consistent topology) is
   already enforced by every op of the build, so a part that builds has passed it; a separate
   check result would repeat that. Process-independent checks (a minimum feature size, say) get
   their own decision when one is wanted.

## Why not the defaults
Running the mill rules with default tools on a part that never claimed to be milled reports
failures about a process nobody chose — a printed bracket has no tool radius in its corners. The
SPEC sentence says the same.

## Consequences
- `cad diff --checks`, `cad explain` and `cad merge` call `run_checks` too: for a part with no
  process they see no check results, which is consistent.
- §4.1.1's warning ("no process assigned" for a neutral op in a part WITH a process) is a
  separate thing and comes with extrude onto a body (D-015 item 4).
