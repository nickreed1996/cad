# D-018: the project tap table is `tap "<thread>"` statements

Date: 2026-11-24. Decided by the supervisor (Nick 2026-11-23: open design questions are the
supervisor's to decide and record).

## Question
SPEC §5.4: "standard thread and drill sizes only (from a project table)". D-017 gave drills their
project table and left threads on the built-in ISO table (`kMetricThreads`, 21 rows). A shop
stocks only some taps; a part that asks for M10x1.25 where only M10x1.5 is on the shelf should
fail `cad check`.

## Decision
1. One statement per thread, in a rule file or in a part's process block, next to `tool`, `rule`
   and `drill`:

       rules mill_3axis {
         tap "M3"
         tap "M4"
         tap "M5x0.8"
       }

   The string is a thread the same way `type tapped "..."` names one: the full name or the coarse
   name of a row of the built-in table, exact bytes. Anything else is an error in the rule file
   (`unknown_thread`), not a silent entry that could never match.
2. The table stores the thread's full name ("M5" is stored as "M5x0.8"), in the order written; a
   thread already listed is not added twice. Levels add up in the usual order (project file, then
   the part's process block).
3. With at least one `tap` statement a tapped hole gets a second check result, `tap_size`, which
   passes only if its thread is listed. With none there is no such result: a part only builds
   with a thread of the built-in table, so the result could never fail and would be noise in
   every report and every check diff.
4. Inch threads and user-defined threads (a name with its own major diameter, pitch and tap
   drill) stay out: they need rows in the build's thread table first, which is a separate
   decision.

## Why the same shape as the drill table
One statement per entry diffs and merges line by line (D-017). A string, not a bare word, because
thread names contain `.` and `x` forms the expression grammar does not read as one token, and
because the op already writes the thread as a string.

## Why `tap_size` appears only with a table, unlike `drill_size`
A drilled hole can have any diameter, so the built-in drill table is a real check with a real
failure. A tapped hole's thread is already restricted to the built-in table by the build.

## Tasks
- T-267: `RuleSet::taps` and the `tap` statement in `apply_rules`.
- then: `tap` accepted in a process block (part_statements) and the two new errors named in rule
  error lines; `hole_results` adds `tap_size` when the table is not empty; the report line.
