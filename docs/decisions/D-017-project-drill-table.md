# D-017: the project drill table is `drill <diameter>` statements

Date: 2026-11-23. Decided by the supervisor (Nick 2026-11-23: open design questions are the
supervisor's to decide and record).

## Question
SPEC §5.4: "standard thread and drill sizes only (from a project table)". `cad check` has a
built-in drill table (T-234) and checks drilled holes against it (T-243). A shop stocks its own
set of drills; the SPEC gives the project table no syntax.

## Decision
1. One statement per size, in a rule file or in a part's process block, next to `tool` and `rule`:

       rules mill_3axis {
         units mm
         drill 3.3
         drill 4.2
         drill 0.25in
       }

   The value is a length (a plain number is in the file's unit), finite and > 0.
2. The sizes add up across levels in the usual order (project file, then the part's process
   block), kept in the order written; a size already in the table (within `kDrillTol`, 1e-6 mm)
   is not added twice.
3. With at least one `drill` statement the table REPLACES the built-in one: a drilled hole passes
   `drill_size` only if its diameter is a listed size, and `required` is the nearest listed size.
   With none, the built-in metric and inch table applies as before.
4. Threads keep their built-in table for now; a project thread table is a separate decision.

## Why one statement per size
A table as one list (`drills [3.3, 4.2, ...]`) changes as a whole line when one drill is added,
so two people adding different drills conflict in a merge. One statement per size diffs and
merges line by line, uses the existing statement and value syntax (no list form to add to the
grammar), and reads like the `tool` and `rule` statements beside it.

## Why the table replaces the built-in one
"Only the drills we stock" is the point of a project table. If the listed sizes were added to the
built-in ones, a shop could never say that 5.1 mm is not available. A shop that wants the standard
series plus two specials lists them — the file then says exactly what is allowed.

## Tasks
- T-250: `RuleSet::drills` and the `drill` statement in `apply_rules`.
- then: `drill` accepted in a process block (part_statements) and named in rule error lines;
  `hole_results` checks against the table when it is not empty (note "project table").
