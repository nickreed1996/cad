# D-033: `op chamfer` is `edge_break`'s cut without a setup

Date: 2026-11-26. Decided by the supervisor (Nick 2026-11-23: open design questions are the
supervisor's to decide and record).

## Question
SPEC §4.1 lists `chamfer` among the process-neutral ops (shape only) and `edge_break` among the
process-native ones. `edge_break` exists (D-027, D-030). What is `op chamfer`?

## Decision
1. The same statements minus `setup`, and the same cut:

       op chamfer "lead_in" {
         edge m.bore & stock.top
         size 0.5
       }

   `edge` is the edge reference `a & b` (D-027); `size` is the setback in both faces. A full-circle
   rim between a plane face and a coaxial cylinder, or a straight edge between two plane faces —
   whatever `edge_break` cuts, with the same refusals (EdgeBreakError, the same words in the
   build's messages).
2. No setup is read and none is needed: the op says what shape the part has, not how it is made.
   So `wrong_side` cannot happen, an upright edge of a plate needs no side setup, and a part with
   no process and no setup at all (an extrude or a revolve) can be chamfered.
3. The neighbour test stays (`blocked`): it protects the body's validity, not a tool.
4. The new face is `<op>.chamfer`, as for `edge_break`: the same face of the same cut has the
   same role whichever op made it, and a file can switch between the two ops without renaming
   what refers to the face.
5. One edge per op; a pattern is refused (as `edge_break`).
6. A `setup` statement in an `op chamfer` is an error of the build's statement table (the op does
   not take it), so nobody believes a setup is being checked.

## Why
One cut, two intents. `edge_break` is a machining step and is checked against its setup;
`chamfer` is design intent and is not. Sharing the runner keeps the two from drifting apart.

## Consequences
A chamfer on a machined part says nothing about how it is reached; `cad check` gains no result
for it until a rule for process-neutral ops on a part with a process exists (SPEC §4.1's
"no process assigned" warning, later).

## Enforcement
`model_run_chamfer` (T-330); the build's tests when it is wired in (next task).
