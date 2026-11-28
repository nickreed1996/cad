# D-052: how the build runs a sketch, and with which numbers

Date: 2026-11-28. Decided by the supervisor (Nick 2026-11-23: open design questions are the
supervisor's to decide and record). Follows D-050. Design note: docs/algorithms/sketch.md.

## Question
The solver takes a tolerance on the residuals, an iteration limit and a pivot tolerance for the
degrees of freedom, all "the caller's" (AGENTS.md rule 4). The build is the caller. Which values, and
what does running an `op sketch` do to the part?

## Decision
1. Running a sketch changes nothing in the part. The build reads and solves it only to report its
   errors at the sketch itself, in file order. An op that uses the sketch (`profile sketch(<name>)`)
   solves it again from the tree: the solve is deterministic, so both get the same bits, and the
   part's state needs no new member.
2. The solve tolerance is the body tolerance times `kSketchTolFactor` = 1e-3 (1e-9 mm at the
   default body tolerance of 1e-6 mm). A residual is a length; solving a thousand times tighter than
   the tolerance the kernel compares lengths with keeps the solve's error from ever deciding a
   geometric comparison.
3. At most `kSketchMaxIterations` = 100 steps. Measured: a rectangle drawn up to 20 mm off needs 4 to
   10; contradictory constraints never converge, and 100 steps of a sketch's size cost nothing.
4. The pivot tolerance of the degrees of freedom is `kSketchPivotTol` = 1e-6, a pure number: the
   entries of the matrix are direction cosines and ±1, so 1e-6 calls a coordinate free when no
   constraint depends on it by more than a millionth.
5. The three are named constants in `model/run_sketch.hpp`, used through one function,
   `solve_op_sketch`, so the build and every op that uses a sketch solve it with the same numbers.
6. A sketch's refusals are one list of numbers, `SketchError`: the points reader's own values (1 to
   7), the constraints reader's plus 10 (11 to 18), 20 for a tolerance that is not usable, 21 for
   not converged. A sketch with a range in its name is refused like any op that has no instances.
7. An under-constrained sketch builds. The warning that lists its free coordinates is `cad check`'s
   (SPEC §4.2.3).

## Alternatives
- Keeping solved sketches in the part's state: one more thing every runner and test carries, to save
  a solve that takes microseconds.
- A solve tolerance of its own in the file or on the command line: nobody could choose it better
  than "well below the body tolerance".
- An absolute 1e-9 mm: the same today, wrong the day the body tolerance is changed.

## Consequences
`cad build` reports a sketch's errors even when nothing uses the sketch. The three constants are the
only numbers of the sketch code that are not arguments.

## Enforcement
tests/unit/model/run_sketch_test.cpp checks the three values and that the tolerance follows ctx.tol.
