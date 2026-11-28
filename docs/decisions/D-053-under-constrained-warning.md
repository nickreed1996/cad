# D-053: the under-constrained warning of a sketch

Date: 2026-11-28. Decided by the supervisor (Nick 2026-11-23: open design questions are the
supervisor's to decide and record). Follows D-050 and D-052.

## Question
SPEC §4.2.3: an under-constrained sketch is a warning that lists its degrees of freedom. Who prints
it, when, and in what words?

## Decision
1. `cad check` prints it, one line per under-constrained sketch, in file order, before the check
   results and after the "no process assigned" lines (D-049):

       warn op sketch "outline": under-constrained: 1 degree of freedom: d.u
       warn op sketch "loose": under-constrained: 3 degrees of freedom: a.v, b.u, b.v

2. A degree of freedom is named by a coordinate, `<point>.u` or `<point>.v`: the free columns of the
   matrix of derivatives at the solved position, columns taken in file order (docs/algorithms/sketch.md).
   Constraining a listed coordinate always removes one.
3. Like the D-049 lines it is not a check: it is not counted in "N checks, M failed" and does not
   change the status. `cad build` does not print it; an under-constrained sketch builds, with the
   free points where they were drawn.
4. A sketch that is refused or does not solve gets no such line: `cad build` (and so `cad check`,
   which builds first) stops at its error.
5. It is printed for every sketch, used or not, with or without a process.

## Alternatives
- An error: a roughly positioned construction is legitimate while a part is being drawn, and SPEC
  says warning.
- Naming motions ("d slides along e3"): needs geometry reasoning beyond the rank; a coordinate is
  what the author can act on at once.

## Enforcement
tests/unit/cli/check_sketch_test.cpp (the lines) and the `cad check` test of the task that prints them.
