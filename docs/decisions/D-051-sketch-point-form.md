# D-051: a sketch point is written `point a(0, 0)`; line names are reserved

Date: 2026-11-27. Decided by the supervisor (Nick 2026-11-23: open design questions are the
supervisor's to decide and record). Amends D-050. Design note: docs/algorithms/sketch.md.

## Question
D-050 wrote a point as `point a (0, 0)` and said the grammar needs nothing new. Checked on main with
the parser before writing the reader: a name followed by `(` is a call, with or without the space, so
the statement has ONE argument, the call `a(0, 0)`, and `cad fmt` rewrites the line to
`point a(0, 0)`. What is the form?

## Decision
1. The form is `point <name>(<u>, <v>)`: the statement's one argument is a call whose callee is the
   point's name and whose two positional arguments are its drawn coordinates. This is what the parser
   already gives and what the formatter already prints; D-050's examples are changed to match.
2. A point may not be named `e` followed only by digits (`e1`, `e12`): those are the names of the
   lines (D-050, SPEC §4.2.1). The reader refuses such a point by name.
3. A length that starts with a sign cannot follow a name: `distance a b -w` is read by the grammar as
   `distance a (b - w)`. A distance is positive, so no correct file needs it; the reader sees two
   arguments of the wrong kind and refuses the statement's form. Constraints added later that take a
   signed value (`angle`) must put the value where no name precedes it, or in a call; that is theirs
   to decide.

## Alternatives
- `point a at(0, 0)`, like an instance's `at(x, y, z)` (D-032): one more word on every point of every
  sketch, for no information.
- `point a = (0, 0)`: reads as a parameter (D-010), and a drawn position is not a value the file
  defines; it is a starting point.
- Changing the grammar so that a space before `(` ends the name: every existing call written with a
  space would change meaning, and the formatter would have to keep spaces it now normalises.

## Consequences
The grammar and the formatter are untouched. A point reads like the mathematical notation A(0, 0).

## Enforcement
The acceptance tests of the sketch reader parse real text, so the form is the one the parser gives.
