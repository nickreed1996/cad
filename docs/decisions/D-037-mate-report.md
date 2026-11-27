# D-037: how a checked mate is reported

Date: 2026-11-26. Decided by the supervisor (Nick 2026-11-23: open design questions are the
supervisor's to decide and record).

## Question
Mates are checked against the written positions (D-034). What does the user see?

## Decision
1. One line per mate, in the order of the `mate` statements, in the shape of `cad check`'s report
   lines plus the place of the statement so an editor can jump to it:

       ok   enclosure.asm:6:3: concentric(base.mount[1].bore, lid.hole[1].bore)
       FAIL enclosure.asm:7:3: coincident(lid.stock.bottom, base.stock.top): 0.5 mm apart
       FAIL enclosure.asm:8:3: concentric(base.m.bore, lid.pin.side[1]): lid has no face pin.side[1]
       3 mates checked, 2 failed

2. Only the failing lines are printed unless every line is asked for; the count line is always
   printed.
3. The reasons: `<gap> mm apart` (six decimals at most, trailing zeros removed), `needs two round
   faces` / `needs two plane faces` (the face is not the kind the mate needs), `the faces look the
   same way`, `<instance> has no face <name>`, `<instance> has no part`, and `bad tolerance`,
   `bad face`, `bad placement` for the cases the face test could not judge.
4. Every mate is reported, not only the first that fails: mates are independent statements, and a
   reviewer wants the whole list after a part changed.

## Why
`<instance> has no face <name>` is the downstream impact SPEC §6.4 asks for in words a part's
author can act on. The gap is a length because that is what the tests measure (T-334, T-336).

## Alternatives
- Compiler-style `error:` lines only: a failing mate is a finding about the design, like a failed
  manufacturing check, not a file that cannot be read.

## Consequences
The mate is printed from the record, so it is normalised (one space after the comma) and may
differ in spacing from the source line.

## Enforcement
`cli_asm_mate_report` (T-339).
