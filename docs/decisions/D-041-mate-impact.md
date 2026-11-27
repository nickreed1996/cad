# D-041: a part change breaks a mate when a face the mate names existed before and does not after

Date: 2026-11-27. Decided by the supervisor (Nick 2026-11-23: open design questions are the
supervisor's to decide and record).

## Question
SPEC §6.4: "A part change that breaks a mate reference MUST be reported in the part's diff as a
downstream impact (`breaks mate base↔lid in enclosure.asm`)". What exactly counts as breaking?

## Decision
1. A mate is broken by a change to a used part when one of its sides is on an instance of that part
   and names a face that the old part had and the new part does not have. Names are resolved by
   `named_face`, the rule `cad check FILE.asm` uses.
2. A name that did not resolve before the change is not reported.
3. Geometry is not judged: a face that moved keeps its mate "unbroken" here.
4. The line is `breaks mate <instance A>↔<instance B> in <assembly file>`, one per broken mate, in
   the order of the mate statements.

## Why
The SPEC speaks of the reference. The reference can be judged from the two versions of the one part
and the assembly's text; whether a mate still holds needs every other part built and placed, which
is `cad check FILE.asm`'s job and too slow and too fragile for a diff of one file. Reporting only
what this change did keeps the line meaningful in review.

## Alternatives
- Also report mates that stop holding geometrically: needs all parts of every assembly; left to
  `cad check`, and can be added as a second kind of line later.
- Report every dangling reference: repeats old breakage on every diff.

## Consequences
A change that moves a hole is silent in the part's diff as far as mates go; CI must still run
`cad check` on the assemblies. How `cad diff` finds the assemblies that use a part is still open
(a later task).

## Enforcement
ctest `model_asm_mate_impact` (tests/unit/model/asm_mate_impact_test.cpp).
