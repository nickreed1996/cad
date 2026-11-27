# D-038: an assembly is in millimetres unless it says otherwise, and may have params

Date: 2026-11-26. Decided by the supervisor (Nick 2026-11-23: open design questions are the
supervisor's to decide and record).

## Question
`at(200, 0, 0)` in an assembly: 200 of what? A part must state its `units`; the SPEC's assembly
example has no such line.

## Decision
1. An assembly MAY have one `units <name>` statement, read exactly as a part's. With none, plain
   numbers are millimetres. A `units` statement that is wrong (a second one, a bad form, not a
   length unit) is an error, as in a part.
2. An assembly may have `param` statements, read exactly as a part's; `at(...)` and `rotate(...)`
   may use them.
3. The order of the checks is units, then params, then the instances in file order; the first
   failure is the one reported, and no placement is returned with it.

## Why
A part's numbers become metal, so the unit must be written; an assembly only places parts whose
own files already state their units, and the kernel unit is the millimetre (SPEC §1). Requiring
the line would make the SPEC's own example invalid. Params let one spacing drive several
instances.

## Alternatives
- Require `units` as in parts: stricter, but breaks the SPEC example and every assembly written so
  far (`cad bom` never asked for it).

## Consequences
An assembly of inch parts placed with plain numbers is placed in millimetres unless it says
`units in`.

## Enforcement
`model_asm_placements` (T-340).
