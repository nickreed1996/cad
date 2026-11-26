# D-035: a purchased part is `fastener "<designation>" "<name>" into <instance>.<face>`

Date: 2026-11-26. Decided by the supervisor (Nick 2026-11-23: open design questions are the
supervisor's to decide and record).

## Question
SPEC §6.5: purchased parts SHOULD be expressible by standard designation (`ISO 4762 M5x12`)
without modeling them. The SPEC's example, `fastener "ISO 4762 M5x12" "screw[1..4]" into
left.mount[1..4]`, uses a range index the grammar does not have (D-031).

## Decision
1. One fastener per statement:

       fastener "ISO 4762 M5x12" "screw_1" into base.mount[1].bore
       fastener "ISO 4762 M5x12" "screw_2" into base.mount[2].bore

2. The designation is a string kept exactly as written; it must not be empty or blank. It is what
   the bill of materials prints and groups by. Reading it (standard, thread, length) to check the
   fastener against the hole is a later decision; an unknown standard will be a warning there, not
   an error here, because a designation only has to identify what is bought.
3. The name is a string that is a lowercase identifier (D-032's rule), unique among the fasteners
   AND the instances of the assembly: both are things placed in it, and a later statement may
   refer to either.
4. `into` and one reference `<instance>.<face>` (D-034's rule: the first `.` ends the instance
   name): the hole or thread the fastener goes into. A fastener goes into a part, not into another
   fastener.
5. Several fasteners in a pattern of holes are several statements for now; a pattern form is a
   later decision (it can reuse `pattern`, D-031 point 3).

## Why
A fastener is not modeled, so it has no faces and no transform of its own: its place is the
feature it goes into. One statement per fastener keeps each one a line in a diff and a row that
can be counted.

## Consequences
Four screws are four lines. The bill of materials can count fasteners by designation as soon as
it reads these records.

## Enforcement
`model_asm_fasteners` (T-333).
