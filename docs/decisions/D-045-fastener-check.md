# D-045: a fastener is checked for the face it goes into, not for its size

Date: 2026-11-27. Decided by the supervisor (Nick 2026-11-23: open design questions are the
supervisor's to decide and record).

## Question
What does `cad check FILE.asm` check about a `fastener ... into <instance>.<face>` statement?

## Decision
1. The face must exist in the instance's part (the lookup mates use) and lie on a cylinder or a
   cone. A missing face or a flat face is a finding (status 1), reported like a failing mate.
2. The fastener's size (D-044) is not compared with the hole's diameter.

## Why
A dangling fastener reference is the breakage a part change causes, the same as a dangling mate
(SPEC §6.4). A size rule would need to know whether the hole is tapped, clearance or a press fit;
the hole's type is in the part's `op hole`, but the link from a face back to its op's type, and a
table of tap-drill and clearance sizes, do not exist yet. A threshold guessed here would be a hidden
tolerance.

## Alternatives
- Compare diameters with a ratio window (hole between 0.75 and 1.5 of the nominal size): catches
  gross mistakes, but the numbers are invented.

## Consequences
An M8 screw into a 3 mm hole passes. A size check can be added once holes expose their type and a
size table exists; it would use D-044's parsed diameter.

## Enforcement
ctest `model_asm_fastener_check` (tests/unit/model/asm_fastener_check_test.cpp).
