# D-044: a fastener designation is read as `<ISO|DIN> <number> <size>`

Date: 2026-11-27. Decided by the supervisor (Nick 2026-11-23: open design questions are the
supervisor's to decide and record).

## Question
D-035 keeps a fastener's designation as text and leaves reading it (standard, thread, length) to a
later decision. What form is understood?

## Decision
1. Three words separated by spaces: the organisation (`ISO` or `DIN`), the standard's number (1 to 6
   digits, no leading zero) and the size.
2. The size is `M<d>` or `M<d>x<l>` for a metric thread, `<d>` or `<d>x<l>` for a nominal size
   (washers, pins); `<d>` and `<l>` are plain decimal numbers in millimetres, greater than 0, at most
   six digits on each side of the point. Case is exact (`M`, `x`).
3. Anything else does not parse. The assembly still accepts and lists it (D-035); a check that needs
   the size reports a designation it cannot read as a warning, not an error.
4. The number's value is computed by a fixed formula (integer part + fraction digits / 10^k) so it is
   the same on every build (D-004).

## Why
It covers the SPEC's example and common metric hardware with a rule short enough to state exactly.
Strict spelling keeps the bill's grouping by text (D-035) from splitting one screw into two rows
unnoticed.

## Alternatives
- A table of known standards with their dimensions: needed for head sizes and masses, large, and not
  needed to compare a thread with a hole. Later.
- Lenient parsing (any case, units, extra words): guesses.

## Consequences
Inch fasteners, strength classes and materials are not understood yet. Fastener mass stays unknown
in the bill.

## Enforcement
ctest `model_fastener_designation` (tests/unit/model/fastener_designation_test.cpp).
