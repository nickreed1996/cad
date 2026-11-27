# D-040: the bill of materials shows material and row mass on request, and says what its total leaves out

Date: 2026-11-26. Decided by the supervisor (Nick 2026-11-23: open design questions are the
supervisor's to decide and record).

## Question
SPEC §6.3 derives the bill of materials from the source, with part metadata. `cad bom` prints
quantities from the assembly's text alone. How do material and mass join it?

## Decision
1. The plain bill is unchanged and still opens no part file. The bill with masses is a second form
   with two more columns, `material` and `mass`, before `instances`; the program offers it behind an
   option (a later task) because it must read and build every used part.
2. `material` is the part file's material as written, `-` when it writes none.
3. `mass` is the mass of the whole row (one part's mass times its instances) as
   `number_text` and ` g`; `-` when the part has no material or one with no known density.
4. Fastener rows have `-` in both columns until designations are parsed (D-035).
5. A last line gives the total: `mass 308.606 g`, followed by `, K row(s) without a mass` when K
   rows have `-`. The total adds unrounded row masses in row order.

## Why
The existing output is used by scripts and tests and needs nothing from the disk; changing it would
break both and make a missing part file an error for a question that does not need it. A row total
answers "what does the assembly weigh"; the single-part mass is already in `cad build`. A total that
skipped parts without saying so would be read as the whole weight.

## Alternatives
- Always print the columns: breaks the current bytes and requires every part file to exist and build.
- Mass per part in the row: the reader multiplies; the total line would not match the column.
- 0 for an unknown mass: indistinguishable from a real zero and silently wrong in the total.

## Consequences
Two bill formats to keep aligned. Fastener mass is visibly missing until a designation table exists.

## Enforcement
ctest `cli_bom_mass` (tests/unit/cli/bom_mass_test.cpp).
