# D-032: an instance is `instance <part> "<name>" at(x, y, z) [rotate(<axis>, <angle>)]`

Date: 2026-11-26. Decided by the supervisor (Nick 2026-11-23: open design questions are the
supervisor's to decide and record).

## Question
SPEC §6's example writes `instance bracket "right" at (200, 0, 0) rotate z 180deg`. In the
statement grammar arguments are expressions set side by side, so `rotate Z -90deg` is the two
arguments `rotate` and `Z - 90deg`: a negative angle silently becomes a subtraction. And
`at (200, 0, 0)` already parses as the call `at(200, 0, 0)` (the formatter prints it so).

## Decision
1. Position and rotation are calls:

       instance bracket "left" at(0, 0, 0)
       instance bracket "right" at(200, 0, 0) rotate(Z, -90deg)

   `at` takes three lengths: where the part's origin goes, in the assembly's frame. `rotate` takes
   an axis, `X`, `Y` or `Z` (capitals, as in `access +Z` and `axis Z`), and an angle: the part is
   turned about that axis through its own origin, then moved to `at`. Arguments are positional.
2. `<part>` is the name of a `use part` statement of the same assembly. `<name>` is a string that
   is a lowercase identifier (the rule of a setup's name), because mates refer to an instance's
   faces as `left.mount[1].bore`; it is unique among the assembly's instances.
3. `at` is required: an instance with no position would stack silently on the origin.
4. The angle must carry a unit (`90deg`, `1.2rad`): a plain number is refused, because
   `rotate(Z, 90)` would be 90 radians. A whole number of quarter turns gives an exact matrix of
   0, 1 and -1 (T-326), so a part turned by 90 or 180 degrees keeps clean coordinates.
5. First version: at most one `rotate`. An orientation that needs two turns is a later decision
   (several `rotate` calls applied in order is the intended extension).

## Why
Calls keep each quantity inside its own brackets, so signs and arithmetic cannot leak between
arguments, and no grammar change is needed (D-031).

## Consequences
The SPEC example's `rotate z 180deg` is refused as a malformed statement, not misread.

## Enforcement
`model_asm_instances` (T-325), `model_asm_place` (T-326).
