# D-034: a mate is `mate <kind>(<instance>.<face>, <instance>.<face>)`

Date: 2026-11-26. Decided by the supervisor (Nick 2026-11-23: open design questions are the
supervisor's to decide and record).

## Question
SPEC §6.2: mates MUST reference generative names, `mate concentric(base.mount[1].bore,
lid.hole[1].bore)`. Which kinds exist, what is a reference exactly, and what does a mate do to the
positions the `instance` statements already give?

## Decision
1. The form is the SPEC's: one call with two positional references.

       mate concentric(base.mount[1].bore, lid.hole[1].bore)
       mate coincident(base.top_face.floor, lid.stock.bottom)

2. A reference is `<instance>.<face>`: everything before the FIRST `.` is the name of an
   `instance` of the same assembly, everything after it is a face name of that instance's part,
   spelled as `cad names` prints it (spaces do not count: `slot.corner[+X + Y]` is
   `slot.corner[+X+Y]`). Instance names are lowercase identifiers (D-032), so the first `.` always
   ends the instance.
3. Kinds, first version: `concentric` (two cylindrical or conical faces share an axis) and
   `coincident` (two plane faces lie in one plane, facing each other). More kinds (`distance`,
   `parallel`) are later decisions; an unknown kind is an error, not ignored.
4. The two sides must be two different instances.
5. A mate is a CHECKED statement, not a solver input: every instance already has its position
   from `at(...)` and `rotate(...)` (D-032), and a mate states what must be true of those
   positions. `cad` verifies each mate against the placed parts and reports the ones that do not
   hold. No constraint solver moves anything.

## Why
- Point 5: explicit positions make an assembly's geometry a pure function of its text — the same
  file always gives the same placement, a diff of a moved part is one changed line, and there is
  no solver whose answer can flip between runs or versions (SPEC §1, determinism). The mate still
  does its job in version control: when a part's change renames or moves a mated face, the mate
  fails and names both sides (SPEC §6.4, `breaks mate base↔lid`).
- A solver that derives positions from mates can be added later as a tool that WRITES `at(...)`
  lines; the file format would not change.

## Consequences
The author writes positions by hand (or with a tool). A mate that names a face that does not
exist is reported when the parts are loaded, not by the reader of the statement's form.

## Enforcement
`model_asm_mates` (T-332) for the form; the mate checks' own tests when they exist.
