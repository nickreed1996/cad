# D-028: `op slot` is written as a tool path: `start`, `end`, `width`, `depth`

Date: 2026-11-25. Decided by the supervisor (Nick 2026-11-23: open design questions are the
supervisor's to decide and record).

## Question
SPEC §4.1 lists `slot` among the process-native ops, with no syntax. A slot-shaped pocket can
already be written (`op pocket` with `profile slot(center:, size:)`, T-214). What does `op slot`
take, and how does it differ?

## Decision
1. `op slot` describes the cut the way it is made — one pass of a tool between two points:

       op slot "cable" {
         setup top
         start (30, 30)
         end (70, 30)
         width 6
         depth 8
       }

   `start` and `end` are the centres of the two round ends (where the tool's axis starts and
   stops), in the setup's profile axes like every profile (D-012). `width` is the slot's width (the
   tool's diameter). `depth` is measured from the face the setup looks at.
2. The result is the same body and the same face names as the pocket with the equivalent slot
   profile (centre = the midpoint, length = distance + width): `floor`, `wall[<side>]`,
   `end[<side>]`. A slot and the equivalent pocket differ in how the source reads, not in geometry.
3. First version: `start` and `end` must differ along exactly one profile axis (the slot runs
   along u or along v). A slot at an angle is refused with a word that says so, until the recess
   ops take a skew ring (`skew_face` today). `start` equal to `end` is refused: that is a hole.
4. A point argument, `<keyword> (u, v)`, is read by one shared reader (`op_point`), so later
   statements that take a point read the same way: two lengths, plain numbers in the file's unit.

## Alternatives
- `op slot` taking `profile slot(...)`: a second spelling of `op pocket` with nothing of its own.
- `slot(start:, end:, width:)` as another profile form: possible later, but the op is where a
  machinist looks for a slot, and the statements read as the tool's move.
- `length` and `angle` from a start point: an angle needs trigonometry (D-004) and the skew ring.

## Consequences
The slot inherits the pocket's checks (corner radius at the ends, depth ratio, wall thickness)
because its faces have the same roles. The profile form of T-214 stays.

## Enforcement
`model_op_point` (T-315) for the point reader; the tasks that follow for the runner and the build.
