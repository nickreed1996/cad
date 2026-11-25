# D-024: `type reamed` is a drilled hole finished to size; it has no drill-size check

Date: 2026-11-25. Decided by the supervisor (Nick 2026-11-23: open design questions are the
supervisor's to decide and record).

## Question
SPEC §4.1 lists reamed holes among the hole kinds. What does `type reamed` take, what does it
cut, and which checks apply?

## Decision
1. `type reamed` takes the op's own `diameter`, as `type drilled` does: the FINISHED diameter.
   The body is the same as a drilled hole of that diameter; the kind is an attribute
   (`HoleKind::reamed`), like a thread.
2. `drill_depth_ratio` applies as for a drilled hole: the hole is drilled before it is reamed, and
   the drill has to get there.
3. No `drill_size` result, with or without a project drill table: the finished size is the
   reamer's, not a drill's, and a reamed size (6.02, 5.98) is deliberately not a drill size. The
   pre-drill is the shop's choice and not in the file.
4. Later, not now: a tolerance or fit on the op (`fit H7`), and a project reamer table checked the
   way the drill and tap tables are (D-017, D-018).

## Alternatives
- A fit argument now (`type reamed H7`): needs the ISO 286 table and a place in the report; the
  kind alone already says what a drawing's "ream" says.
- Checking the size against the drill table: every reamed hole would fail it by design.

## Consequences
A part can say a hole is reamed, and `cad check` stops calling a reamed size a non-standard drill.
Until a reamer table exists nothing checks that the shop has that reamer.

## Enforcement
`check_hole_reamed` (T-290).
