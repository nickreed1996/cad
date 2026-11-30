# D-063: a reference to a removed face names the op that removed it

Date: 2026-11-30. Decided by the supervisor. SPEC §3.3.2: "A reference to a face that no longer exists
MUST be a build error naming the operation that removed it and suggesting candidates (faces with the
same role, nearby geometry)." Checked by hand 2026-11-30: `edge stock.top & stock.side[-Y]` after a
face mill and `edge stock.topp & ...` (a typo) both print `op "c": op: unknown_face`, nothing more.

## Decision
1. The build keeps a history of removed names. Before each op runs, the names of the live faces are
   taken (in face order); after the op succeeds, every one of them that no face carries any more was
   removed by that op. BuildResult.removed lists them in that order — op by op, and within an op in the
   face order before it — as {name, op index, op statement}. A name appears once (the first removal).
   On failure the list holds the ops before the failing one.
2. When an op that reads an edge reference (`edge_break`, `chamfer`, `fillet`) fails because a side
   names no live face (`unknown_face`), the error line keeps its words and adds what the name is:
   - removed: `op "c": op: unknown_face: stock.top was removed by op "top_face"; candidates:
     top_face.floor`
   - never there: `op "c": op: unknown_face: no face named stock.topp`
3. The candidates, in the order of the part's faces before the failing op, each once, at most five:
   first the live faces the removing op made (names starting with that op's name, up to any `[`,
   followed by `.` or `[`), then the live faces with the same role as the missing name (the text after
   its last `.`). "Nearby geometry" (SPEC) is left out: the faces the remover made are where its
   material went, and a role match covers a face renamed by a split; a geometric search would add a
   tolerance and an order to fix.
4. "candidates" is omitted when there are none.

## Alternatives
- Track every face's whole history (who made it, who split it, who absorbed it): what `cad explain`
  needs for §3.3.1 too, but much more than this error needs; the list of removals is enough here.
- Edit-distance suggestions for a name never there: useful for typos, but not what §3.3.2 asks; later.

## Consequences
- Assemblies (mates and fasteners naming faces of parts) still say only that a face is unknown; they
  can use the same history later.

## Tasks
The history in build_part (T-423); the line (T-424).
