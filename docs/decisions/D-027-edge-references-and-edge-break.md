# D-027: an edge is written `face & face`; `op edge_break` starts with round edges

Date: 2026-11-25. Decided by the supervisor (Nick 2026-11-23: open design questions are the
supervisor's to decide and record).

## Question
SPEC §4.1 lists `edge_break`, `chamfer` and `fillet` in the MVP operation set, and SPEC §3.1 says
an edge is named by the two faces it separates (`cable_slot.floor & cable_slot.wall[+X]`). The
lexer has the `&` token but the parser rejects it. How is an edge written in a part file, and
where does `edge_break` start?

## Decision
1. An edge reference is an expression: `a & b`, with `a` and `b` face names written as they print
   (`mount[3].bore`, `top_face.floor`, `stock.side[1]`). `&` is a binary operator with the lowest
   precedence, below `+` and `-`, left-associative, formatted with one space each side. It is
   allowed wherever an expression is; what a statement does with it is that statement's business.
   It never evaluates to a number (`unsupported`, reported at the `&`).
2. The order of the two faces carries no meaning: `a & b` and `b & a` are the same edge.
3. `op edge_break` (first version) takes one edge and one size:

       op edge_break "deburr" {
         setup top
         edge mount[1].bore & top_face.floor
         size 0.5
       }

   It cuts a 45 degree chamfer whose two legs are `size` long. The new face is `<op>.chamfer`.
4. First version: the edge must be a full circle between a plane face and a coaxial cylinder — the
   mouth of a round hole, or the rim of a round boss or shaft end. The kernel step is the one a
   countersink uses (D-026): split the cylinder's wall with a circle and turn the part next to the
   edge into a cone. Any other edge is refused with a word that says so, until straight edges and
   blends get their design note (SPEC §8: fillets and chamfers are "hard parts").

## Alternatives
- A call, `edge(a, b)`: SPEC §3.1 already prints edges as `a & b` in check and diff output; the
  file should read the same way.
- Selecting edges by position or by index: SPEC §3.1.2 forbids names that depend on numbering.
- A separate token-level rule only inside `edge` statements: the expression grammar would then
  depend on the keyword before it, and the formatter would need the same special case.

## Consequences
`a & b` parses in any statement, so a misplaced one is reported by whatever reads that statement
(for a length: `eval`), not by the parser. Patterns of edges (`mount[*].bore & top_face.floor`)
and several edges in one op are later steps.

## Enforcement
`lang_edge_ref` (T-309) for the syntax; the tasks that follow for resolving the two names to an
edge of the body and for the op.
