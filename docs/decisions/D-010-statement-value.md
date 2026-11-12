# D-010: A statement may end in `= expression` (parameters)
Status: Accepted
Date: 2026-11-12

## Context
SPEC §2.5 writes named parameters as `param wall = 2mm`. The v0.1 grammar (docs/lang/grammar.md)
lexes `=` but rejects it in the parser ("reserved for later use"), because the uniform statement
shape — a keyword, juxtaposed arguments, an optional block — had no place for it. The parameter step
of the `model` track needs a syntax before it can start. Nick decided on 2026-11-12: use `=` for
parameters.

## Decision
The grammar's `statement` rule gains an optional value:

    statement = IDENT { argument } [ "=" expression ] [ block ] ;

A statement has at most one `=`, after its arguments and before its block, followed by exactly one
expression: its **value**. `param wall = 2mm` is the statement `param` with the argument `wall` and the
value `2mm`. The grammar still does not know keywords: any statement may carry a value, and `cad/model`
decides where one is allowed (for now only `param`, which requires exactly one Name argument and a
value). The canonical form writes ` = ` with one space on each side, after the last argument.

## Alternatives
- `param wall 2mm` (juxtaposed): no grammar change, but it reads as two arguments of equal standing
  and is not what SPEC §2.5 or most languages show; a person scanning a file expects `=` for a
  definition.
- `param wall: 2mm`: `:` already means a named call argument; reusing it at statement level would
  make `f(a: 1)` and `param a: 1` look related when they are not.
- `=` inside expressions (an assignment expression): would allow `a = b = c` and `f(x = 1)`, which
  nothing needs; keeping it at statement level keeps expressions side-effect free.

## Consequences
- Statement gains an optional value; the parser, the canonical formatter and every consumer of
  Statement must handle it (T-106).
- `&` stays reserved (edge selections).
- A value is a single expression; a tuple value is written `x = (1, 2)`.

## Enforcement
Parser and formatter tests (tests/unit/lang/parser_test.cpp, format_test.cpp); grammar.md is
normative.
