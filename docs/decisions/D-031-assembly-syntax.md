# D-031: assembly files use the statement grammar as it is

Date: 2026-11-26. Decided by the supervisor (Nick 2026-11-23: open design questions are the
supervisor's to decide and record).

## Question
SPEC §6's example is marked non-normative and does not parse: `@ v1.2` needs a token the lexer does
not have, and `left.mount[1..4]` a range index the expression grammar does not have. Extend the
grammar, or choose spellings that the grammar already takes?

## Decision
No grammar change. An `.asm` file is one `assembly "name" { ... }` statement whose body uses the
same statement form as a part (`keyword arguments`), with these statements:

    assembly "enclosure" {
      use part bracket from "parts/bracket.part" rev "v1.2"
      instance bracket "left" at(0, 0, 0)
      instance bracket "right" at(200, 0, 0) rotate(Z, 180deg)
      mate concentric(left.mount[1].bore, right.mount[1].bore)
      fastener "ISO 4762 M5x12" "screw" into left.mount[1].bore
    }

1. `use part <name> from "<path>" [rev "<text>"]`. `<name>` is a lowercase identifier (the rule of a
   setup's name) and is what `instance` statements refer to; it is an identifier, not a string,
   because it is used as one. `<path>` is relative to the assembly file, written with `/`, and ends
   in `.part`. The pinned revision is the word `rev` and a string instead of `@ v1.2`: it reads the
   same and needs no new token. What a revision resolves to is a later decision; until then it is
   recorded and compared as text.
2. A name is used once: two `use` statements with the same name are an error.
3. Ranges (`mount[1..4]`) are not added. A fastener or mate names one feature per statement; a
   pattern of them is a later decision that can reuse `pattern` rather than a new index form.
4. `instance`, `mate` and `fastener` get their own decisions' detail when their first task is
   written; the forms above are the intended ones and all parse today. `instance` is D-032.

## Why
- The grammar is frozen and versioned (docs/lang/grammar.md); every tool that reads a file (fmt,
  diff, merge) works on an `.asm` file today as long as it is ordinary statements. A new token and
  a new expression form for one non-normative example is a poor trade.
- `rev "v1.2"` diffs and merges like any other argument.

## Consequences
The SPEC example is not accepted verbatim; the example above replaces it in documentation. A file
written with `@` gets the lexer's ordinary error at that character.

## Enforcement
The readers' acceptance tests (first: `model_asm_uses`, T-324).
