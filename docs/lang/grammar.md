# Part-file grammar (v0.1)

The text format of `.part` and `.asm` files (SPEC.md §2). This file is normative: the lexer and parser
in `src/cad/lang/` implement exactly this, and the canonical formatter (`cad fmt`) writes it.

## Design in one paragraph
Every line of a part file is the same shape: a **statement** is a keyword followed by arguments, and
optionally a `{ ... }` block of more statements. `units mm`, `depth 8`, `op pocket "cable_slot" { ... }`
and `process mill_3axis { stock block(100, 60, 20) }` are all statements. The grammar doesn't know which
keywords exist or where they're allowed; that is checked later by `cad/model` against the operation
specs. Keeping the syntax this uniform makes files easy to read, to format canonically, to diff
statement by statement, and for any AI to generate correctly.

## Lexical structure
Source is UTF-8. Positions are reported as 1-based line and column (column counts bytes).

| Token | Rule | Examples |
|---|---|---|
| Identifier | `[A-Za-z_][A-Za-z0-9_]*` | `pocket`, `mill_3axis`, `Z`, `corner_radius` |
| Number | `digits [ "." digits ] [ ("e"\|"E") ["+"\|"-"] digits ] [ unit ]` | `8`, `0.5`, `1e-3`, `10mm`, `30deg` |
| Unit | `[a-z]+` written directly after a number, no space | `mm`, `in`, `deg`, `rad` |
| String | `"` characters `"`, escapes `\"` `\\` `\n` `\t`, no raw newline inside | `"cable_slot"`, `"M5x0.8"` |
| Punctuation | `{ } ( ) [ ] , ; : . & = + - * /` | |
| Newline | `\n` (a preceding `\r` is ignored) | statement separator |
| Comment | `#` to end of line; not a token, but kept by the formatter | `# clears the M5 head` |

Rules:
- Spaces and tabs separate tokens and are otherwise ignored.
- A number must start with a digit: `0.5`, never `.5`. Signs are not part of numbers (`-3` is unary
  minus applied to `3`).
- The unit is lexed as part of the number token. Which units exist is checked later, not by the lexer.
- Identifiers are case-sensitive. There are no reserved words at the lexical level.
- Newlines inside `( )` or `[ ]` are ignored, so long argument lists can wrap.

## Syntax (EBNF)
```
file        = { sep } statement { sep } EOF ;            (* exactly one top-level statement: part or assembly *)
statement   = IDENT { argument } [ block ] ;
block       = "{" { sep } [ statement { sep { sep } statement } { sep } ] "}" ;
sep         = NEWLINE | ";" ;
argument    = expression ;
expression  = term { ( "+" | "-" ) term } ;
term        = unary { ( "*" | "/" ) unary } ;
unary       = [ "+" | "-" ] primary ;
primary     = NUMBER
            | STRING
            | path [ call_args ]
            | "(" expression { "," expression } ")" ;      (* parentheses or a tuple *)
path        = IDENT { "." IDENT | "[" expression "]" } ;  (* cable_slot.floor, mount[3].bore *)
call_args   = "(" [ call_arg { "," call_arg } ] ")" ;
call_arg    = [ IDENT ":" ] expression ;                  (* positional or named *)
```
`&` and `=` are reserved for later use (edge selections and parameter assignment) and are rejected by
the v0.1 parser if they appear.

Notes:
- A statement's arguments end at the first `{`, separator, or `}`. So `setup top { access +Z }` is the
  statement `setup` with argument `top` and a block containing `access +Z`.
- Juxtaposed arguments are separate: `type tapped "M5x0.8"` has two arguments, `tapped` and the string.
- A tuple has at least two elements; `(x)` is just a parenthesized expression.

## Example
```
part "bracket" {
  units mm
  material "6061-T6"
  process mill_3axis { stock block(100, 60, 20) }

  setup top { access +Z }

  op pocket "cable_slot" {
    setup top
    profile rect(center: (50, 30), size: (40, 12))
    depth 8
    corner_radius 3        # >= 6mm endmill radius
  }
}
```
Thread designations are strings (`"M5x0.8"`), because `M5x0.8` is not an identifier.

## Canonical form (what `cad fmt` writes)
Specified with the formatter task. In short: two-space indentation, one statement per line, `;` never
written, one space between arguments, no space inside parentheses, `, ` between list items, `: ` after
argument names, comments preserved on their own line or after a statement.
