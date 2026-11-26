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
statement   = IDENT { argument } [ "=" expression ] [ block ] ;   (* the value: D-010 *)
block       = "{" { sep } [ statement { sep { sep } statement } { sep } ] "}" ;
sep         = NEWLINE | ";" ;
argument    = expression ;
expression  = sum { "&" sum } ;              (* an edge named by the two faces it separates: D-027 *)
sum         = term { ( "+" | "-" ) term } ;
term        = unary { ( "*" | "/" ) unary } ;
unary       = [ "+" | "-" ] primary ;
primary     = NUMBER
            | STRING
            | path [ call_args ]
            | "(" expression { "," expression } ")"        (* parentheses or a tuple *)
            | "[" expression { "," expression } "]" ;      (* a list *)
path        = IDENT { "." IDENT | "[" expression "]" } ;  (* cable_slot.floor, mount[3].bore *)
call_args   = "(" [ call_arg { "," call_arg } ] ")" ;
call_arg    = [ IDENT ":" ] expression ;                  (* positional or named *)
```
`&` is the **edge reference**: it names an edge by the two faces that separate it, as in
`cable_slot.floor & cable_slot.wall[+X]` (SPEC §3.1, D-027). It is an ordinary infix operator that
binds most loosely, so `a + b & c` groups as `(a + b) & c` and `a & b + c` as `a & (b + c)`. It has
no value as a number: evaluating one is an error until the ops that take an edge exist.

A statement may end in `= expression`, its **value** (D-010): `param wall = 2mm` is the statement
`param` with the argument `wall` and the value `2mm`. At most one `=` per statement, after its
arguments and before its block, followed by exactly one expression. The grammar does not say which
statements may have a value; `cad/model` does (for now only `param`).

Notes:
- A statement's arguments end at the first `{`, separator, or `}`. So `setup top { access +Z }` is the
  statement `setup` with argument `top` and a block containing `access +Z`.
- Juxtaposed arguments are separate: `type tapped "M5x0.8"` has two arguments, `tapped` and the string.
- A tuple has at least two elements; `(x)` is just a parenthesized expression.
- A list has at least one element, and `[x]` is a list of one: brackets group nothing, so `[x]` stays
  a list and `skip [2]` is the same shape as `skip [2, 5]`, while `(x)` must mean `x` because
  parentheses group too. A `[` directly after a name is an index, so `m [2]` is `m[2]`. There is no
  empty list: `[]` is an error at `]`, and a statement with no items is written by leaving the items
  out.
- A value ends where an argument ends: `param a = 2 3` is an error at `3` (one expression only), and
  `x = 1 = 2` is an error at the second `=`.

## Example
```part-source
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

`cad fmt` writes it as the first example under Canonical form below.

Parameters are statements with a value (D-010):

```part-source
part "plate" { param wall=2mm; param slot = wall*3 + 1in
  op pocket "slot" { depth slot }
}
```

```part
part "plate" {
  param wall = 2mm
  param slot = wall * 3 + 1in
  op pocket "slot" {
    depth slot
  }
}
```

## Canonical form (what `cad fmt` writes)
Canonical means one layout and one spelling per meaning: two files that mean the same thing format to
the same text, apart from their comments and the author's blank-line grouping, which are kept, so a
version-control diff shows only real changes. The rules below are the ones in
`src/cad/lang/format.hpp` (statements) and `src/cad/lang/expr_format.hpp` (expressions). In the
examples, a `part-source` block is what an author may write and the `part` block after it is what
`cad fmt` writes.

### Layout
One statement per line, at two spaces of indentation per block level. A statement is its keyword, then
each argument after one space, then ` = ` and its value if it has one (D-010), then its block; `;` is
never written. The value is printed like an argument but is never wrapped for merging (the `= ` before
it already separates it). A block with no items prints as
` {}`; a block with items prints `{` on the header line, the items one per line at depth + 1, and a
closing `}` back at the statement's own depth. Lines are never wrapped, however long they get, and the
file ends with exactly one newline.

```part
part "bracket" {
  units mm
  material "6061-T6"
  process mill_3axis {
    stock block(100, 60, 20)
  }

  setup top {
    access +Z
  }

  op pocket "cable_slot" {
    setup top
    profile rect(center: (50, 30), size: (40, 12))
    depth 8
    corner_radius 3  # >= 6mm endmill radius
  }
}
```

### Expressions
A number is its value followed by its unit with nothing between. The value is written in fixed
notation when it is 0 or its magnitude is in `[1e-6, 1e15)` and in scientific notation otherwise, and
in both cases as the shortest text that reads back to the same `double` — `8` not `8.000`, `0.0001`
not `1e-04`, `1e-07` and `1e+15` rather than a long string of zeros. Fixed notation is what people
write for the sizes in a part file; scientific is used only for values no part file needs in fixed
form. List items and arguments are separated by `, `, an argument name is followed by `: `, a binary
operator has one space on each side, and a unary sign is written directly before its operand.
Parentheses appear only where they change the meaning: a binary node wraps its left operand when that
operand's precedence is lower than its own and its right operand when that is lower than or equal to
its own (`+` and `-` are 1, `*` and `/` are 2, anything else is 3), and a unary node wraps an operand
that is a binary or a unary node. Operators are left-associative, so `a - (b - c)` keeps its
parentheses and `(a - b) - c` prints as `a - b - c`.

```part-source
part dims { tolerance 0.500; fillet 8.0mm; tiny 0.0000001; big 1000000000000000; scale 2.50 }
```

```part
part dims {
  tolerance 0.5
  fillet 8mm
  tiny 1e-07
  big 1e+15
  scale 2.5
}
```

Redundant parentheses go, parentheses that keep the meaning stay:

```part-source
part dims { a ((8 - 3) - 1); b (8 - (3 - 1)); c (2 * (3 + 4)); d -(2 + 3) }
```

```part
part dims {
  a 8 - 3 - 1
  b 8 - (3 - 1)
  c 2 * (3 + 4)
  d -(2 + 3)
}
```

### Arguments that would merge
Arguments are separated only by a space, so after printing one the formatter wraps a whole argument in
parentheses in two cases. An argument that starts with `+` or `-`, when it is not the first, is
wrapped: unwrapped, `move 3 -4` reads back as the single argument `3 - 4`. An argument that ends in an
identifier or `]` is wrapped when the next argument starts with `(`: unwrapped, `place a (1, 2)` reads
back as the call `a(1, 2)`, so two separate arguments have to be written `(a) (1, 2)`. These
parentheses never change an argument's tree, and where an argument already *is* a call the parentheses
belong to it and stay inside it.

```part-source
part p { move 3 (-4); place (a) (1, 2); call a (1, 2) }
```

```part
part p {
  move 3 (-4)
  place (a) (1, 2)
  call a(1, 2)
}
```

`call a (1, 2)` parses as the one argument `a(1, 2)` — a space between a name and `(` is still a call —
so it prints with the parentheses the call already had.

### Blank lines
The items of a block are its statements and the own-line comments assigned to it, in order of start
position; the items at the top level are the root statement and its own-line comments. Where the
source had at least one blank line between two consecutive items of the same list, the output has
exactly one, so the author's grouping is kept and normalised. The gap is measured from the line the
previous item ends on — a comment is one line — to the line the next item starts on. A blank line
never appears before the first item of a block, after its last item, more than once in a row, or at
the start or end of the file.

```part-source
part "bracket" { units mm;   material "6061-T6"
  process mill_3axis { stock block(100,60,20) }


  setup top { access +Z }
  op face_mill "top_face" { }
}
```

```part
part "bracket" {
  units mm
  material "6061-T6"
  process mill_3axis {
    stock block(100, 60, 20)
  }

  setup top {
    access +Z
  }
  op face_mill "top_face" {}
}
```

### Comments
Every comment is kept, in source order, next to the statement its position names, and the first of
these three rules that matches decides where it goes. *After an end*: a comment goes after the
statement that ends on the comment's line and ends last there — in `a; b # c` that is `b`; when nested
blocks close on one line, the outermost; a comment that sits inside a later statement's header goes
there instead. *Inside a header*: otherwise a comment on a line reached by a statement's header — from
its keyword up to its `{`, or to its end if it has no block — trails that header line, which covers a
comment after `{` and one on a later line of a multi-line argument. *Own line*: otherwise the comment
becomes an item of the innermost block it sits inside, printed on its own line at that block's depth.
Where several comments reach one output line, the last trails it after two spaces and all the rest are
printed on their own lines immediately before that statement's header line, so they stay glued to it.
Trailing spaces, tabs and carriage returns are removed from a comment's text.

```part-source
part p { # the part
  units mm # metric
  # an own-line comment
  profile rect(1, # first
    2) # second
}
```

```part
part p {  # the part
  units mm  # metric
  # an own-line comment
  # first
  profile rect(1, 2)  # second
}
```

### Guarantees
Formatting a file that already parses gives text that parses to the same tree, and formatting that text
again gives the same text — `cad fmt` is idempotent. No comment is dropped and none moves relative to
the others. The output never contains `;`, a trailing space, or a blank line at the start or end of a
block, and it ends in exactly one newline, which is why `cad fmt --check` can compare text directly.
The result depends only on the parsed file — its tree, its comments and the source lines they and
the statements start and end on — so it is identical in every build.

