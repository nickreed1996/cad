// format.hpp — format_file(): a parsed file printed as canonical text, the statement half of
// `cad fmt` (SPEC §2, §7). Canonical means one layout per meaning, so two files that mean the same
// thing format to the same text and a version-control diff shows only real changes.
//
// Layout: one statement per line, two spaces of indentation per block level, the keyword, then each
// argument after one space, a block after the arguments. `;` is never written. A block whose body is
// empty prints as ` {}`; otherwise the body is one statement per line at depth + 1 between `{` and a
// closing `}` back at the statement's own depth. Lines are never wrapped, however long they get.
//
// Arguments are printed by format_expr (T-026) and then parenthesised where needed so that two
// adjacent arguments cannot merge when the text is parsed again: an argument starting with `+` or
// `-` after the first one (otherwise `move 3 -4` reads back as the single argument `3 - 4`), and an
// argument ending in an identifier or `]` before one starting with `(` (otherwise `p a (1, 2)` reads
// back as the call `a(1, 2)`). The parentheses never change an argument's tree.
//
// Blank lines: where the source had at least one blank line between two statements of the same
// block, the output has exactly one — the author's grouping is kept, normalised to a single blank
// line. The gap is measured from the line the previous statement ends on to the line the next one
// starts on, never more than one blank line, never before the first statement of a block or after
// the last, and never at the start or end of the file.
//
// Comments are not printed yet: T-032 adds them, so SyntaxTree::comments is ignored here.
#pragma once

#include <string>

#include "cad/lang/parser.hpp"

namespace cad::lang {

// Canonical text of a parsed file: the root statement at depth 0 and a newline after it.
// In: tree, as left by a successful parse_file; only statements, args and exprs are read.
// Out: the text, ending in exactly one '\n' and never containing ';', a trailing space or a blank
// line at the start or end of a block.
// Depends only on the tree, so it is identical in every build and on every thread count.
// May throw std::bad_alloc; nothing else.
std::string format_file(const SyntaxTree& tree);

}  // namespace cad::lang
