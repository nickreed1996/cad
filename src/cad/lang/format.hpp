// format.hpp — format_file(): a parsed file printed as canonical text, the statement half of
// `cad fmt` (SPEC §2, §7). Canonical means one layout per meaning, so two files that mean the same
// thing format to the same text and a version-control diff shows only real changes.
//
// Layout: one statement per line, two spaces of indentation per block level, the keyword, then each
// argument after one space, a block after the arguments. `;` is never written. A block with no items
// prints as ` {}`; otherwise it prints open: `{` on the header line, the items one per line at
// depth + 1, and a closing `}` back at the statement's own depth. Lines are never wrapped, however
// long they get.
//
// Arguments are printed by format_expr (T-026) and then parenthesised where needed so that two
// adjacent arguments cannot merge when the text is parsed again: an argument starting with `+` or
// `-` after the first one (otherwise `move 3 -4` reads back as the single argument `3 - 4`), and an
// argument ending in an identifier or `]` before one starting with `(` (otherwise `p a (1, 2)` reads
// back as the call `a(1, 2)`). The parentheses never change an argument's tree.
//
// Items and blank lines: the items of a block are its statements and the own-line comments assigned
// to it, in order of start position; the top level's items are the root statement and its own-line
// comments. Where the source had at least one blank line between two consecutive items of the same
// list, the output has exactly one — the author's grouping is kept, normalised to a single blank
// line. The gap is measured from the line the previous item ends on (a comment is one line) to the
// line the next item starts on, never more than one blank line, never before the first item of a
// block or after the last, and never at the start or end of the file.
//
// Comments: every entry of SyntaxTree::comments is printed, in source order, next to the statement
// its position names. The first of these rules that matches decides where it goes:
//  (a) after an end — the statement that ends on the comment's line and ends last there (in
//      `a; b # c` that is b; when nested blocks close on one line, the outermost), skipping one with
//      a statement starting between its end and the comment, since that comment sits inside the later
//      statement's header and rule (b) gives it there. The comment trails that statement's closing
//      line when its block prints open, its header line otherwise;
//  (b) inside a header — the statement that starts last among those that start before the comment
//      and whose header reaches the comment's line (up to `{` with a block, to the end without one).
//      The comment trails that header line, which covers a comment after `{` and one on a later line
//      of a multi-line argument;
//  (c) own line — the innermost block the comment sits inside, that is the one whose `{` is last;
//      with no block around it, the top level. The comment becomes an item of that block, printed on
//      its own line at the block's depth, so a block holding only comments prints open rather than
//      dropping them.
// Where several comments reach one output line, the last trails it after two spaces and all the rest
// are printed on their own lines immediately before that statement's header line, at the statement's
// depth, so they stay glued to it and a blank line comes before them. A comment's text is printed
// with trailing spaces, tabs and carriage returns removed.
//
// Guarantees: no comment is dropped and none changes its place relative to the others, and the
// formatter is idempotent: formatting its own output gives the same text again.
#pragma once

#include <string>

#include "cad/lang/parser.hpp"

namespace cad::lang {

// Canonical text of a parsed file: the top-level items (the root statement and the own-line comments
// around it) at depth 0, each line ending in a newline.
// In: tree, as left by a successful parse_file; statements, args, exprs and comments are read.
// Out: the text, ending in exactly one '\n' and never containing ';', a trailing space or a blank
// line at the start or end of a block.
// Depends only on the tree, so it is identical in every build and on every thread count.
// May throw std::bad_alloc; nothing else.
std::string format_file(const SyntaxTree& tree);

}  // namespace cad::lang
