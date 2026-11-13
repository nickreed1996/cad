// format.cpp — implements format_file() from cad/lang/format.hpp.
//
// Key rules: a placement pass puts every comment of SyntaxTree::comments next to the statement the
// header documents (after an end, inside a header, own line); one recursive pass prints the
// statements and the comments with the layout, item and blank-line rules of that header. Text comes
// only from the tree, so the output depends on nothing but the tree (docs/decisions/D-004).
#include "cad/lang/format.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "cad/lang/expr_format.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"

namespace cad::lang {
namespace {

void append_indent(std::string& out, std::size_t depth) { out.append(2 * depth, ' '); }

std::string wrap(const std::string& text) { return "(" + text + ")"; }

// True if the last token of an argument's text is an identifier or `]`, so a `(` written right after
// it would read back as that path's call arguments. A Number (unit suffix included), a String, a
// closing `)` of a call or a group, and a closing `)` of a tuple are all followed legally.
bool ends_where_a_call_would_form(const std::string& text) {
  const std::vector<Token> tokens = tokenize(text);
  if (tokens.size() < 2) return false;  // only the End token
  const TokenKind last = tokens[tokens.size() - 2].kind;
  return last == TokenKind::Identifier || last == TokenKind::RBracket;
}

// The text of every argument, adjusted so two of them cannot merge when the line is parsed again.
// Rule a: an argument from the second on that starts with `+` or `-` is wrapped, or it would join
// the previous argument (`move 3 -4` reads back as the one argument `3 - 4`).
// Rule b, applied right to left because wrapping one argument can make the next rule apply to the
// one before it: an argument starting with `(` forces the argument before it, if that one ends in a
// path, to be wrapped (`p a (1, 2)` reads back as the call `a(1, 2)`).
std::vector<std::string> argument_texts(const SyntaxTree& tree, const Statement& s) {
  std::vector<std::string> texts;
  texts.reserve(s.args.size());
  for (const ExprId arg : s.args) texts.push_back(format_expr(tree.exprs, arg));
  for (std::size_t i = 1; i < texts.size(); ++i) {
    if (!texts[i].empty() && (texts[i][0] == '+' || texts[i][0] == '-'))
      texts[i] = wrap(texts[i]);
  }
  for (std::size_t i = texts.size(); i-- > 1;) {
    if (texts[i][0] == '(' && ends_where_a_call_would_form(texts[i - 1]))
      texts[i - 1] = wrap(texts[i - 1]);
  }
  return texts;
}

// A source position, compared line first and then column.
struct Pos {
  std::uint32_t line = 1;
  std::uint32_t column = 1;
};

bool before(const Pos& a, const Pos& b) {
  if (a.line != b.line) return a.line < b.line;
  return a.column < b.column;
}

Pos start_of(const Statement& s) { return Pos{s.line, s.column}; }
Pos open_of(const Statement& s) { return Pos{s.open_line, s.open_column}; }
Pos end_of(const Statement& s) { return Pos{s.end_line, s.end_column}; }

// The comment's text without its trailing spaces, tabs and carriage returns.
std::string trimmed_text(const CommentRecord& c) {
  std::string text = c.text;
  while (!text.empty() && (text.back() == ' ' || text.back() == '\t' || text.back() == '\r'))
    text.pop_back();
  return text;
}

// A comment on its own line: an item of a block or of the top level, with the position that orders
// it among the other items.
struct OwnComment {
  Pos start;
  std::string text;
};

// Where every comment goes, decided once by place_comments. Every list is in source order, because
// the comments are visited in the source order SyntaxTree::comments holds them in.
struct Placement {
  std::vector<std::vector<std::string>> header;  // per statement: trails its header line
  std::vector<std::vector<std::string>> closing;  // per statement: trails its closing line
  std::vector<std::vector<OwnComment>> block;    // per statement: own-line items of its block
  std::vector<OwnComment> top;                   // own-line items of the top level
};

// Rule 4: a block is printed open when it has at least one item, a statement or an own-line comment.
bool prints_open(const SyntaxTree& tree, const Placement& place, StmtId id) {
  const Statement& s = tree.statements[id];
  return s.has_block && (!s.body.empty() || !place.block[id].empty());
}

// Rules 1a, 1b and 1c of the header, in that order, one comment at a time. Each rule scans every
// statement, 1a once per candidate; the whole pass is statements squared times comments and runs once
// per file.
Placement place_comments(const SyntaxTree& tree) {
  const std::size_t n = tree.statements.size();
  Placement place;
  place.header.resize(n);
  place.closing.resize(n);
  place.block.resize(n);
  for (const CommentRecord& c : tree.comments) {
    const Pos here{c.line, c.column};
    std::size_t take = n;
    // 1a: among the statements that end on the comment's line before the comment, the one that ends
    // last: the largest end_column (of nested blocks closing on one line, the outermost). A statement
    // is skipped when another statement starts between its end and the comment: the comment then sits
    // inside that later statement's header, which 1b assigns.
    for (std::size_t i = 0; i < n; ++i) {
      const Statement& s = tree.statements[i];
      if (s.end_line != c.line || !(s.end_column < c.column)) continue;
      const Pos ends = end_of(s);
      bool later_start = false;
      for (std::size_t j = 0; j < n && !later_start; ++j) {
        const Pos starts = start_of(tree.statements[j]);
        later_start = before(ends, starts) && before(starts, here);
      }
      if (later_start) continue;
      if (take == n || s.end_column > tree.statements[take].end_column) take = i;
    }
    if (take != n) {
      // Whether the block prints open is settled by the comments already placed: an own-line comment
      // of this block sits between its '{' and '}', so it comes before this comment in source order.
      const StmtId hit = static_cast<StmtId>(take);
      (prints_open(tree, place, hit) ? place.closing[hit] : place.header[hit])
          .push_back(trimmed_text(c));
      continue;
    }
    // 1b: the statement that starts last among those starting before the comment whose header
    // reaches the comment's line: up to its '{' with a block, to its end without one.
    for (std::size_t i = 0; i < n; ++i) {
      const Statement& s = tree.statements[i];
      const std::uint32_t reach = s.has_block ? s.open_line : s.end_line;
      if (!before(start_of(s), here) || !(c.line <= reach)) continue;
      if (take == n || before(start_of(tree.statements[take]), start_of(s))) take = i;
    }
    if (take != n) {
      place.header[take].push_back(trimmed_text(c));
      continue;
    }
    // 1c: the innermost block the comment sits inside, that is the one whose '{' is last. With no
    // block around it, the comment is an item of the top level.
    for (std::size_t i = 0; i < n; ++i) {
      const Statement& s = tree.statements[i];
      if (!s.has_block || !before(open_of(s), here) || !before(here, end_of(s))) continue;
      if (take == n || before(open_of(tree.statements[take]), open_of(s))) take = i;
    }
    OwnComment own{here, trimmed_text(c)};
    if (take == n) place.top.push_back(own);
    else place.block[take].push_back(own);
  }
  return place;
}

void print_statement(const SyntaxTree& tree, const Placement& place, StmtId id, std::size_t depth,
                     std::string& out);

// One entry of a block's item list (rule 2): a statement, or an own-line comment.
struct Item {
  bool is_comment = false;
  StmtId stmt = 0;
  Pos start;
  std::string text;
};

// Rule 2: the line of the item's last source token — its own line for a comment.
std::uint32_t last_line(const SyntaxTree& tree, const Item& item) {
  return item.is_comment ? item.start.line : tree.statements[item.stmt].end_line;
}

// The block's statements and own-line comments as one item list, in order of start position. Both
// halves arrive in that order, the statements from the parser, the comments from place_comments.
std::vector<Item> item_list(const SyntaxTree& tree, const std::vector<StmtId>& stmts,
                            const std::vector<OwnComment>& own) {
  std::vector<Item> list;
  list.reserve(stmts.size() + own.size());
  std::size_t si = 0;
  std::size_t oi = 0;
  while (si < stmts.size() || oi < own.size()) {
    const bool comment_next =
        si == stmts.size() ||
        (oi < own.size() && before(own[oi].start, start_of(tree.statements[stmts[si]])));
    if (comment_next) {
      list.push_back(Item{true, 0, own[oi].start, own[oi].text});
      ++oi;
    } else {
      list.push_back(Item{false, stmts[si], start_of(tree.statements[stmts[si]]), std::string()});
      ++si;
    }
  }
  return list;
}

// Rule 2: every item on its own line(s) at `depth`, with one blank line before an item that starts
// at least two lines after the line the previous item ends on.
void print_items(const SyntaxTree& tree, const Placement& place, const std::vector<StmtId>& stmts,
                 const std::vector<OwnComment>& own, std::size_t depth, std::string& out) {
  const std::vector<Item> list = item_list(tree, stmts, own);
  for (std::size_t i = 0; i < list.size(); ++i) {
    if (i > 0 && list[i].start.line > last_line(tree, list[i - 1]) + 1) out.push_back('\n');
    if (!list[i].is_comment) {
      print_statement(tree, place, list[i].stmt, depth, out);
      continue;
    }
    append_indent(out, depth);
    out += list[i].text;
    out.push_back('\n');
  }
}

// Rule 3: every comment of `list` but the last, one per line at `depth`. Those are the comments that
// trail a line the statement's text cannot hold; the last entry is the one that trails the line and
// is written by append_trailing.
void print_preceding(const std::vector<std::string>& list, std::size_t depth, std::string& out) {
  for (std::size_t i = 0; i + 1 < list.size(); ++i) {
    append_indent(out, depth);
    out += list[i];
    out.push_back('\n');
  }
}

// Rule 3: the last comment of `list`, after two spaces, added to the line just written. Does nothing
// when the list is empty.
void append_trailing(const std::vector<std::string>& list, std::string& out) {
  if (list.empty()) return;
  out.append("  ");
  out.append(list.back());
}

// Prints the statement statements[id] at `depth`, ending every line it writes with '\n': its header
// line, its block's items and its closing line.
void print_statement(const SyntaxTree& tree, const Placement& place, StmtId id, std::size_t depth,
                     std::string& out) {
  const Statement& s = tree.statements[id];
  // Rule 3: a comment that cannot trail its line goes on its own line just above the header, so it
  // stays glued to the statement. The closing list has at most one such comment (rule 1a is the only
  // rule that fills it, and one source line holds one comment); printing all but the last keeps this
  // exact if that ever changes.
  print_preceding(place.header[id], depth, out);
  print_preceding(place.closing[id], depth, out);
  append_indent(out, depth);
  out += s.keyword;
  for (const std::string& text : argument_texts(tree, s)) {
    out.push_back(' ');
    out += text;
  }
  // The value (D-010): ` = ` after the last argument, before the block. Its text goes through
  // format_expr alone, never through argument_texts: the merging rules of that helper are for
  // juxtaposed arguments, and the ` = ` before the value already separates it, so it is never
  // wrapped for that reason.
  if (s.has_value) {
    out.append(" = ");
    out += format_expr(tree.exprs, s.value);
  }
  if (!s.has_block) {
    append_trailing(place.header[id], out);
    out.push_back('\n');
    return;
  }
  if (!prints_open(tree, place, id)) {
    out.append(" {}");
    append_trailing(place.header[id], out);
    out.push_back('\n');
    return;
  }
  out.append(" {");
  append_trailing(place.header[id], out);
  out.push_back('\n');
  print_items(tree, place, s.body, place.block[id], depth + 1, out);
  append_indent(out, depth);
  out.append("}");
  append_trailing(place.closing[id], out);
  out.push_back('\n');
}

}  // namespace

std::string format_file(const SyntaxTree& tree) {
  const Placement place = place_comments(tree);
  std::string out;
  const std::vector<StmtId> top{tree.root};
  print_items(tree, place, top, place.top, 0, out);
  return out;
}

}  // namespace cad::lang
