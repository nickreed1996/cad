// expr_parser.cpp — recursive descent implementation of parse_expression(); the grammar, the
// newline/comment skipping rule, the node order and positions and the error policy are those
// documented in "cad/lang/expr_parser.hpp". One function per grammar rule; every rule returns the
// id of the root of what it parsed, or std::nullopt after appending one Diagnostic.
#include "cad/lang/expr_parser.hpp"

#include <cstddef>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace cad::lang {
namespace {

// How many '(' and '[' a single expression may have open at once. Opening one more is an error,
// which bounds the recursion: every nested expression is behind one of them.
constexpr int kMaxOpen = 64;

// How many nodes one parse_expression call may append. Operator and member chains are parsed in
// loops and need no brackets, so kMaxOpen does not bound them, and they build trees as deep as they
// are long; bounding the tree is what keeps every recursive consumer of it within its stack.
constexpr std::size_t kMaxExprNodes = 4096;

// The state of one parse: the token stream, where it is read, the vector nodes are appended to, the
// vector the one diagnostic is appended to, how many '(' and '[' are open, and the node count when
// the parse began (nodes already in the vector do not count towards kMaxExprNodes).
struct Parser {
  std::span<const Token> tokens;
  std::size_t& pos;
  std::vector<Expr>& nodes;
  std::vector<Diagnostic>& diagnostics;
  int open = 0;
  std::size_t first = 0;

  // The token to look at next. While a '(' or '[' is open, Newline and Comment tokens are consumed
  // here, so inside brackets they never end an expression and pos is left on the token returned.
  // The last token is always End, which is neither, so pos stays in range.
  const Token& peek() {
    if (open > 0) {
      while (tokens[pos].kind == TokenKind::Newline || tokens[pos].kind == TokenKind::Comment) ++pos;
    }
    return tokens[pos];
  }

  // Appends the one diagnostic for a failure at `token` and returns the failure.
  std::optional<ExprId> fail(const Token& token, std::string message) {
    diagnostics.push_back(Diagnostic{token.line, token.column, std::move(message)});
    return std::nullopt;
  }

  // Appends a node and returns its id. Fails if the parse has already appended kMaxExprNodes, so
  // no tree built here is deeper than that; nothing is appended on that path.
  std::optional<ExprId> add(Expr node) {
    if (nodes.size() - first >= kMaxExprNodes) return fail(peek(), "expression too long");
    nodes.push_back(std::move(node));
    return static_cast<ExprId>(nodes.size() - 1);
  }

  // The node for a Name token.
  std::optional<ExprId> name_node(const Token& token) {
    Expr node;
    node.kind = ExprKind::Name;
    node.line = token.line;
    node.column = token.column;
    node.text = std::string(token.text);
    return add(std::move(node));
  }

  // The node for `base` . name, placed at the base's position.
  std::optional<ExprId> member_node(ExprId base, const Token& name) {
    Expr node;
    node.kind = ExprKind::Member;
    node.line = nodes[base].line;
    node.column = nodes[base].column;
    node.text = std::string(name.text);
    node.children = {base};
    return add(std::move(node));
  }

  // The node for `base` [ index ], placed at the base's position.
  std::optional<ExprId> index_node(ExprId base, ExprId index) {
    Expr node;
    node.kind = ExprKind::Index;
    node.line = nodes[base].line;
    node.column = nodes[base].column;
    node.children = {base, index};
    return add(std::move(node));
  }

  // path = IDENT { "." IDENT | "[" expression "]" } ;
  // The Identifier is already consumed and `base` is its node. Stops at anything else, including a
  // '(' — a call is not followed by more path steps.
  std::optional<ExprId> path_tail(ExprId base) {
    while (true) {
      const Token& token = peek();
      if (token.kind == TokenKind::Dot) {
        ++pos;
        const Token& name = peek();
        if (name.kind != TokenKind::Identifier) return fail(name, "expected a name after '.'");
        ++pos;
        const std::optional<ExprId> member = member_node(base, name);
        if (!member) return std::nullopt;
        base = *member;
        continue;
      }
      if (token.kind == TokenKind::LBracket) {
        if (open >= kMaxOpen) return fail(token, "expression nested too deeply");
        ++open;
        ++pos;
        const std::optional<ExprId> index = expression();
        if (!index) return std::nullopt;
        const Token& close = peek();
        if (close.kind != TokenKind::RBracket) return fail(close, "expected ']'");
        ++pos;
        --open;
        const std::optional<ExprId> indexed = index_node(base, *index);
        if (!indexed) return std::nullopt;
        base = *indexed;
        continue;
      }
      return base;
    }
  }

  // call_arg = [ IDENT ":" ] expression ;
  // `name` is the identifier before the ':' and is left empty for a positional argument.
  std::optional<ExprId> call_arg(std::string& name) {
    const Token& token = peek();
    if (token.kind == TokenKind::Identifier) {
      const std::size_t saved = pos;
      ++pos;
      if (peek().kind == TokenKind::Colon) {
        name = std::string(token.text);
        ++pos;
      } else {
        pos = saved;
      }
    }
    return expression();
  }

  // call_args = "(" [ call_arg { "," call_arg } ] ")" ;
  // The '(' is the token the parser is looking at; `callee` is the node before it.
  std::optional<ExprId> call_args(ExprId callee) {
    const Token& open_token = peek();
    if (open >= kMaxOpen) return fail(open_token, "expression nested too deeply");
    ++open;
    ++pos;
    std::vector<ExprId> args;
    std::vector<std::string> names;
    if (peek().kind == TokenKind::RParen) {
      ++pos;
    } else {
      while (true) {
        std::string name;
        const std::optional<ExprId> arg = call_arg(name);
        if (!arg) return std::nullopt;
        args.push_back(*arg);
        names.push_back(std::move(name));
        const Token& next = peek();
        if (next.kind == TokenKind::Comma) {
          ++pos;
          continue;
        }
        if (next.kind == TokenKind::RParen) {
          ++pos;
          break;
        }
        return fail(next, "expected ',' or ')'");
      }
    }
    --open;
    Expr node;
    node.kind = ExprKind::Call;
    node.line = nodes[callee].line;
    node.column = nodes[callee].column;
    node.children = {callee};
    node.children.insert(node.children.end(), args.begin(), args.end());
    node.arg_names = std::move(names);
    return add(std::move(node));
  }

  // "(" expression { "," expression } ")" ; one expression is that expression with no node of its
  // own, two or more is a Tuple placed at the '('. The '(' is the token the parser looks at.
  std::optional<ExprId> paren_list(const Token& open_token) {
    if (open >= kMaxOpen) return fail(open_token, "expression nested too deeply");
    ++open;
    ++pos;
    std::vector<ExprId> items;
    while (true) {
      const std::optional<ExprId> item = expression();
      if (!item) return std::nullopt;
      items.push_back(*item);
      const Token& next = peek();
      if (next.kind == TokenKind::Comma) {
        ++pos;
        continue;
      }
      if (next.kind == TokenKind::RParen) {
        ++pos;
        break;
      }
      return fail(next, "expected ',' or ')'");
    }
    --open;
    if (items.size() == 1) return items[0];
    Expr node;
    node.kind = ExprKind::Tuple;
    node.line = open_token.line;
    node.column = open_token.column;
    node.children = std::move(items);
    return add(std::move(node));
  }

  // "[" expression { "," expression } "]" ; a List of one or more elements placed at the '['. Unlike
  // paren_list there is no one-element shortcut: `[1]` is a list, not the number 1. The '[' is the
  // token the parser looks at.
  std::optional<ExprId> bracket_list(const Token& open_token) {
    if (open >= kMaxOpen) return fail(open_token, "expression nested too deeply");
    ++open;
    ++pos;
    std::vector<ExprId> items;
    while (true) {
      const std::optional<ExprId> item = expression();
      if (!item) return std::nullopt;
      items.push_back(*item);
      const Token& next = peek();
      if (next.kind == TokenKind::Comma) {
        ++pos;
        continue;
      }
      if (next.kind == TokenKind::RBracket) {
        ++pos;
        break;
      }
      return fail(next, "expected ',' or ']'");
    }
    --open;
    Expr node;
    node.kind = ExprKind::List;
    node.line = open_token.line;
    node.column = open_token.column;
    node.children = std::move(items);
    return add(std::move(node));
  }

  // primary = NUMBER | STRING | path [ call_args ] | "(" expression { "," expression } ")"
  //         | "[" expression { "," expression } "]" ;
  std::optional<ExprId> primary() {
    const Token& token = peek();
    if (token.kind == TokenKind::Number) {
      Expr node;
      node.kind = ExprKind::Number;
      node.line = token.line;
      node.column = token.column;
      node.number = token.number;
      node.text = std::string(token.unit);
      ++pos;
      return add(std::move(node));
    }
    if (token.kind == TokenKind::String) {
      Expr node;
      node.kind = ExprKind::String;
      node.line = token.line;
      node.column = token.column;
      // tokenize() makes an unterminated string or a bad escape an Error token, so a String token
      // always decodes. The check keeps this function total for a hand-made token vector.
      const std::optional<std::string> value = decode_string(token.text);
      if (!value) return fail(token, "invalid string literal");
      node.text = std::move(*value);
      ++pos;
      return add(std::move(node));
    }
    if (token.kind == TokenKind::Identifier) {
      ++pos;
      const std::optional<ExprId> name = name_node(token);
      if (!name) return std::nullopt;
      const std::optional<ExprId> base = path_tail(*name);
      if (!base) return std::nullopt;
      if (peek().kind == TokenKind::LParen) return call_args(*base);
      return base;
    }
    if (token.kind == TokenKind::LParen) return paren_list(token);
    if (token.kind == TokenKind::LBracket) return bracket_list(token);
    if (token.kind == TokenKind::Error) return fail(token, std::string(token.message));
    return fail(token, "expected an expression");
  }

  // unary = [ "+" | "-" ] primary ;
  // At most one sign: the operand is a primary, so a second sign reaches primary and is reported
  // there as "expected an expression". The node is placed at the sign token.
  std::optional<ExprId> unary() {
    const Token& token = peek();
    if (token.kind != TokenKind::Plus && token.kind != TokenKind::Minus) return primary();
    const char op = (token.kind == TokenKind::Plus) ? '+' : '-';
    ++pos;
    const std::optional<ExprId> operand = primary();
    if (!operand) return std::nullopt;
    Expr node;
    node.kind = ExprKind::Unary;
    node.line = token.line;
    node.column = token.column;
    node.op = op;
    node.children = {*operand};
    return add(std::move(node));
  }

  // The node for `lhs` op rhs, placed at the left operand's position.
  std::optional<ExprId> binary(char op, ExprId lhs, ExprId rhs) {
    Expr node;
    node.kind = ExprKind::Binary;
    node.line = nodes[lhs].line;
    node.column = nodes[lhs].column;
    node.op = op;
    node.children = {lhs, rhs};
    return add(std::move(node));
  }

  // term = unary { ("*" | "/") unary } ; left-associative, so `a * b * c` is `(a * b) * c`.
  std::optional<ExprId> term() {
    std::optional<ExprId> lhs = unary();
    if (!lhs) return std::nullopt;
    while (true) {
      const Token& token = peek();
      if (token.kind != TokenKind::Star && token.kind != TokenKind::Slash) return lhs;
      const char op = (token.kind == TokenKind::Star) ? '*' : '/';
      ++pos;
      const std::optional<ExprId> rhs = unary();
      if (!rhs) return std::nullopt;
      const std::optional<ExprId> node = binary(op, *lhs, *rhs);
      if (!node) return std::nullopt;
      lhs = *node;
    }
  }

  // sum = term { ("+" | "-") term } ; left-associative. Stops at the first token that cannot
  // continue the sum, leaving pos on it.
  std::optional<ExprId> sum() {
    std::optional<ExprId> lhs = term();
    if (!lhs) return std::nullopt;
    while (true) {
      const Token& token = peek();
      if (token.kind != TokenKind::Plus && token.kind != TokenKind::Minus) return lhs;
      const char op = (token.kind == TokenKind::Plus) ? '+' : '-';
      ++pos;
      const std::optional<ExprId> rhs = term();
      if (!rhs) return std::nullopt;
      const std::optional<ExprId> node = binary(op, *lhs, *rhs);
      if (!node) return std::nullopt;
      lhs = *node;
    }
  }

  // expression = sum { "&" sum } ; left-associative. `&` names an edge by the two faces it
  // separates (SPEC §3.1, D-027) and binds most loosely. Stops at the first token that cannot
  // continue the expression, leaving pos on it.
  std::optional<ExprId> expression() {
    std::optional<ExprId> lhs = sum();
    if (!lhs) return std::nullopt;
    while (true) {
      if (peek().kind != TokenKind::Ampersand) return lhs;
      ++pos;
      const std::optional<ExprId> rhs = sum();
      if (!rhs) return std::nullopt;
      const std::optional<ExprId> node = binary('&', *lhs, *rhs);
      if (!node) return std::nullopt;
      lhs = *node;
    }
  }
};

}  // namespace

// See the header for the contract.
std::optional<ExprId> parse_expression(std::span<const Token> tokens, std::size_t& pos,
                                       std::vector<Expr>& nodes,
                                       std::vector<Diagnostic>& diagnostics) {
  Parser parser{tokens, pos, nodes, diagnostics, 0, nodes.size()};
  return parser.expression();
}

}  // namespace cad::lang
