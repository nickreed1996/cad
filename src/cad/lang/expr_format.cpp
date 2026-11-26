// expr_format.cpp — implements format_expr() from cad/lang/expr_format.hpp.
//
// Key rules: one recursive pass over the subtree rooted at the given node, the number, string and
// parenthesis rules exactly as documented in that header. Numbers go through std::to_chars, whose
// shortest form reads back to the same double, so the text depends only on the tree and is identical
// in every build and on every thread count (docs/decisions/D-004).
#include "cad/lang/expr_format.hpp"

#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <system_error>

namespace cad::lang {
namespace {

// The precedence used by the parenthesis rule: 0 for `&`, 1 for `+` and `-`, 2 for `*` and `/`,
// 3 for every node that is not Binary.
int precedence(const Expr& e) {
  if (e.kind != ExprKind::Binary) return 3;
  if (e.op == '&') return 0;
  if (e.op == '+' || e.op == '-') return 1;
  return 2;
}

// Appends `value` in the shortest text that reads back to it, then `unit` with nothing between.
// Fixed notation for 0 and for magnitudes in [1e-6, 1e15), scientific outside that range. 400 bytes
// holds the longest fixed form a double has, so the buffer is never the limit.
void append_number(std::string& out, double value, std::string_view unit) {
  const double magnitude = std::fabs(value);
  const bool fixed_notation = (magnitude <= 0.0) || (magnitude >= 1e-6 && magnitude < 1e15);
  char buf[400];
  const std::to_chars_result res =
      fixed_notation
          ? std::to_chars(buf, buf + sizeof(buf), value, std::chars_format::fixed)
          : std::to_chars(buf, buf + sizeof(buf), value, std::chars_format::scientific);
  out.append(buf, static_cast<std::size_t>(res.ptr - buf));
  out.append(unit.data(), unit.size());
}

// Appends `text` between quotes, escaping " \ newline and tab and leaving every other byte as is.
void append_quoted(std::string& out, std::string_view text) {
  out.push_back('"');
  for (const char c : text) {
    switch (c) {
      case '"':
        out.append("\\\"");
        break;
      case '\\':
        out.append("\\\\");
        break;
      case '\n':
        out.append("\\n");
        break;
      case '\t':
        out.append("\\t");
        break;
      default:
        out.push_back(c);
        break;
    }
  }
  out.push_back('"');
}

void append_expr(std::string& out, std::span<const Expr> nodes, ExprId id);

// Appends the subtree at `id`, in parentheses when `wrap`.
void append_operand(std::string& out, std::span<const Expr> nodes, ExprId id, bool wrap) {
  if (!wrap) {
    append_expr(out, nodes, id);
    return;
  }
  out.push_back('(');
  append_expr(out, nodes, id);
  out.push_back(')');
}

void append_expr(std::string& out, std::span<const Expr> nodes, ExprId id) {
  const Expr& e = nodes[static_cast<std::size_t>(id)];
  switch (e.kind) {
    case ExprKind::Number:
      append_number(out, e.number, e.text);
      break;
    case ExprKind::String:
      append_quoted(out, e.text);
      break;
    case ExprKind::Name:
      out.append(e.text.data(), e.text.size());
      break;
    case ExprKind::Member:
      append_operand(out, nodes, e.children[0], false);
      out.push_back('.');
      out.append(e.text.data(), e.text.size());
      break;
    case ExprKind::Index:
      append_operand(out, nodes, e.children[0], false);
      out.push_back('[');
      append_operand(out, nodes, e.children[1], false);
      out.push_back(']');
      break;
    case ExprKind::Call: {
      append_operand(out, nodes, e.children[0], false);
      out.push_back('(');
      for (std::size_t i = 1; i < e.children.size(); ++i) {
        if (i > 1) out.append(", ", 2);
        const std::string& arg_name = e.arg_names[i - 1];
        if (!arg_name.empty()) {
          out.append(arg_name.data(), arg_name.size());
          out.append(": ", 2);
        }
        append_operand(out, nodes, e.children[i], false);
      }
      out.push_back(')');
      break;
    }
    case ExprKind::Tuple:
      out.push_back('(');
      for (std::size_t i = 0; i < e.children.size(); ++i) {
        if (i > 0) out.append(", ", 2);
        append_operand(out, nodes, e.children[i], false);
      }
      out.push_back(')');
      break;
    case ExprKind::List:
      out.push_back('[');
      for (std::size_t i = 0; i < e.children.size(); ++i) {
        if (i > 0) out.append(", ", 2);
        append_operand(out, nodes, e.children[i], false);
      }
      out.push_back(']');
      break;
    case ExprKind::Unary: {
      out.push_back(e.op);
      const Expr& operand = nodes[static_cast<std::size_t>(e.children[0])];
      const bool wrap = operand.kind == ExprKind::Binary || operand.kind == ExprKind::Unary;
      append_operand(out, nodes, e.children[0], wrap);
      break;
    }
    case ExprKind::Binary: {
      const ExprId left = e.children[0];
      const ExprId right = e.children[1];
      const int level = precedence(e);
      append_operand(out, nodes, left,
                     precedence(nodes[static_cast<std::size_t>(left)]) < level);
      out.push_back(' ');
      out.push_back(e.op);
      out.push_back(' ');
      append_operand(out, nodes, right,
                     precedence(nodes[static_cast<std::size_t>(right)]) <= level);
      break;
    }
  }
}

}  // namespace

std::string format_expr(std::span<const Expr> nodes, ExprId root) {
  std::string out;
  append_expr(out, nodes, root);
  return out;
}

}  // namespace cad::lang
