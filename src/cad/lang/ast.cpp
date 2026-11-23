// ast.cpp — implements to_sexpr() from cad/lang/ast.hpp.
//
// Key rules: one recursive pass over the tree rooted at the given node, printing that subtree only;
// the format is fixed by the comment above to_sexpr() because the parser tests compare its output.
// A number is printed with std::to_chars and no format argument, the shortest form that reads back
// exactly, so the text is fixed by the value and identical in every build (docs/decisions/D-004).
#include "cad/lang/ast.hpp"

#include <charconv>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

namespace cad::lang {
namespace {

// Appends the shortest round-trip form of `value` and then `unit` with no separator. 32 bytes holds
// the longest form a double has, so the buffer is never the limit.
void append_number(std::string& out, double value, std::string_view unit) {
  char buf[32];
  const std::to_chars_result res = std::to_chars(buf, buf + sizeof(buf), value);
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

// Appends the subtree rooted at `id`, in the format documented on to_sexpr().
void append_node(std::string& out, const std::vector<Expr>& nodes, ExprId id) {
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
      out.append("(. ");
      append_node(out, nodes, e.children[0]);
      out.push_back(' ');
      out.append(e.text.data(), e.text.size());
      out.push_back(')');
      break;
    case ExprKind::Index:
      out.append("([] ");
      append_node(out, nodes, e.children[0]);
      out.push_back(' ');
      append_node(out, nodes, e.children[1]);
      out.push_back(')');
      break;
    case ExprKind::Call: {
      out.append("(call ");
      append_node(out, nodes, e.children[0]);
      for (std::size_t i = 1; i < e.children.size(); ++i) {
        out.push_back(' ');
        const std::string& name = e.arg_names[i - 1];
        if (!name.empty()) {
          out.append(name.data(), name.size());
          out.push_back(':');
        }
        append_node(out, nodes, e.children[i]);
      }
      out.push_back(')');
      break;
    }
    case ExprKind::Unary:
      out.push_back('(');
      out.push_back(e.op);
      out.push_back(' ');
      append_node(out, nodes, e.children[0]);
      out.push_back(')');
      break;
    case ExprKind::Binary:
      out.push_back('(');
      out.push_back(e.op);
      out.push_back(' ');
      append_node(out, nodes, e.children[0]);
      out.push_back(' ');
      append_node(out, nodes, e.children[1]);
      out.push_back(')');
      break;
    case ExprKind::Tuple:
      out.append("(tuple");
      for (const ExprId child : e.children) {
        out.push_back(' ');
        append_node(out, nodes, child);
      }
      out.push_back(')');
      break;
    case ExprKind::List:
      out.append("(list");
      for (const ExprId child : e.children) {
        out.push_back(' ');
        append_node(out, nodes, child);
      }
      out.push_back(')');
      break;
  }
}

}  // namespace

std::string to_sexpr(const std::vector<Expr>& nodes, ExprId root) {
  std::string out;
  append_node(out, nodes, root);
  return out;
}

}  // namespace cad::lang
