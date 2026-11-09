// ast_test.cpp — acceptance tests for T-017: expression tree types and to_sexpr in cad/lang/ast.hpp.
//
// Trees are built by hand here (the parser is a later task), then printed and compared with the
// exact format the task file specifies.
#include "cad/lang/ast.hpp"
#include "cad_test.hpp"

#include <string>
#include <utility>
#include <vector>

using cad::lang::Expr;
using cad::lang::ExprId;
using cad::lang::ExprKind;
namespace l = cad::lang;

namespace {

// A small builder: each call appends one node and returns its id.
struct Tree {
  std::vector<Expr> nodes;

  ExprId add(Expr e) {
    nodes.push_back(std::move(e));
    return static_cast<ExprId>(nodes.size() - 1);
  }
  ExprId num(double v, std::string unit = "") {
    Expr e;
    e.kind = ExprKind::Number;
    e.number = v;
    e.text = std::move(unit);
    return add(std::move(e));
  }
  ExprId str(std::string v) {
    Expr e;
    e.kind = ExprKind::String;
    e.text = std::move(v);
    return add(std::move(e));
  }
  ExprId name(std::string n) {
    Expr e;
    e.kind = ExprKind::Name;
    e.text = std::move(n);
    return add(std::move(e));
  }
  ExprId member(ExprId base, std::string n) {
    Expr e;
    e.kind = ExprKind::Member;
    e.children = {base};
    e.text = std::move(n);
    return add(std::move(e));
  }
  ExprId index(ExprId base, ExprId i) {
    Expr e;
    e.kind = ExprKind::Index;
    e.children = {base, i};
    return add(std::move(e));
  }
  ExprId call(ExprId callee, std::vector<ExprId> args, std::vector<std::string> names) {
    Expr e;
    e.kind = ExprKind::Call;
    e.children = {callee};
    e.children.insert(e.children.end(), args.begin(), args.end());
    e.arg_names = std::move(names);
    return add(std::move(e));
  }
  ExprId unary(char op, ExprId x) {
    Expr e;
    e.kind = ExprKind::Unary;
    e.op = op;
    e.children = {x};
    return add(std::move(e));
  }
  ExprId binary(char op, ExprId a, ExprId b) {
    Expr e;
    e.kind = ExprKind::Binary;
    e.op = op;
    e.children = {a, b};
    return add(std::move(e));
  }
  ExprId tuple(std::vector<ExprId> xs) {
    Expr e;
    e.kind = ExprKind::Tuple;
    e.children = std::move(xs);
    return add(std::move(e));
  }
  std::string print(ExprId root) const { return l::to_sexpr(nodes, root); }
};

}  // namespace

CAD_TEST(default_expr_fields) {
  const Expr e;
  CAD_CHECK(e.kind == ExprKind::Number);
  CAD_CHECK(e.line == 1 && e.column == 1);
  CAD_CHECK_EXACT(e.number, 0.0);
  CAD_CHECK(e.text.empty());
  CAD_CHECK(e.op == 0);
  CAD_CHECK(e.children.empty() && e.arg_names.empty());
}

CAD_TEST(numbers_use_shortest_round_trip_form_and_unit) {
  Tree t;
  CAD_CHECK(t.print(t.num(8)) == "8");
  CAD_CHECK(t.print(t.num(0.5, "mm")) == "0.5mm");
  CAD_CHECK(t.print(t.num(1e-3)) == "0.001");
  CAD_CHECK(t.print(t.num(30, "deg")) == "30deg");
  CAD_CHECK(t.print(t.num(0.1)) == "0.1");
  CAD_CHECK(t.print(t.num(1e21)) == "1e+21");
  CAD_CHECK(t.print(t.num(123456789012.0)) == "123456789012");
  CAD_CHECK(t.print(t.num(-0.0)) == "-0");
  CAD_CHECK(t.print(t.num(2.5, "in")) == "2.5in");
}

CAD_TEST(strings_are_quoted_and_escaped) {
  Tree t;
  CAD_CHECK(t.print(t.str("cable_slot")) == "\"cable_slot\"");
  CAD_CHECK(t.print(t.str("")) == "\"\"");
  CAD_CHECK(t.print(t.str("M5x0.8")) == "\"M5x0.8\"");
  CAD_CHECK(t.print(t.str("a\"b")) == "\"a\\\"b\"");
  CAD_CHECK(t.print(t.str("a\\b")) == "\"a\\\\b\"");
  CAD_CHECK(t.print(t.str("a\nb\tc")) == "\"a\\nb\\tc\"");
  CAD_CHECK(t.print(t.str("caf\xc3\xa9 \r")) == "\"caf\xc3\xa9 \r\"");  // other bytes unchanged
}

CAD_TEST(names_members_and_indexes) {
  Tree t;
  CAD_CHECK(t.print(t.name("mill_3axis")) == "mill_3axis");
  const ExprId slot = t.name("cable_slot");
  CAD_CHECK(t.print(t.member(slot, "floor")) == "(. cable_slot floor)");
  const ExprId mount = t.name("mount");
  const ExprId m3 = t.index(mount, t.num(3));
  CAD_CHECK(t.print(m3) == "([] mount 3)");
  CAD_CHECK(t.print(t.member(m3, "bore")) == "(. ([] mount 3) bore)");
}

CAD_TEST(calls_with_positional_and_named_arguments) {
  Tree t;
  const ExprId block = t.call(t.name("block"), {t.num(100), t.num(60), t.num(20)}, {"", "", ""});
  CAD_CHECK(t.print(block) == "(call block 100 60 20)");
  const ExprId empty = t.call(t.name("origin"), {}, {});
  CAD_CHECK(t.print(empty) == "(call origin)");
  const ExprId center = t.tuple({t.num(50), t.num(30)});
  const ExprId size = t.tuple({t.num(40), t.num(12)});
  const ExprId rect = t.call(t.name("rect"), {center, size}, {"center", "size"});
  CAD_CHECK(t.print(rect) == "(call rect center:(tuple 50 30) size:(tuple 40 12))");
  const ExprId mixed = t.call(t.member(t.name("lib"), "grid"), {t.num(2), t.num(10, "mm")},
                              {"", "pitch"});
  CAD_CHECK(t.print(mixed) == "(call (. lib grid) 2 pitch:10mm)");
}

CAD_TEST(unary_binary_and_tuples) {
  Tree t;
  CAD_CHECK(t.print(t.unary('-', t.num(3))) == "(- 3)");
  CAD_CHECK(t.print(t.unary('+', t.name("Z"))) == "(+ Z)");
  const ExprId prod = t.binary('*', t.num(2), t.num(3));
  CAD_CHECK(t.print(t.binary('+', t.num(1), prod)) == "(+ 1 (* 2 3))");
  CAD_CHECK(t.print(t.binary('/', t.name("w"), t.num(2))) == "(/ w 2)");
  CAD_CHECK(t.print(t.binary('-', t.unary('-', t.num(1)), t.num(2))) == "(- (- 1) 2)");
  CAD_CHECK(t.print(t.tuple({t.num(1), t.num(2), t.num(3)})) == "(tuple 1 2 3)");
  const ExprId nested = t.tuple({t.tuple({t.num(0), t.num(0)}), t.str("x")});
  CAD_CHECK(t.print(nested) == "(tuple (tuple 0 0) \"x\")");
}

CAD_TEST(root_can_be_any_node) {
  // Printing a subtree prints only that subtree, whatever else is in the vector.
  Tree t;
  const ExprId a = t.num(1);
  const ExprId b = t.num(2);
  const ExprId sum = t.binary('+', a, b);
  t.binary('*', sum, t.num(4));
  CAD_CHECK(t.print(sum) == "(+ 1 2)");
  CAD_CHECK(t.print(b) == "2");
  CAD_CHECK(t.print(static_cast<ExprId>(t.nodes.size() - 1)) == "(* (+ 1 2) 4)");
}
