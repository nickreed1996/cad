// eval_test.cpp — acceptance tests for T-097: evaluate in cad/model/eval.hpp.
//
// Expressions are written as source text and parsed with the real lexer and expression parser, so
// each case reads like the part file it stands for. Values are compared bit for bit with the same
// arithmetic done here in the order the task fixes, and errors with the exact node they name (found
// by its line and column in the source).
#include "cad/model/eval.hpp"
#include "cad_test.hpp"

#include <bit>
#include <cstdio>
#include <optional>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/ast.hpp"
#include "cad/lang/expr_parser.hpp"
#include "cad/lang/lexer.hpp"

namespace m = cad::model;
namespace lang = cad::lang;

namespace {

struct Parsed {
  std::vector<lang::Expr> nodes;
  lang::ExprId root = 0;
};

Parsed parse(std::string_view src) {
  const std::vector<lang::Token> toks = lang::tokenize(src);
  std::size_t pos = 0;
  Parsed p;
  std::vector<lang::Diagnostic> diags;
  const std::optional<lang::ExprId> r = lang::parse_expression(toks, pos, p.nodes, diags);
  if (!r) {
    // A test bug, not a library one: give evaluate a lone String node so every check on it fails.
    std::printf("  parse failed: %s\n", std::string(src).c_str());
    p.nodes.assign(1, lang::Expr{});
    p.nodes[0].kind = lang::ExprKind::String;
    p.root = 0;
    return p;
  }
  p.root = *r;
  return p;
}

m::EvalResult eval(std::string_view src, const std::vector<m::Param>& params = {}) {
  const Parsed p = parse(src);
  return m::evaluate(p.nodes, p.root, std::span<const m::Param>(params.data(), params.size()));
}

bool same(double a, double b) { return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b); }

bool is(const m::EvalResult& r, double value, m::Dim d) {
  const bool ok = r.error == m::EvalError::none && same(r.q.value, value) && r.q.dim == d;
  if (!ok) {
    std::printf("  got error %d value %.17g dim {%d,%d}, want %.17g {%d,%d}\n", static_cast<int>(r.error), r.q.value,
                r.q.dim.length, r.q.dim.angle, value, d.length, d.angle);
  }
  return ok;
}

// The error, at the node whose first token is at (line 1, column col) and whose kind is k.
bool fails(std::string_view src, m::EvalError e, std::uint32_t col, lang::ExprKind k,
           const std::vector<m::Param>& params = {}) {
  const Parsed p = parse(src);
  const m::EvalResult r = m::evaluate(p.nodes, p.root, std::span<const m::Param>(params.data(), params.size()));
  bool ok = r.error == e && r.at < p.nodes.size();
  if (ok) {
    const lang::Expr& n = p.nodes[r.at];
    ok = n.line == 1u && n.column == col && n.kind == k;
  }
  ok = ok && same(r.q.value, 0.0) && r.q.dim == m::Dim{};
  if (!ok) {
    std::printf("  %s: got error %d at %u\n", std::string(src).c_str(), static_cast<int>(r.error), r.at);
  }
  return ok;
}

constexpr m::Dim kNone{0, 0};
constexpr m::Dim kLen{1, 0};
constexpr m::Dim kAng{0, 1};

}  // namespace

CAD_TEST(unit_table) {
  struct Row {
    const char* unit;
    double factor;
    m::Dim dim;
  };
  const Row rows[] = {{"mm", 1.0, kLen},    {"cm", 10.0, kLen},  {"m", 1000.0, kLen},
                      {"um", 0.001, kLen},  {"in", 25.4, kLen},  {"ft", 304.8, kLen},
                      {"rad", 1.0, kAng},   {"deg", 0.017453292519943295, kAng}};
  for (const Row& r : rows) {
    double f = -1.0;
    m::Dim d{9, 9};
    CAD_CHECK(m::unit_factor(r.unit, f, d));
    CAD_CHECK(same(f, r.factor));
    CAD_CHECK(d == r.dim);
  }
  for (const char* bad : {"", "MM", "mil", "inch", "degs", "mm2", "km", "s"}) {
    double f = -1.0;
    m::Dim d{9, 9};
    CAD_CHECK(!m::unit_factor(bad, f, d));
    CAD_CHECK(same(f, -1.0));
    CAD_CHECK(d == (m::Dim{9, 9}));
  }
  static_assert([] {
    double f = 0.0;
    m::Dim d{};
    return m::unit_factor("in", f, d) && d == m::Dim{1, 0};
  }());
}

CAD_TEST(numbers_and_units) {
  CAD_CHECK(is(eval("8"), 8.0, kNone));
  CAD_CHECK(is(eval("10mm"), 10.0, kLen));
  CAD_CHECK(is(eval("2.5cm"), 2.5 * 10.0, kLen));
  CAD_CHECK(is(eval("1.5m"), 1.5 * 1000.0, kLen));
  CAD_CHECK(is(eval("5um"), 5.0 * 0.001, kLen));
  CAD_CHECK(is(eval("0.5in"), 0.5 * 25.4, kLen));
  CAD_CHECK(is(eval("3ft"), 3.0 * 304.8, kLen));
  CAD_CHECK(is(eval("2rad"), 2.0, kAng));
  CAD_CHECK(is(eval("30deg"), 30.0 * 0.017453292519943295, kAng));
  CAD_CHECK(is(eval("0.1in"), 0.1 * 25.4, kLen));
  CAD_CHECK(is(eval("-0"), -0.0, kNone));
  CAD_CHECK(is(eval("+7mm"), 7.0, kLen));
}

CAD_TEST(arithmetic) {
  CAD_CHECK(is(eval("10mm + 1in"), 10.0 + 25.4, kLen));
  CAD_CHECK(is(eval("1in - 10mm"), 25.4 - 10.0, kLen));
  CAD_CHECK(is(eval("2 * 3mm"), 2.0 * 3.0, kLen));
  CAD_CHECK(is(eval("10mm * 2mm"), 20.0, (m::Dim{2, 0})));
  CAD_CHECK(is(eval("6mm / 2mm"), 3.0, kNone));
  CAD_CHECK(is(eval("1 / 4mm"), 0.25, (m::Dim{-1, 0})));
  CAD_CHECK(is(eval("90deg / 2"), 90.0 * 0.017453292519943295 / 2.0, kAng));
  CAD_CHECK(is(eval("2mm * 3deg"), 2.0 * (3.0 * 0.017453292519943295), (m::Dim{1, 1})));
  CAD_CHECK(is(eval("(1 + 2) * 3"), 9.0, kNone));
  CAD_CHECK(is(eval("1 + 2 * 3"), 7.0, kNone));
  // Left to right: (0.1in + 0.2in) + 0.3in, each term converted first.
  CAD_CHECK(is(eval("0.1in + 0.2in + 0.3in"), (0.1 * 25.4 + 0.2 * 25.4) + 0.3 * 25.4, kLen));
  CAD_CHECK(is(eval("0.1in + (0.2in + 0.3in)"), 0.1 * 25.4 + (0.2 * 25.4 + 0.3 * 25.4), kLen));
  CAD_CHECK(is(eval("-(2mm - 5mm)"), 3.0, kLen));
  CAD_CHECK(is(eval("-(-4)"), 4.0, kNone));
  CAD_CHECK(is(eval("0 * -1"), -0.0, kNone));
  // Exponents up to 8 are fine.
  CAD_CHECK(is(eval("1mm * 1mm * 1mm * 1mm * 1mm * 1mm * 1mm * 1mm"), 1.0, (m::Dim{8, 0})));
  CAD_CHECK(is(eval("1 / (1mm * 1mm * 1mm * 1mm * 1mm * 1mm * 1mm * 1mm)"), 1.0, (m::Dim{-8, 0})));
}

CAD_TEST(names) {
  const std::vector<m::Param> ps{{"margin", {2.0, kLen}},
                                 {"angle", {0.5, kAng}},
                                 {"n", {4.0, kNone}},
                                 {"margin", {99.0, kLen}}};
  CAD_CHECK(is(eval("margin", ps), 2.0, kLen));  // the first match wins
  CAD_CHECK(is(eval("2 * margin + 1in", ps), 2.0 * 2.0 + 25.4, kLen));
  CAD_CHECK(is(eval("n * angle", ps), 2.0, kAng));
  CAD_CHECK(is(eval("-margin", ps), -2.0, kLen));
  // A Name's value is taken as given, even one no expression could produce.
  const std::vector<m::Param> odd{{"big", {std::numeric_limits<double>::max(), m::Dim{8, 0}}}};
  CAD_CHECK(is(eval("big", odd), std::numeric_limits<double>::max(), (m::Dim{8, 0})));
}

CAD_TEST(errors_and_where) {
  using K = lang::ExprKind;
  using E = m::EvalError;
  const std::vector<m::Param> ps{{"w", {10.0, kLen}}, {"a", {1.0, kAng}}};
  CAD_CHECK(fails("5furlong", E::unknown_unit, 1, K::Number));
  CAD_CHECK(fails("1mm + 2km", E::unknown_unit, 7, K::Number));
  CAD_CHECK(fails("q", E::unknown_name, 1, K::Name, ps));
  CAD_CHECK(fails("w + q", E::unknown_name, 5, K::Name, ps));
  // The first error, left to right, wins.
  CAD_CHECK(fails("q + 1zz", E::unknown_name, 1, K::Name, ps));
  CAD_CHECK(fails("1zz + q", E::unknown_unit, 1, K::Number, ps));
  CAD_CHECK(fails("10mm + 30deg", E::dim_mismatch, 1, K::Binary));
  CAD_CHECK(fails("1 + (w - 3)", E::dim_mismatch, 6, K::Binary, ps));
  CAD_CHECK(fails("w - a", E::dim_mismatch, 1, K::Binary, ps));
  CAD_CHECK(fails("1 / 0", E::division_by_zero, 1, K::Binary));
  CAD_CHECK(fails("1mm / (2mm - 2mm)", E::division_by_zero, 1, K::Binary));
  CAD_CHECK(fails("1 / -0", E::division_by_zero, 1, K::Binary));
  CAD_CHECK(fails("0 / 0", E::division_by_zero, 1, K::Binary));
  // Unsupported, at the node itself, before its children (whose names are unknown here).
  CAD_CHECK(fails("f(zz)", E::unsupported, 1, K::Call));
  CAD_CHECK(fails("\"text\"", E::unsupported, 1, K::String));
  CAD_CHECK(fails("(zz, 2)", E::unsupported, 1, K::Tuple));
  CAD_CHECK(fails("zz.b", E::unsupported, 1, K::Member));
  CAD_CHECK(fails("zz[1]", E::unsupported, 1, K::Index));
  CAD_CHECK(fails("1 + f(1)", E::unsupported, 5, K::Call));
  // Exponents: 9 is too many, at the multiplication that makes it.
  CAD_CHECK(fails("1mm * 1mm * 1mm * 1mm * 1mm * 1mm * 1mm * 1mm * 1mm", E::exponent_range, 1, K::Binary));
  CAD_CHECK(fails("1 / (1mm * 1mm * 1mm * 1mm * 1mm) / (1mm * 1mm * 1mm * 1mm)", E::exponent_range, 1,
                  K::Binary));
  CAD_CHECK(fails("2deg * (1rad * 1rad * 1rad * 1rad * 1rad * 1rad * 1rad * 1rad)", E::exponent_range, 1,
                  K::Binary));
  // The first overflowing product is reported, before a later exponent problem.
  CAD_CHECK(fails("1e300mm * 1e300mm * 1mm * 1mm * 1mm * 1mm * 1mm * 1mm * 1mm", E::not_finite, 1, K::Binary));
  // Non-finite results.
  CAD_CHECK(fails("1e308 * 10", E::not_finite, 1, K::Binary));
  CAD_CHECK(fails("1e308m", E::not_finite, 1, K::Number));
  CAD_CHECK(fails("-(1e308 + 1e308)", E::not_finite, 3, K::Binary));
  CAD_CHECK(fails("1e-300 / 1e300 + 1e308 / 1e-10", E::not_finite, 18, K::Binary));
  // An error inside a unary is reported where it was found.
  CAD_CHECK(fails("-zz", E::unknown_name, 2, K::Name));
}

CAD_TEST(error_order_at_one_node) {
  // '/' with a zero right operand and an exponent out of range: division_by_zero is listed first.
  const Parsed p = parse("(1 / 1mm) / (0 * 1mm * 1mm * 1mm * 1mm * 1mm * 1mm * 1mm * 1mm)");
  const m::EvalResult r = m::evaluate(p.nodes, p.root, std::span<const m::Param>());
  CAD_CHECK(r.error == m::EvalError::division_by_zero);
  CAD_CHECK(r.at == p.root);
  // The same exponents with a non-zero right operand: exponent_range at the root.
  const Parsed q = parse("(1 / 1mm) / (2 * 1mm * 1mm * 1mm * 1mm * 1mm * 1mm * 1mm * 1mm)");
  const m::EvalResult s = m::evaluate(q.nodes, q.root, std::span<const m::Param>());
  CAD_CHECK(s.error == m::EvalError::exponent_range);
  CAD_CHECK(s.at == q.root);
  // '*' with an exponent out of range and a value that overflows: exponent_range (checked first).
  const Parsed u = parse("1e200mm * 1mm * 1mm * 1mm * 1mm * 1mm * 1mm * 1mm * 1e200mm");
  const m::EvalResult v = m::evaluate(u.nodes, u.root, std::span<const m::Param>());
  CAD_CHECK(v.error == m::EvalError::exponent_range);
  CAD_CHECK(v.at == u.root);
  // An error in a subtree is reported at that subtree, not at the root above it.
  const Parsed w = parse("1 / (0 * 1mm * 1mm * 1mm * 1mm * 1mm * 1mm * 1mm * 1mm * 1mm)");
  const m::EvalResult x = m::evaluate(w.nodes, w.root, std::span<const m::Param>());
  CAD_CHECK(x.error == m::EvalError::exponent_range);
  CAD_CHECK(x.at != w.root && w.nodes[x.at].kind == lang::ExprKind::Binary && w.nodes[x.at].column == 6u);
}

CAD_TEST(success_reports_root) {
  const Parsed p = parse("1mm + 2mm * 3");
  const m::EvalResult r = m::evaluate(p.nodes, p.root, std::span<const m::Param>());
  CAD_CHECK(r.error == m::EvalError::none);
  CAD_CHECK(r.at == p.root);
  // A subtree can be evaluated on its own.
  const lang::ExprId rhs = p.nodes[p.root].children[1];
  const m::EvalResult s = m::evaluate(p.nodes, rhs, std::span<const m::Param>());
  CAD_CHECK(is(s, 6.0, kLen));
  CAD_CHECK(s.at == rhs);
}
