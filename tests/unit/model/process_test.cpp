// process_test.cpp — acceptance tests for T-119: read_process in cad/model/process.hpp.
//
// - the SPEC §0 bracket: mill_3axis with block stock 100 x 60 x 20 mm, and the process statement id;
// - no process statement: success, present false; process statements inside nested blocks are not read;
// - sizes through evaluate and as_length: units on the numbers, the file unit for plain numbers,
//   parameters (plain and lengths), expressions; other statements in the process block are skipped;
// - errors with statement, argument and evaluate's result: duplicate process (checked before the first
//   one's form), bad form, unknown process, no stock, duplicate stock, bad stock forms, evaluation
//   errors, sizes that are not lengths, sizes not finite and positive; failure fields reset.
#include "cad/model/process.hpp"
#include "cad_test.hpp"

#include <array>
#include <bit>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/params.hpp"
#include "cad/model/units.hpp"

namespace l = cad::lang;
namespace m = cad::model;
using m::EvalError;
using m::ProcessError;

namespace {

l::SyntaxTree parse(std::string_view src) {
  l::SyntaxTree t;
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(src), t, d)) t.statements.clear();
  return t;
}

bool same(double a, double b) { return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b); }

// read_process on the root of src, with the root's parameters and its file unit (mm when it has none).
m::ProcessResult run(const l::SyntaxTree& t) {
  const m::ParamsResult p = m::collect_params(t, t.root);
  const m::FileUnits u = m::file_units(t, t.root);
  const double factor = u.error == m::UnitsError::none ? u.factor : 1.0;
  return m::read_process(t, t.root, std::span<const m::Param>(p.params.data(), p.params.size()), factor);
}

bool sized(std::string_view src, double x, double y, double z, l::StmtId stmt) {
  const l::SyntaxTree t = parse(src);
  if (t.statements.empty()) return false;
  const m::ProcessResult r = run(t);
  return r.error == ProcessError::none && r.present && r.kind == m::ProcessKind::mill_3axis && same(r.size[0], x) &&
         same(r.size[1], y) && same(r.size[2], z) && r.stmt == stmt && r.expr == 0u &&
         r.eval.error == EvalError::none;
}

bool zero_size(const m::ProcessResult& r) {
  return same(r.size[0], 0.0) && same(r.size[1], 0.0) && same(r.size[2], 0.0);
}

// A failure with error e at statement stmt; when col > 0, expr must be the node starting at that line and
// column, otherwise expr must be 0.
bool fails(std::string_view src, ProcessError e, l::StmtId stmt, std::uint32_t line = 0, std::uint32_t col = 0,
           EvalError ee = EvalError::none) {
  const l::SyntaxTree t = parse(src);
  if (t.statements.empty()) return false;
  const m::ProcessResult r = run(t);
  if (r.error != e || r.stmt != stmt || r.present || !zero_size(r) || r.eval.error != ee) return false;
  if (col == 0) return r.expr == 0u;
  return r.expr < t.exprs.size() && t.exprs[r.expr].line == line && t.exprs[r.expr].column == col;
}

}  // namespace

CAD_TEST(bracket) {
  const l::SyntaxTree t = parse(
      "part \"bracket\" {\n"                                 // 0
      "  units mm\n"                                         // 1
      "  material \"6061-T6\"\n"                             // 2
      "  process mill_3axis { stock block(100, 60, 20) }\n"  // 3, 4
      "  setup top { access +Z }\n"                          // 5, 6
      "}\n");
  CAD_REQUIRE(!t.statements.empty());
  const m::ProcessResult r = run(t);
  CAD_REQUIRE(r.error == ProcessError::none);
  CAD_CHECK(r.present && r.kind == m::ProcessKind::mill_3axis && r.stmt == 3u && r.expr == 0u);
  CAD_CHECK(same(r.size[0], 100.0) && same(r.size[1], 60.0) && same(r.size[2], 20.0));
}

CAD_TEST(no_process) {
  for (const char* src : {"part p { units mm }", "part p { }",
                          "part p {\n  setup top {\n    process mill_3axis { stock block(1, 2, 3) }\n  }\n}\n",
                          "part p { processes mill_3axis { stock block(1, 2, 3) } }"}) {
    const l::SyntaxTree t = parse(src);
    CAD_REQUIRE(!t.statements.empty());
    const m::ProcessResult r = run(t);
    CAD_CHECK(r.error == ProcessError::none && !r.present && zero_size(r) && r.stmt == 0u && r.expr == 0u);
  }
  // A nested block can be asked for its own process.
  const l::SyntaxTree t = parse("part p {\n  setup top {\n    process mill_3axis { stock block(1, 2, 3) }\n  }\n}\n");
  CAD_REQUIRE(!t.statements.empty());
  const m::ProcessResult r = m::read_process(t, 1, std::span<const m::Param>(), 1.0);
  CAD_CHECK(r.error == ProcessError::none && r.present && r.stmt == 2u && same(r.size[2], 3.0));
}

CAD_TEST(sizes) {
  // Units on the numbers; plain numbers in the file unit.
  CAD_CHECK(sized("part p { units mm\n process mill_3axis { stock block(100mm, 2in, 1cm) } }", 100.0, 2.0 * 25.4,
                  10.0, 2));
  CAD_CHECK(sized("part p { units in\n process mill_3axis { stock block(4, 2.5, 0.75) } }", 4.0 * 25.4, 2.5 * 25.4,
                  0.75 * 25.4, 2));
  CAD_CHECK(sized("part p { units in\n process mill_3axis { stock block(100mm, 2, 1in) } }", 100.0, 2.0 * 25.4, 25.4,
                  2));
  CAD_CHECK(sized("part p { units cm\n process mill_3axis { stock block(1, 0.5, 2mm) } }", 10.0, 5.0, 2.0, 2));
  // Parameters (plain: file unit; with a unit: already mm) and expressions.
  CAD_CHECK(sized("part p {\n  units in\n  param w = 2\n  param h = 20mm\n"
                  "  process mill_3axis { stock block(w * 2, h, w + 1) }\n}\n",
                  4.0 * 25.4, 20.0, 3.0 * 25.4, 4));
  CAD_CHECK(sized("part p {\n  units mm\n  param t = 5mm\n  process mill_3axis { stock block(t * 4, (t + 1mm) * 2, 3) }\n}\n",
                  20.0, 12.0, 3.0, 3));
  // Other statements in the process block are skipped, before or after the stock.
  CAD_CHECK(sized("part p {\n  process mill_3axis {\n    tool endmill(6)\n    stock block(10, 20, 30)\n"
                  "    machine haas { x 500 }\n  }\n}\n",
                  10.0, 20.0, 30.0, 1));
  // The process may come anywhere in the block; tiny and large sizes are fine.
  CAD_CHECK(sized("part p { units mm\n op pocket \"a\" { }\n process mill_3axis { stock block(0.001, 1e6, 7) } }", 0.001,
                  1e6, 7.0, 3));
}

CAD_TEST(process_errors) {
  // A second process statement, whatever the first one holds.
  CAD_CHECK(fails("part p {\n  process mill_3axis { stock block(1, 2, 3) }\n  process mill_3axis { stock block(1, 2, 3) }\n}\n",
                  ProcessError::duplicate, 3));
  CAD_CHECK(fails("part p {\n  process lathe { }\n  units mm\n  process mill_3axis { stock block(1, 2, 3) }\n}\n",
                  ProcessError::duplicate, 3));
  // Form.
  CAD_CHECK(fails("part p { process mill_3axis }", ProcessError::bad_form, 1));
  CAD_CHECK(fails("part p { process { stock block(1, 2, 3) } }", ProcessError::bad_form, 1));
  CAD_CHECK(fails("part p { process \"mill_3axis\" { stock block(1, 2, 3) } }", ProcessError::bad_form, 1));
  CAD_CHECK(fails("part p { process mill_3axis fast { stock block(1, 2, 3) } }", ProcessError::bad_form, 1));
  CAD_CHECK(fails("part p { process mill_3axis = 1 { stock block(1, 2, 3) } }", ProcessError::bad_form, 1));
  CAD_CHECK(fails("part p { process mill.x3 { stock block(1, 2, 3) } }", ProcessError::bad_form, 1));
  CAD_CHECK(fails("part p { process lathe }", ProcessError::bad_form, 1));
  // Kind.
  CAD_CHECK(fails("part p { process lathe { stock block(1, 2, 3) } }", ProcessError::unknown_process, 1));
  CAD_CHECK(fails("part p { process Mill_3axis { stock block(1, 2, 3) } }", ProcessError::unknown_process, 1));
  CAD_CHECK(fails("part p { process mill_3axis_x { } }", ProcessError::unknown_process, 1));
  // Stock statements.
  CAD_CHECK(fails("part p { process mill_3axis { } }", ProcessError::no_stock, 1));
  CAD_CHECK(fails("part p { process mill_3axis { tool endmill(6); machine { stock block(1, 2, 3) } } }",
                  ProcessError::no_stock, 1));
  CAD_CHECK(fails("part p { process mill_3axis { stock block(1, 2, 3); tool t; stock block(1, 2, 3) } }",
                  ProcessError::duplicate_stock, 4));
  CAD_CHECK(fails("part p { process mill_3axis { stock box(1); stock block(1, 2, 3) } }",
                  ProcessError::duplicate_stock, 3));
}

CAD_TEST(stock_errors) {
  for (const char* stock : {"stock", "stock block", "stock block(1, 2)", "stock block(1, 2, 3, 4)", "stock block()",
                            "stock box(1, 2, 3)", "stock Block(1, 2, 3)", "stock a.block(1, 2, 3)",
                            "stock block(1, 2, 3) extra", "stock block(1, 2, 3) = 4", "stock block(1, 2, 3) { }",
                            "stock block(x: 1, 2, 3)", "stock block(1, 2, z: 3)", "stock (1, 2, 3)",
                            "stock \"block\"", "stock block(1, 2, 3)(4)"}) {
    const std::string src = std::string("part p {\n  process mill_3axis {\n    ") + stock + "\n  }\n}\n";
    CAD_CHECK(fails(src, ProcessError::bad_stock, 2));
  }
}

CAD_TEST(size_errors) {
  //          1         2         3
  // 123456789012345678901234567890123456789
  //     stock block(100, 60, 20)
  const auto src = [](std::string_view args, std::string_view pre = "") {
    return "part p {\n  units mm\n" + std::string(pre) + "  process mill_3axis {\n    stock block(" +
           std::string(args) + ")\n  }\n}\n";
  };
  // Line 4 holds the stock (line 5 with one extra line before); its arguments start at column 17.
  CAD_CHECK(fails(src("w, 60, 20"), ProcessError::eval, 3, 4, 17, EvalError::unknown_name));
  CAD_CHECK(fails(src("100, 60, w"), ProcessError::eval, 3, 4, 26, EvalError::unknown_name));
  CAD_CHECK(fails(src("100, 2parsec, 20"), ProcessError::eval, 3, 4, 22, EvalError::unknown_unit));
  CAD_CHECK(fails(src("100, 60, 1mm + 2deg"), ProcessError::eval, 3, 4, 26, EvalError::dim_mismatch));
  CAD_CHECK(fails(src("100 / 0, 60, 20"), ProcessError::eval, 3, 4, 17, EvalError::division_by_zero));
  CAD_CHECK(fails(src("\"a\", 60, 20"), ProcessError::eval, 3, 4, 17, EvalError::unsupported));
  // The first failing argument wins.
  CAD_CHECK(fails(src("100, v, w"), ProcessError::eval, 3, 4, 22, EvalError::unknown_name));
  CAD_CHECK(fails(src("100, 60deg, -1"), ProcessError::not_length, 3, 4, 22));
  // Not a length.
  CAD_CHECK(fails(src("100, 60, 20deg"), ProcessError::not_length, 3, 4, 26));
  CAD_CHECK(fails(src("100mm * 2mm, 60, 20"), ProcessError::not_length, 3, 4, 17));
  CAD_CHECK(fails(src("100, 1 / 2mm, 20"), ProcessError::not_length, 3, 4, 22));
  CAD_CHECK(fails(src("a, 60, 20", "  param a = 3rad\n"), ProcessError::not_length, 4, 5, 17));
  // Not finite and positive.
  CAD_CHECK(fails(src("100, 0, 20"), ProcessError::not_positive, 3, 4, 22));
  CAD_CHECK(fails(src("100, -0, 20"), ProcessError::not_positive, 3, 4, 22));
  CAD_CHECK(fails(src("-1, 60, 20"), ProcessError::not_positive, 3, 4, 17));
  CAD_CHECK(fails(src("100, 60, 2mm - 3mm"), ProcessError::not_positive, 3, 4, 26));
  CAD_CHECK(fails(src("a, 60, 20", "  param a = -2in\n"), ProcessError::not_positive, 4, 5, 17));
  // A plain number finite in the file unit that overflows when scaled to mm.
  const l::SyntaxTree t = parse("part p {\n  units in\n  process mill_3axis {\n    stock block(1e308, 60, 20)\n  }\n}\n");
  CAD_REQUIRE(!t.statements.empty());
  const m::ProcessResult r = run(t);
  CAD_CHECK(r.error == ProcessError::not_positive && r.stmt == 3u && !r.present && zero_size(r));
  CAD_CHECK(r.expr < t.exprs.size() && t.exprs[r.expr].column == 17u);
}
