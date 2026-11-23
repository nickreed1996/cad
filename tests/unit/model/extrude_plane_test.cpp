// extrude_plane_test.cpp — acceptance tests for T-241: read_plane in cad/model/extrude_plane.hpp, the
// `plane` and `offset` statements of `op extrude` (D-015).
//
// - `plane XY`, `XZ`, `YZ` give the normal's axis 2, 1, 0; no `plane` statement is XY;
// - `offset` is a length that may be zero or negative, a number in the file's unit, a length with its
//   own unit, an expression or a parameter; no `offset` statement is 0;
// - errors, each with the statement (and expression) to blame: a second `plane` or `offset`, a plane
//   that is not one Name, a Name that is no plane, an offset that is not one expression, does not
//   evaluate or is not a length; the plane is read before the offset.
#include "cad/model/extrude_plane.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/op_args.hpp"
#include "cad/model/params.hpp"
#include "cad/model/units.hpp"

namespace l = cad::lang;
namespace m = cad::model;

namespace {

struct Read {
  l::SyntaxTree tree;
  m::PlaneArg p;
  bool parsed = false;
  l::StmtId op = 0;
};

// The part: `units` on line 2, a parameter on line 3, the op on line 4 and `body` from line 5.
Read read(std::string_view body, std::string_view units = "mm") {
  Read r;
  const std::string src = "part \"spacer\" {\n  units " + std::string(units) + "\n  param t = 4mm\n  op extrude \"body\" {\n" +
                          std::string(body) + "  }\n}\n";
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(src), r.tree, d) || r.tree.statements.empty()) return r;
  const m::ParamsResult params = m::collect_params(r.tree, r.tree.root);
  const m::FileUnits u = m::file_units(r.tree, r.tree.root);
  if (params.error != m::ParamError::none || u.error != m::UnitsError::none) return r;
  for (const l::StmtId id : r.tree.statements[r.tree.root].body)
    if (r.tree.statements[id].keyword == "op") r.op = id;
  if (r.op == 0) return r;
  r.parsed = true;
  r.p = m::read_plane(r.tree, r.op, std::span<const m::Param>(params.params.data(), params.params.size()), u.factor);
  return r;
}

bool is(const Read& r, std::uint8_t axis, double offset) {
  return r.parsed && r.p.error == m::ArgError::none && r.p.axis == axis && std::fabs(r.p.offset - offset) < 1e-12;
}

// Failed with `e` at a statement with `keyword` on `line`.
bool fails(const Read& r, m::ArgError e, std::string_view keyword, std::uint32_t line) {
  if (!r.parsed || r.p.error != e || r.p.stmt >= r.tree.statements.size()) return false;
  const l::Statement& s = r.tree.statements[r.p.stmt];
  return s.keyword == keyword && s.line == line;
}

std::uint32_t expr_column(const Read& r) {
  return r.p.expr != 0u && r.p.expr < r.tree.exprs.size() ? r.tree.exprs[r.p.expr].column : 0u;
}

}  // namespace

CAD_TEST(planes) {
  CAD_CHECK(is(read("    plane XY\n"), 2, 0.0));
  CAD_CHECK(is(read("    plane XZ\n"), 1, 0.0));
  CAD_CHECK(is(read("    plane YZ\n"), 0, 0.0));
  // No plane statement: XY. Other statements are not looked at.
  CAD_CHECK(is(read("    height 10\n"), 2, 0.0));
  CAD_CHECK(is(read(""), 2, 0.0));
  const m::PlaneArg none{};
  CAD_CHECK(none.error == m::ArgError::none && none.axis == 2u && none.stmt == 0u && none.expr == 0u);
}

CAD_TEST(offsets) {
  CAD_CHECK(is(read("    plane XZ\n    offset 5\n"), 1, 5.0));
  CAD_CHECK(is(read("    offset 5\n    plane YZ\n"), 0, 5.0));
  CAD_CHECK(is(read("    offset 0\n"), 2, 0.0));
  CAD_CHECK(is(read("    offset -12.5\n"), 2, -12.5));
  CAD_CHECK(is(read("    offset 0mm - 3mm\n"), 2, -3.0));
  CAD_CHECK(is(read("    offset t\n"), 2, 4.0));
  CAD_CHECK(is(read("    offset 2 * t - 10mm\n"), 2, -2.0));
  // The file's unit for a plain number, the length's own unit otherwise.
  CAD_CHECK(is(read("    offset 2\n", "in"), 2, 50.8));
  CAD_CHECK(is(read("    offset 2mm\n", "in"), 2, 2.0));
  CAD_CHECK(is(read("    offset 1in\n"), 2, 25.4));
}

CAD_TEST(plane_errors) {
  // A second plane (line 6).
  CAD_CHECK(fails(read("    plane XY\n    plane XZ\n"), m::ArgError::duplicate, "plane", 6));
  // Not one Name: no argument, two, a string, a number, a call, a block.
  for (const char* bad : {"    plane\n", "    plane XY XZ\n", "    plane \"XY\"\n", "    plane 2\n", "    plane XY(1)\n"}) {
    const Read r = read(bad);
    CAD_CHECK(fails(r, m::ArgError::bad_form, "plane", 5) && r.p.expr == 0u);
  }
  // A Name that is no plane: the Name is the expression to blame (line 5, column 11).
  for (const char* bad : {"    plane ZX\n", "    plane xy\n", "    plane top\n", "    plane XYZ\n", "    plane X\n"}) {
    const Read r = read(bad);
    CAD_CHECK(fails(r, m::ArgError::bad_form, "plane", 5) && expr_column(r) == 11u);
  }
  // The plane is read before the offset.
  CAD_CHECK(fails(read("    offset 5 5\n    plane ZX\n"), m::ArgError::bad_form, "plane", 6));
  // A failure leaves the defaults.
  const Read r = read("    plane ZX\n    offset 5\n");
  CAD_CHECK(r.p.axis == 2u && !(r.p.offset > 0.0));
}

CAD_TEST(offset_errors) {
  CAD_CHECK(fails(read("    offset 1\n    plane XZ\n    offset 2\n"), m::ArgError::duplicate, "offset", 7));
  for (const char* bad : {"    offset\n", "    offset 5 5\n"}) {
    const Read r = read(bad);
    CAD_CHECK(fails(r, m::ArgError::bad_form, "offset", 5) && r.p.expr == 0u);
  }
  // Does not evaluate: an unknown parameter (line 5, column 12).
  {
    const Read r = read("    offset nope\n");
    CAD_CHECK(fails(r, m::ArgError::eval, "offset", 5) && expr_column(r) == 12u);
    CAD_CHECK(r.p.eval.error != m::EvalError::none);
  }
  // Not a length: an angle, a string.
  for (const char* bad : {"    offset 30deg\n", "    offset \"far\"\n"}) {
    const Read r = read(bad);
    CAD_CHECK(r.parsed && (r.p.error == m::ArgError::not_length || r.p.error == m::ArgError::eval));
    CAD_CHECK(fails(r, r.p.error, "offset", 5) && expr_column(r) == 12u);
  }
  CAD_CHECK(fails(read("    offset 30deg\n"), m::ArgError::not_length, "offset", 5));
  // A failed offset keeps the plane that was read.
  const Read r = read("    plane YZ\n    offset 30deg\n");
  CAD_CHECK(r.p.error == m::ArgError::not_length && r.p.axis == 0u);
}
