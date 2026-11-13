// units_test.cpp — acceptance tests for T-111: file_units and as_length in cad/model/units.hpp.
//
// - every length unit of the table as the file unit, with its factor and name;
// - errors with the statement: missing, a second units statement, bad form (no argument, two, a
//   number, a string, a value, a block), a unit that is not a length (deg, rad, an unknown name);
//   units inside nested blocks are not the file's;
// - as_length: plain numbers take the file unit, lengths keep their value (bit for bit), other
//   dimensions are refused.
#include "cad/model/units.hpp"
#include "cad_test.hpp"

#include <bit>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"

namespace l = cad::lang;
namespace m = cad::model;
using m::UnitsError;

namespace {

l::SyntaxTree parse(std::string_view src) {
  l::SyntaxTree t;
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(src), t, d)) t.statements.clear();
  return t;
}

bool same(double a, double b) { return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b); }

bool fails(std::string_view src, UnitsError e, l::StmtId stmt) {
  const l::SyntaxTree t = parse(src);
  if (t.statements.empty()) return false;
  const m::FileUnits u = m::file_units(t, t.root);
  return u.error == e && u.stmt == stmt && same(u.factor, 0.0) && u.name.empty();
}

}  // namespace

CAD_TEST(length_units) {
  struct Case {
    const char* unit;
    double factor;
  };
  for (const Case c : {Case{"mm", 1.0}, Case{"cm", 10.0}, Case{"m", 1000.0}, Case{"um", 0.001}, Case{"in", 25.4},
                       Case{"ft", 304.8}}) {
    const l::SyntaxTree t = parse(std::string("part p {\n  param a = 1\n  units ") + c.unit + "\n  depth 3\n}\n");
    CAD_REQUIRE(!t.statements.empty());
    const m::FileUnits u = m::file_units(t, t.root);
    CAD_CHECK(u.error == UnitsError::none && same(u.factor, c.factor) && u.name == c.unit && u.stmt == 2u);
  }
}

CAD_TEST(errors) {
  CAD_CHECK(fails("part p { depth 3 }", UnitsError::missing, 0));
  CAD_CHECK(fails("part p { units mm; depth 3; units mm }", UnitsError::duplicate, 3));
  CAD_CHECK(fails("part p { units in; units mm }", UnitsError::duplicate, 2));
  CAD_CHECK(fails("part p { units }", UnitsError::bad_form, 1));
  CAD_CHECK(fails("part p { units mm in }", UnitsError::bad_form, 1));
  CAD_CHECK(fails("part p { units 25.4 }", UnitsError::bad_form, 1));
  CAD_CHECK(fails("part p { units \"mm\" }", UnitsError::bad_form, 1));
  CAD_CHECK(fails("part p { units mm = 2 }", UnitsError::bad_form, 1));
  CAD_CHECK(fails("part p { units mm { } }", UnitsError::bad_form, 1));
  CAD_CHECK(fails("part p { units a.mm }", UnitsError::bad_form, 1));
  CAD_CHECK(fails("part p { units deg }", UnitsError::not_length, 1));
  CAD_CHECK(fails("part p { units rad }", UnitsError::not_length, 1));
  CAD_CHECK(fails("part p { units furlong }", UnitsError::not_length, 1));
  CAD_CHECK(fails("part p { units MM }", UnitsError::not_length, 1));
  // The first problem in file order: a bad first units statement before a duplicate.
  CAD_CHECK(fails("part p { units deg; units mm }", UnitsError::not_length, 1));
  // Units in a nested block are not the file's.
  CAD_CHECK(fails("part p { op x { units mm } }", UnitsError::missing, 0));
  const l::SyntaxTree t = parse("part p { units in; op x { units mm } }");
  CAD_REQUIRE(!t.statements.empty());
  const m::FileUnits u = m::file_units(t, t.root);
  CAD_CHECK(u.error == UnitsError::none && same(u.factor, 25.4) && u.name == "in" && u.stmt == 1u);
}

CAD_TEST(as_length) {
  const m::LengthResult plain = m::as_length(m::Quantity{2.5, m::Dim{0, 0}}, 25.4);
  CAD_CHECK(plain.error == m::LengthError::none && same(plain.mm, 2.5 * 25.4));
  const m::LengthResult len = m::as_length(m::Quantity{0.1, m::Dim{1, 0}}, 25.4);
  CAD_CHECK(len.error == m::LengthError::none && same(len.mm, 0.1));
  const m::LengthResult neg = m::as_length(m::Quantity{-0.0, m::Dim{0, 0}}, 1.0);
  CAD_CHECK(neg.error == m::LengthError::none && same(neg.mm, -0.0));
  for (const m::Dim d : {m::Dim{0, 1}, m::Dim{2, 0}, m::Dim{-1, 0}, m::Dim{1, 1}}) {
    const m::LengthResult r = m::as_length(m::Quantity{3.0, d}, 1.0);
    CAD_CHECK(r.error == m::LengthError::not_length && same(r.mm, 0.0));
  }
}
