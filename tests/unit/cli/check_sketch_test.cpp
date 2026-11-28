// check_sketch_test.cpp — acceptance tests for T-380: the under-constrained warning of a sketch
// (cad/cli/check_sketch.hpp: detail::free_coordinates_text, detail::under_constrained_lines;
// SPEC §4.2.3, D-053).
//
// - free coordinates by name: column 2i is `<point i>.u`, column 2i + 1 is `<point i>.v`;
// - one warning line per under-constrained sketch of the part, in file order, with the count;
// - no line for a fully constrained sketch, a sketch that fails, or a part that does not read.
#include "cad/cli/check_sketch.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/sketch_points.hpp"

namespace l = cad::lang;
namespace m = cad::model;
namespace d = cad::cli::detail;

namespace {

std::vector<m::SketchPoint> points(const std::vector<std::string>& names) {
  std::vector<m::SketchPoint> out;
  for (const std::string& n : names) {
    m::SketchPoint p;
    p.name = n;
    out.push_back(p);
  }
  return out;
}

// under_constrained_lines of a part with `units mm` and the statements in `rest`; "PARSE" when the
// text does not parse.
std::string lines(std::string_view rest, double tol = 1e-6, std::string_view units = "  units mm\n") {
  l::SyntaxTree t;
  std::vector<l::Diagnostic> diags;
  const std::string src = "part \"p\" {\n" + std::string(units) + std::string(rest) + "}\n";
  if (!l::parse_file(l::tokenize(src), t, diags) || t.statements.empty()) return "PARSE";
  return d::under_constrained_lines(t, t.root, tol);
}

std::string sk(std::string_view name, std::string_view body) {
  return "  op sketch \"" + std::string(name) + "\" {\n" + std::string(body) + "  }\n";
}

// The design note's rectangle without its last constraint (`vertical e4`): d may slide sideways.
const char* const kRect =
    "    point a(0, 0)\n    point b(38, 1)\n    point c(41, 29)\n    point d(3, 30)\n"
    "    line a b\n    line b c\n    line c d\n    line d a\n"
    "    fix a\n    horizontal e1\n    vertical e2\n    horizontal e3\n    distance a b 40\n    distance b c 30\n";

}  // namespace

CAD_TEST(coordinates_by_name) {
  const std::vector<m::SketchPoint> p = points({"a", "b", "corner_3", "d"});
  CAD_CHECK(d::free_coordinates_text(p, std::vector<std::size_t>{}) == "");
  CAD_CHECK(d::free_coordinates_text(p, std::vector<std::size_t>{6}) == "d.u");
  CAD_CHECK(d::free_coordinates_text(p, std::vector<std::size_t>{7}) == "d.v");
  CAD_CHECK(d::free_coordinates_text(p, std::vector<std::size_t>{0}) == "a.u");
  CAD_CHECK(d::free_coordinates_text(p, std::vector<std::size_t>{1, 2, 3}) == "a.v, b.u, b.v");
  CAD_CHECK(d::free_coordinates_text(p, std::vector<std::size_t>{0, 1, 2, 3, 4, 5, 6, 7}) ==
            "a.u, a.v, b.u, b.v, corner_3.u, corner_3.v, d.u, d.v");
  // In the order given, whatever it is.
  CAD_CHECK(d::free_coordinates_text(p, std::vector<std::size_t>{5, 0}) == "corner_3.v, a.u");
}

CAD_TEST(the_warning_line) {
  CAD_CHECK(lines(sk("outline", kRect)) == "warn op sketch \"outline\": under-constrained: 1 degree of freedom: d.u\n");
  // Fully constrained: no line.
  CAD_CHECK(lines(sk("outline", std::string(kRect) + "    vertical e4\n")) == "");
  // A lone distance leaves three of four coordinates free.
  CAD_CHECK(lines(sk("s", "    point a(0, 0)\n    point b(38, 5)\n    distance a b 40\n")) ==
            "warn op sketch \"s\": under-constrained: 3 degrees of freedom: a.v, b.u, b.v\n");
  // No constraints at all: every coordinate.
  CAD_CHECK(lines(sk("s", "    point p(1, 2)\n    point q(3, 4)\n    line p q\n")) ==
            "warn op sketch \"s\": under-constrained: 4 degrees of freedom: p.u, p.v, q.u, q.v\n");
  CAD_CHECK(lines(sk("s", "    point p(1, 2)\n    fix p\n    point q(3, 4)\n    horizontal p q\n")) ==
            "warn op sketch \"s\": under-constrained: 1 degree of freedom: q.u\n");
  // An empty sketch has nothing free.
  CAD_CHECK(lines(sk("s", "")) == "");
  // Parameters and units reach the sketch: with them it reads, and is under-constrained as before.
  CAD_CHECK(lines("  param w = 2\n" + sk("s", "    point a(0, 0)\n    point b(w, 0)\n    fix a\n    distance a b 2 * w\n"), 1e-6,
                  "  units in\n") == "warn op sketch \"s\": under-constrained: 1 degree of freedom: b.v\n");
}

CAD_TEST(every_sketch_in_file_order) {
  const std::string part =
      sk("first", "    point a(0, 0)\n") + "  op pocket \"other\" {\n    setup top\n  }\n" +
      sk("full", "    point a(0, 0)\n    fix a\n") + sk("last", "    point m(0, 0)\n    point n(5, 5)\n    fix m\n    vertical m n\n");
  CAD_CHECK(lines(part) == "warn op sketch \"first\": under-constrained: 2 degrees of freedom: a.u, a.v\n"
                           "warn op sketch \"last\": under-constrained: 1 degree of freedom: n.v\n");
  // Only sketches: an op of another kind is not solved, whatever its block holds.
  CAD_CHECK(lines("  op sweep \"path\" {\n    point a(0, 0)\n  }\n" + sk("s", "    point q(0, 0)\n")) ==
            "warn op sketch \"s\": under-constrained: 2 degrees of freedom: q.u, q.v\n");
  // No sketches: nothing.
  CAD_CHECK(lines("  op pocket \"other\" {\n    setup top\n  }\n") == "");
  CAD_CHECK(lines("") == "");
}

CAD_TEST(no_line_when_it_cannot_be_said) {
  // A sketch that is refused or does not solve gets no line here (the build reports it); the others
  // still get theirs.
  const std::string loose = sk("loose", "    point a(0, 0)\n");
  const char* const want = "warn op sketch \"loose\": under-constrained: 2 degrees of freedom: a.u, a.v\n";
  CAD_CHECK(lines(sk("bad", "    point a(0, 0)\n    fix z\n") + loose) == want);
  CAD_CHECK(lines(sk("contra", "    point a(0, 0)\n    point b(10, 0)\n    point c(1, 1)\n    fix a\n    fix b\n    distance a b 4\n") + loose) == want);
  CAD_CHECK(lines(loose + sk("bad", "    point e1(0, 0)\n")) == want);
  // A sketch with a range in its name is not a sketch the build accepts: no line.
  CAD_CHECK(lines(sk("s[1..2]", "    point a(0, 0)\n") + loose) == want);
  // The part's units, params or ops do not read: nothing at all.
  CAD_CHECK(lines(loose, 1e-6, "") == "");
  CAD_CHECK(lines("  param w = nope\n" + loose) == "");
  CAD_CHECK(lines(loose + "  op blob \"x\" {\n  }\n") == "");
  CAD_CHECK(lines(loose + loose) == "");  // two ops with one name
  // A tolerance that is not usable: the solve is refused, so no line.
  CAD_CHECK(lines(loose, 0.0) == "");
  // The body tolerance is passed on: a and b fixed 10 apart and asked to be 10.000003 apart solve at
  // 1e-2 (free: c) and not at 1e-6.
  const std::string near_miss = sk("n", "    point a(0, 0)\n    point b(10, 0)\n    point c(1, 1)\n    fix a\n    fix b\n    distance a b 10.000003\n");
  CAD_CHECK(lines(near_miss, 1e-2) == "warn op sketch \"n\": under-constrained: 2 degrees of freedom: c.u, c.v\n");
  CAD_CHECK(lines(near_miss, 1e-6) == "");
  // The file's unit is passed on: a and b are fixed 10 in apart, which is the 254 mm they are asked
  // to be apart, so the sketch solves and only c is free.
  CAD_CHECK(lines(sk("n", "    point a(0, 0)\n    point b(10, 0)\n    point c(1, 1)\n    fix a\n    fix b\n    distance a b 254mm\n"), 1e-6,
                  "  units in\n") == "warn op sketch \"n\": under-constrained: 2 degrees of freedom: c.u, c.v\n");
}
