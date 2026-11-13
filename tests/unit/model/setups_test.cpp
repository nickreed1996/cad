// setups_test.cpp — acceptance tests for T-120: collect_setups in cad/model/setups.hpp.
//
// - the SPEC §0 bracket's one setup; all six access directions as exact unit vectors; several setups in
//   file order; the same direction in two setups; spacing and parentheses do not matter;
// - setup statements inside nested blocks are not collected; other statements in a setup block are
//   skipped; a nested block can be asked for its own setups;
// - errors with the statement: bad form, bad name, duplicate names, no access, duplicate access, bad
//   access forms; the check order; the first error in file order wins; setups empty on error.
#include "cad/model/setups.hpp"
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
using m::SetupsError;

namespace {

l::SyntaxTree parse(std::string_view src) {
  l::SyntaxTree t;
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(src), t, d)) t.statements.clear();
  return t;
}

bool same(double a, double b) { return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b); }

bool vec_is(cad::math::Vec3 v, double x, double y, double z) { return same(v.x, x) && same(v.y, y) && same(v.z, z); }

bool fails(std::string_view src, SetupsError e, l::StmtId stmt) {
  const l::SyntaxTree t = parse(src);
  if (t.statements.empty()) return false;
  const m::SetupsResult r = m::collect_setups(t, t.root);
  return r.error == e && r.stmt == stmt && r.setups.empty();
}

// The access of a part with the one setup `setup s { access <dir> }`, or SetupsError of the failure.
SetupsError access_of(std::string_view dir, cad::math::Vec3& out) {
  const l::SyntaxTree t = parse("part p {\n  setup s { access " + std::string(dir) + " }\n}\n");
  if (t.statements.empty()) return SetupsError::none;
  const m::SetupsResult r = m::collect_setups(t, t.root);
  if (r.error == SetupsError::none && r.setups.size() == 1u) out = r.setups[0].access;
  return r.error;
}

}  // namespace

CAD_TEST(bracket) {
  const l::SyntaxTree t = parse(
      "part \"bracket\" {\n"                                 // 0
      "  units mm\n"                                         // 1
      "  process mill_3axis { stock block(100, 60, 20) }\n"  // 2, 3
      "  setup top { access +Z }\n"                          // 4, 5
      "  op face_mill \"top_face\" {\n"                      // 6
      "    setup top\n"                                      // 7
      "    depth 1\n"                                        // 8
      "  }\n"
      "}\n");
  CAD_REQUIRE(!t.statements.empty());
  const m::SetupsResult r = m::collect_setups(t, t.root);
  CAD_REQUIRE(r.error == SetupsError::none);
  CAD_CHECK(r.stmt == 0u);
  CAD_REQUIRE(r.setups.size() == 1u);
  CAD_CHECK(r.setups[0].name == "top" && r.setups[0].stmt == 4u && vec_is(r.setups[0].access, 0.0, 0.0, 1.0));
}

CAD_TEST(directions) {
  struct Case {
    const char* dir;
    double x, y, z;
  };
  for (const Case c : {Case{"+X", 1.0, 0.0, 0.0}, Case{"-X", -1.0, 0.0, 0.0}, Case{"+Y", 0.0, 1.0, 0.0},
                       Case{"-Y", 0.0, -1.0, 0.0}, Case{"+Z", 0.0, 0.0, 1.0}, Case{"-Z", 0.0, 0.0, -1.0},
                       Case{"+ Z", 0.0, 0.0, 1.0}, Case{"(-Y)", 0.0, -1.0, 0.0}, Case{"- X", -1.0, 0.0, 0.0}}) {
    cad::math::Vec3 v{9.0, 9.0, 9.0};
    CAD_CHECK(access_of(c.dir, v) == SetupsError::none);
    CAD_CHECK(vec_is(v, c.x, c.y, c.z));
  }
}

CAD_TEST(several) {
  const l::SyntaxTree t = parse(
      "part p {\n"                                        // 0
      "  setup top { access +Z }\n"                       // 1, 2
      "  op pocket \"a\" { setup top }\n"                 // 3, 4
      "  setup bottom {\n"                                // 5
      "    fixture vise(100)\n"                           // 6
      "    access -Z\n"                                   // 7
      "    datum stock.bottom\n"                          // 8
      "  }\n"
      "  setup side_1 { access +X }\n"                    // 9, 10
      "  setup top2 { access +Z }\n"                      // 11, 12
      "  op hole \"b\" {\n"                               // 13
      "    setup inner { access +Y }\n"                   // 14, 15
      "  }\n"
      "  setups x { access +Y }\n"                        // 16, 17
      "}\n");
  CAD_REQUIRE(!t.statements.empty());
  const m::SetupsResult r = m::collect_setups(t, t.root);
  CAD_REQUIRE(r.error == SetupsError::none);
  CAD_REQUIRE(r.setups.size() == 4u);
  CAD_CHECK(r.setups[0].name == "top" && r.setups[0].stmt == 1u && vec_is(r.setups[0].access, 0.0, 0.0, 1.0));
  CAD_CHECK(r.setups[1].name == "bottom" && r.setups[1].stmt == 5u && vec_is(r.setups[1].access, 0.0, 0.0, -1.0));
  CAD_CHECK(r.setups[2].name == "side_1" && r.setups[2].stmt == 9u && vec_is(r.setups[2].access, 1.0, 0.0, 0.0));
  CAD_CHECK(r.setups[3].name == "top2" && r.setups[3].stmt == 11u && vec_is(r.setups[3].access, 0.0, 0.0, 1.0));
  // A nested block can be asked for its own setups.
  const m::SetupsResult inner = m::collect_setups(t, 13);
  CAD_REQUIRE(inner.error == SetupsError::none && inner.setups.size() == 1u);
  CAD_CHECK(inner.setups[0].name == "inner" && inner.setups[0].stmt == 14u &&
            vec_is(inner.setups[0].access, 0.0, 1.0, 0.0));
  // No setups at all.
  const l::SyntaxTree e = parse("part p { units mm }");
  CAD_REQUIRE(!e.statements.empty());
  const m::SetupsResult re = m::collect_setups(e, e.root);
  CAD_CHECK(re.error == SetupsError::none && re.setups.empty() && re.stmt == 0u);
}

CAD_TEST(names) {
  for (const char* good : {"top", "_", "a1", "side_2", "stock", "_9x"}) {
    CAD_CHECK(m::detail::setup_name_ok(good));
  }
  for (const char* bad : {"", "Top", "1st", "a-b", "a.b", "a b", " a", "top[1..2]", "\xc3\xa9"}) {
    CAD_CHECK(!m::detail::setup_name_ok(bad));
  }
}

CAD_TEST(setup_errors) {
  CAD_CHECK(fails("part p { setup { access +Z } }", SetupsError::bad_form, 1));
  CAD_CHECK(fails("part p { setup top }", SetupsError::bad_form, 1));
  CAD_CHECK(fails("part p { setup \"top\" { access +Z } }", SetupsError::bad_form, 1));
  CAD_CHECK(fails("part p { setup top bottom { access +Z } }", SetupsError::bad_form, 1));
  CAD_CHECK(fails("part p { setup top = 1 { access +Z } }", SetupsError::bad_form, 1));
  CAD_CHECK(fails("part p { setup a.top { access +Z } }", SetupsError::bad_form, 1));
  CAD_CHECK(fails("part p { setup -top { access +Z } }", SetupsError::bad_form, 1));
  CAD_CHECK(fails("part p { setup Top { access +Z } }", SetupsError::bad_name, 1));
  CAD_CHECK(fails("part p { setup Top { } }", SetupsError::bad_name, 1));
  CAD_CHECK(fails("part p { setup top { access +Z }\n setup top { access -Z } }", SetupsError::duplicate, 3));
  // A duplicate name comes before the duplicate's own access problems.
  CAD_CHECK(fails("part p { setup top { access +Z }\n setup top { } }", SetupsError::duplicate, 3));
  CAD_CHECK(fails("part p { setup top { } }", SetupsError::no_access, 1));
  CAD_CHECK(fails("part p { setup top { fixture vise; datum { access +Z } } }", SetupsError::no_access, 1));
  CAD_CHECK(fails("part p { setup top { access +Z; fixture v; access +Z } }", SetupsError::duplicate_access, 4));
  CAD_CHECK(fails("part p { setup top { access Q; access +Z } }", SetupsError::duplicate_access, 3));
}

CAD_TEST(access_errors) {
  for (const char* dir : {"Z", "z", "+z", "+W", "+XY", "-(-Z)", "+Z + Z", "2 * Z", "+1", "+\"Z\"", "+Z.x",
                          "+Z(1)", "(0, 0, 1)", "+Z[1]", "+X Y", "+Z = 1", "+Z { }", "", "-x", "+ZZ"}) {
    const std::string src = std::string("part p {\n  setup s {\n    access ") + dir + "\n  }\n}\n";
    CAD_CHECK(fails(src, SetupsError::bad_access, 2));
  }
}

CAD_TEST(first_error_wins) {
  CAD_CHECK(fails("part p { setup a { access +Z }\n setup b { access W }\n setup a { access +Z } }",
                  SetupsError::bad_access, 4));
  CAD_CHECK(fails("part p { setup a { }\n setup B { access +Z } }", SetupsError::no_access, 1));
  CAD_CHECK(fails("part p { setup ok { access +X }\n setup B { access Q }\n setup { } }", SetupsError::bad_name, 3));
}
