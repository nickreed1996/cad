// op_list_test.cpp — acceptance tests for T-118: collect_ops in cad/model/op_list.hpp.
//
// - the op kinds of SPEC §4.1: spelling both ways, process-native flag, case-sensitive;
// - op names: plain identifiers and pattern ranges; every rule of detail::parse_op_name;
// - the ops of the SPEC §0 bracket in file order, with statement ids; other statements and ops inside
//   nested blocks are not collected;
// - errors with the statement: bad form, unknown kind, bad name, duplicate base names (ranges included);
//   the check order inside one statement; the first error in file order wins; ops empty on error.
#include "cad/model/op_list.hpp"
#include "cad_test.hpp"

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"

namespace l = cad::lang;
namespace m = cad::model;
using m::OpKind;
using m::OpsError;

namespace {

l::SyntaxTree parse(std::string_view src) {
  l::SyntaxTree t;
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(src), t, d)) t.statements.clear();
  return t;
}

bool fails(std::string_view src, OpsError e, l::StmtId stmt) {
  const l::SyntaxTree t = parse(src);
  if (t.statements.empty()) return false;
  const m::OpsResult r = m::collect_ops(t, t.root);
  return r.error == e && r.stmt == stmt && r.ops.empty();
}

// The error of a part with one op statement `op pocket "<name>" { }` (statement 1).
OpsError name_error(std::string_view name) {
  const l::SyntaxTree t = parse("part p {\n  op pocket \"" + std::string(name) + "\" { }\n}\n");
  if (t.statements.empty()) return OpsError::none;
  const m::OpsResult r = m::collect_ops(t, t.root);
  return r.error;
}

bool good_name(std::string_view text, std::string_view base, bool pattern, std::uint32_t first, std::uint32_t last) {
  std::string b = "?";
  bool p = !pattern;
  std::uint32_t f = 77;
  std::uint32_t s = 77;
  return m::detail::parse_op_name(text, b, p, f, s) && b == base && p == pattern && f == first && s == last;
}

bool bad_name(std::string_view text) {
  std::string b;
  bool p = false;
  std::uint32_t f = 0;
  std::uint32_t s = 0;
  return !m::detail::parse_op_name(text, b, p, f, s);
}

}  // namespace

CAD_TEST(kinds) {
  const char* names[] = {"face_mill", "pocket", "contour", "slot",   "hole",  "edge_break", "extrude", "revolve",
                         "sweep",     "loft",   "shell",   "fillet", "chamfer", "boolean",  "mirror"};
  for (std::uint8_t i = 0; i < 15; ++i) {
    OpKind k = OpKind::mirror;
    if (i == 14) k = OpKind::face_mill;
    CAD_CHECK(m::op_kind(names[i], k));
    CAD_CHECK(static_cast<std::uint8_t>(k) == i);
    CAD_CHECK(m::op_kind_name(k) == names[i]);
    CAD_CHECK(m::is_process_native(k) == (i < 6));
  }
  for (const char* bad : {"Pocket", "POCKET", "drill", "", "face-mill", "facemill", "pocket ", "op", "booleans"}) {
    OpKind k = OpKind::loft;
    CAD_CHECK(!m::op_kind(bad, k));
    CAD_CHECK(k == OpKind::loft);
  }
}

CAD_TEST(names_good) {
  CAD_CHECK(good_name("cable_slot", "cable_slot", false, 0, 0));
  CAD_CHECK(good_name("_", "_", false, 0, 0));
  CAD_CHECK(good_name("a1", "a1", false, 0, 0));
  CAD_CHECK(good_name("_9", "_9", false, 0, 0));
  CAD_CHECK(good_name("stock2", "stock2", false, 0, 0));
  CAD_CHECK(good_name("stocks", "stocks", false, 0, 0));
  CAD_CHECK(good_name("my_stock", "my_stock", false, 0, 0));
  CAD_CHECK(good_name("mount[1..4]", "mount", true, 1, 4));
  CAD_CHECK(good_name("m[1..1]", "m", true, 1, 1));
  CAD_CHECK(good_name("m[7..10]", "m", true, 7, 10));
  CAD_CHECK(good_name("m[1..999999999]", "m", true, 1, 999999999u));
  CAD_CHECK(good_name("m[999999999..999999999]", "m", true, 999999999u, 999999999u));
  CAD_CHECK(good_name("m[10..20]", "m", true, 10, 20));
}

CAD_TEST(names_bad) {
  for (const char* bad :
       {"", "Slot", "slotA", "1a", "9", "a-b", "a.b", "a b", " a", "a ", "stock", "a[1]", "a[0..2]", "a[1..0]",
        "a[01..3]", "a[1..03]", "a[2..1]", "a[1..2]x", "a[1..2", "a[1..2]]", "a[]", "a[..]", "a[1..]", "a[..2]",
        "a[1...2]", "a[1.2]", "a[1..1234567890]", "a[1234567890..1234567891]", "a[1..2][3..4]", "[1..2]",
        "a(1..2)", "a[ 1..2]", "a[1..2 ]", "a[-1..2]", "a[+1..2]", "a[1..2.0]", "\xc3\xa9t\xc3\xa9", "a\tb"}) {
    CAD_CHECK(bad_name(bad));
  }
  CAD_CHECK(bad_name("stock[1..2]"));
}

CAD_TEST(bracket) {
  const l::SyntaxTree t = parse(
      "part \"bracket\" {\n"                                      // 0
      "  units mm\n"                                              // 1
      "  material \"6061-T6\"\n"                                  // 2
      "  process mill_3axis { stock block(100, 60, 20) }\n"       // 3, 4
      "  setup top { access +Z }\n"                               // 5, 6
      "  op face_mill \"top_face\" {\n"                           // 7
      "    setup top\n"                                           // 8
      "    depth 1\n"                                             // 9
      "  }\n"
      "  op pocket    \"cable_slot\" {\n"                         // 10
      "    setup top\n"                                           // 11
      "    profile rect(center: (50, 30), size: (40, 12))\n"      // 12
      "    depth 8\n"                                             // 13
      "    corner_radius 3\n"                                     // 14
      "  }\n"
      "  op hole \"mount[1..4]\" {\n"                             // 15
      "    setup top\n"                                           // 16
      "    type tapped \"M5x0.8\"\n"                              // 17
      "    depth 10\n"                                            // 18
      "    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))\n"  // 19
      "  }\n"
      "}\n");
  CAD_REQUIRE(!t.statements.empty());
  const m::OpsResult r = m::collect_ops(t, t.root);
  CAD_REQUIRE(r.error == OpsError::none);
  CAD_CHECK(r.stmt == 0u);
  CAD_REQUIRE(r.ops.size() == 3u);
  CAD_CHECK(r.ops[0].kind == OpKind::face_mill && r.ops[0].name == "top_face" && !r.ops[0].pattern &&
            r.ops[0].first == 0u && r.ops[0].last == 0u && r.ops[0].stmt == 7u);
  CAD_CHECK(r.ops[1].kind == OpKind::pocket && r.ops[1].name == "cable_slot" && !r.ops[1].pattern &&
            r.ops[1].stmt == 10u);
  CAD_CHECK(r.ops[2].kind == OpKind::hole && r.ops[2].name == "mount" && r.ops[2].pattern &&
            r.ops[2].first == 1u && r.ops[2].last == 4u && r.ops[2].stmt == 15u);
}

CAD_TEST(direct_children_only) {
  const l::SyntaxTree t = parse(
      "part p {\n"                               // 0
      "  setup top {\n"                          // 1
      "    op pocket \"inner\" { }\n"            // 2
      "  }\n"
      "  op extrude \"a\" {\n"                   // 3
      "    op hole \"nested\" { }\n"             // 4
      "  }\n"
      "  ops pocket \"not_an_op\" { }\n"         // 5
      "  op mirror \"b\" { }\n"                  // 6
      "}\n");
  CAD_REQUIRE(!t.statements.empty());
  const m::OpsResult r = m::collect_ops(t, t.root);
  CAD_REQUIRE(r.error == OpsError::none);
  CAD_REQUIRE(r.ops.size() == 2u);
  CAD_CHECK(r.ops[0].kind == OpKind::extrude && r.ops[0].name == "a" && r.ops[0].stmt == 3u);
  CAD_CHECK(r.ops[1].kind == OpKind::mirror && r.ops[1].name == "b" && r.ops[1].stmt == 6u);
  // A nested block can be asked for its own ops.
  const m::OpsResult inner = m::collect_ops(t, 1);
  CAD_REQUIRE(inner.error == OpsError::none && inner.ops.size() == 1u);
  CAD_CHECK(inner.ops[0].name == "inner" && inner.ops[0].stmt == 2u);
  // A block with no ops, and a block that is empty.
  const l::SyntaxTree e = parse("part p {\n  units mm\n}\n");
  CAD_REQUIRE(!e.statements.empty());
  const m::OpsResult re = m::collect_ops(e, e.root);
  CAD_CHECK(re.error == OpsError::none && re.ops.empty() && re.stmt == 0u);
  const l::SyntaxTree e2 = parse("part p { }\n");
  CAD_REQUIRE(!e2.statements.empty());
  CAD_CHECK(m::collect_ops(e2, e2.root).ops.empty());
}

CAD_TEST(bad_form) {
  CAD_CHECK(fails("part p { op pocket { } }", OpsError::bad_form, 1));
  CAD_CHECK(fails("part p { op pocket \"a\" }", OpsError::bad_form, 1));
  CAD_CHECK(fails("part p { op \"a\" pocket { } }", OpsError::bad_form, 1));
  CAD_CHECK(fails("part p { op pocket a { } }", OpsError::bad_form, 1));
  CAD_CHECK(fails("part p { op pocket \"a\" = 1 { } }", OpsError::bad_form, 1));
  CAD_CHECK(fails("part p { op pocket \"a\" \"b\" { } }", OpsError::bad_form, 1));
  CAD_CHECK(fails("part p { op pocket \"a\" 3 { } }", OpsError::bad_form, 1));
  CAD_CHECK(fails("part p { op x.pocket \"a\" { } }", OpsError::bad_form, 1));
  CAD_CHECK(fails("part p { op pocket(1) \"a\" { } }", OpsError::bad_form, 1));
  CAD_CHECK(fails("part p { op { } }", OpsError::bad_form, 1));
  CAD_CHECK(fails("part p { op }", OpsError::bad_form, 1));
  CAD_CHECK(fails("part p { op \"a\" { } }", OpsError::bad_form, 1));
  // Form comes before kind and name: an unknown kind with a bad form is bad_form.
  CAD_CHECK(fails("part p { op drill \"A\" }", OpsError::bad_form, 1));
}

CAD_TEST(unknown_kind_and_bad_name) {
  CAD_CHECK(fails("part p { op drill \"a\" { } }", OpsError::unknown_kind, 1));
  CAD_CHECK(fails("part p { op Pocket \"a\" { } }", OpsError::unknown_kind, 1));
  // Kind comes before name.
  CAD_CHECK(fails("part p { op drill \"A\" { } }", OpsError::unknown_kind, 1));
  CAD_CHECK(fails("part p { op pocket \"A\" { } }", OpsError::bad_name, 1));
  CAD_CHECK(fails("part p { units mm\n op hole \"stock\" { depth 3 } }", OpsError::bad_name, 2));
  CAD_CHECK(name_error("mount[2..1]") == OpsError::bad_name);
  CAD_CHECK(name_error("mount[0..3]") == OpsError::bad_name);
  CAD_CHECK(name_error("mount[1..4]") == OpsError::none);
  CAD_CHECK(name_error("") == OpsError::bad_name);
  CAD_CHECK(name_error("cable slot") == OpsError::bad_name);
}

CAD_TEST(duplicates) {
  CAD_CHECK(fails("part p { op pocket \"a\" { }\n op hole \"a\" { } }", OpsError::duplicate, 2));
  CAD_CHECK(fails("part p { op hole \"mount[1..2]\" { }\n op hole \"mount[3..4]\" { } }", OpsError::duplicate, 2));
  CAD_CHECK(fails("part p { op hole \"mount\" { }\n op hole \"mount[1..2]\" { } }", OpsError::duplicate, 2));
  CAD_CHECK(fails("part p { op hole \"m[1..2]\" { }\n op hole \"m\" { } }", OpsError::duplicate, 2));
  CAD_CHECK(fails("part p { op pocket \"a\" { }\n op pocket \"b\" { }\n units mm\n op slot \"b\" { } }",
                  OpsError::duplicate, 4));
  // Prefixes and near names are not duplicates.
  const l::SyntaxTree t = parse("part p { op pocket \"a\" { }\n op pocket \"ab\" { }\n op pocket \"a_\" { }\n"
                                " op pocket \"b[1..2]\" { }\n op pocket \"b1\" { } }");
  CAD_REQUIRE(!t.statements.empty());
  const m::OpsResult r = m::collect_ops(t, t.root);
  CAD_CHECK(r.error == OpsError::none && r.ops.size() == 5u);
}

CAD_TEST(first_error_wins) {
  // The first op with any error stops the walk, whatever the later ones hold.
  CAD_CHECK(fails("part p { op pocket \"a\" { }\n op pocket \"a\" { }\n op drill \"b\" { } }", OpsError::duplicate, 2));
  CAD_CHECK(fails("part p { op drill \"b\" { }\n op pocket \"a\" { }\n op pocket \"a\" { } }", OpsError::unknown_kind, 1));
  CAD_CHECK(fails("part p { op pocket \"ok\" { }\n op pocket \"Bad\" { }\n op pocket { } }", OpsError::bad_name, 2));
  CAD_CHECK(fails("part p { op pocket \"ok\" { }\n op pocket { }\n op pocket \"Bad\" { } }", OpsError::bad_form, 2));
}
