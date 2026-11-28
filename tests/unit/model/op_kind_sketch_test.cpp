// op_kind_sketch_test.cpp — acceptance tests for T-374: `sketch` as an op kind (D-050).
//
// - cad/model/op_list.hpp: OpKind::sketch is the sixteenth kind (value 15), spelled "sketch"; it is
//   not process-native; is_shape_op is false for it and true for every other kind; collect_ops reads
//   `op sketch "<name>" { ... }` like any op;
// - cad/model/op_statements.hpp: a sketch block takes point, line, fix, coincident, horizontal,
//   vertical, distance and was, and nothing else;
// - cad/cli/check_cmd.hpp: no_process_lines gives no "no process assigned" line for a sketch.
#include "cad/cli/check_cmd.hpp"
#include "cad/model/op_list.hpp"
#include "cad/model/op_statements.hpp"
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

namespace {

l::SyntaxTree parse(std::string_view src) {
  l::SyntaxTree t;
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(src), t, d)) t.statements.clear();
  return t;
}

m::OpRecord rec(OpKind kind, const char* name) {
  m::OpRecord r;
  r.kind = kind;
  r.name = name;
  return r;
}

const OpKind kOthers[] = {OpKind::face_mill, OpKind::pocket,  OpKind::contour, OpKind::slot,  OpKind::hole,
                          OpKind::edge_break, OpKind::extrude, OpKind::revolve, OpKind::sweep, OpKind::loft,
                          OpKind::shell,     OpKind::fillet,  OpKind::chamfer, OpKind::boolean, OpKind::mirror};

}  // namespace

CAD_TEST(the_kind) {
  CAD_CHECK(static_cast<std::uint8_t>(OpKind::sketch) == 15u);
  OpKind k = OpKind::pocket;
  CAD_CHECK(m::op_kind("sketch", k) && k == OpKind::sketch);
  CAD_CHECK(m::op_kind_name(OpKind::sketch) == "sketch");
  for (const char* bad : {"Sketch", "sketches", "sketch ", "sketc"}) {
    OpKind j = OpKind::loft;
    CAD_CHECK(!m::op_kind(bad, j) && j == OpKind::loft);
  }
  // Not process-native, and not a shape.
  CAD_CHECK(!m::is_process_native(OpKind::sketch));
  CAD_CHECK(!m::is_shape_op(OpKind::sketch));
  // Every other kind is as it was: its value, its spelling, and it is a shape.
  std::uint8_t i = 0;
  for (const OpKind o : kOthers) {
    CAD_CHECK(static_cast<std::uint8_t>(o) == i && m::is_shape_op(o) && m::is_process_native(o) == (i < 6));
    OpKind back = OpKind::sketch;
    CAD_CHECK(m::op_kind(m::op_kind_name(o), back) && back == o && m::op_kind_name(o) != "sketch");
    ++i;
  }
  CAD_CHECK(i == 15u);
}

CAD_TEST(collected_like_any_op) {
  const l::SyntaxTree t = parse(
      "part p {\n  op sketch \"outline\" {\n    point a(0, 0)\n  }\n  op pocket \"window\" { }\n  op sketch \"s2\" { }\n}\n");
  CAD_REQUIRE(!t.statements.empty());
  const m::OpsResult r = m::collect_ops(t, t.root);
  CAD_REQUIRE(r.error == m::OpsError::none && r.ops.size() == 3u);
  CAD_CHECK(r.ops[0].kind == OpKind::sketch && r.ops[0].name == "outline" && !r.ops[0].pattern);
  CAD_CHECK(t.statements[r.ops[0].stmt].line == 2u);
  CAD_CHECK(r.ops[1].kind == OpKind::pocket && r.ops[2].kind == OpKind::sketch && r.ops[2].name == "s2");
  // The name rules are every op's: a sketch and another op may not share a base name.
  const l::SyntaxTree u = parse("part p {\n  op sketch \"a\" { }\n  op pocket \"a\" { }\n}\n");
  CAD_REQUIRE(!u.statements.empty());
  CAD_CHECK(m::collect_ops(u, u.root).error == m::OpsError::duplicate);
}

CAD_TEST(statements_of_a_sketch) {
  for (const char* k : {"point", "line", "fix", "coincident", "horizontal", "vertical", "distance", "was"})
    CAD_CHECK(m::op_takes(OpKind::sketch, k));
  for (const char* k : {"setup", "depth", "profile", "edge", "radius", "size", "parallel", "perpendicular", "angle", "equal",
                        "tangent", "arc", "circle", "Point", "points", "lines", "fixed", "", "pattern", "skip", "type"})
    CAD_CHECK(!m::op_takes(OpKind::sketch, k));
  // The sketch's own words belong to no other op with a list.
  for (const OpKind o : {OpKind::face_mill, OpKind::pocket, OpKind::hole, OpKind::chamfer, OpKind::fillet, OpKind::slot}) {
    for (const char* k : {"point", "line", "fix", "coincident", "horizontal", "vertical"}) CAD_CHECK(!m::op_takes(o, k));
  }
  // unknown_statement: the first statement in file order that a sketch does not take.
  const l::SyntaxTree t = parse(
      "part p {\n  op sketch \"s\" {\n    point a(0, 0)\n    point b(1, 0)\n    line a b\n    fix a\n    was \"old\"\n"
      "    horizontal e1\n    vertical e1\n    coincident a b\n    distance a b 4\n    setup top\n    depth 3\n  }\n}\n");
  CAD_REQUIRE(!t.statements.empty());
  const m::UnknownStmt u = m::unknown_statement(t, 1, OpKind::sketch);
  CAD_CHECK(u.found && t.statements[u.stmt].line == 12u);
  const l::SyntaxTree ok = parse("part p {\n  op sketch \"s\" {\n    point a(0, 0)\n    fix a\n  }\n}\n");
  CAD_REQUIRE(!ok.statements.empty());
  CAD_CHECK(!m::unknown_statement(ok, 1, OpKind::sketch).found);
}

CAD_TEST(no_process_warning) {
  // A sketch is not a shape, so nothing about it needs a process (D-050 point 6).
  CAD_CHECK(cad::cli::detail::no_process_lines(std::vector<m::OpRecord>{rec(OpKind::sketch, "outline")}).empty());
  // Among other ops: the neutral ones are still warned about, in order, and the sketches are left out.
  const std::vector<m::OpRecord> ops = {rec(OpKind::sketch, "s1"), rec(OpKind::extrude, "body"), rec(OpKind::pocket, "win"),
                                        rec(OpKind::sketch, "s2"), rec(OpKind::fillet, "soft")};
  CAD_CHECK(cad::cli::detail::no_process_lines(ops) ==
            "warn op extrude \"body\": no process assigned\nwarn op fillet \"soft\": no process assigned\n");
}
