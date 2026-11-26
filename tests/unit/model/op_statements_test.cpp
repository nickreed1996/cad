// op_statements_test.cpp — acceptance tests for T-225: op_takes and unknown_statement in
// cad/model/op_statements.hpp — which statements an op block of each kind may hold, and the first
// one it may not.
//
// - op_takes: the keywords of face_mill, pocket and hole, exactly and case-sensitively; a keyword
//   of one kind is not one of another; the kinds with no runner yet take anything;
// - unknown_statement: nothing found in SPEC §0's bracket ops; the first unknown direct child in
//   file order; nested statements are not looked at; an empty block.
#include "cad/model/op_statements.hpp"
#include "cad_test.hpp"

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/ast.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/op_list.hpp"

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

// `part p {\n  op <kind> "a" {\n<lines>  }\n}\n`: the op is statement 1 and its first child, if any,
// statement 2 on line 3.
std::string src_of(std::string_view kind, std::string_view lines) {
  return "part p {\n  op " + std::string(kind) + " \"a\" {\n" + std::string(lines) + "  }\n}\n";
}

// The line of the unknown statement of the op in src_of(kind_name, lines), 0 when there is none,
// and 999 when the source does not parse or a result with found == false carries a statement.
std::uint32_t unknown_line(std::string_view kind_name, OpKind kind, std::string_view lines) {
  const l::SyntaxTree t = parse(src_of(kind_name, lines));
  if (t.statements.empty()) return 999u;
  const m::UnknownStmt u = m::unknown_statement(t, 1, kind);
  if (!u.found) return u.stmt == 0u ? 0u : 999u;
  if (u.stmt >= t.statements.size()) return 999u;
  return t.statements[u.stmt].line;
}

const OpKind kAll[] = {OpKind::face_mill, OpKind::pocket,  OpKind::contour, OpKind::slot,   OpKind::hole,
                       OpKind::edge_break, OpKind::extrude, OpKind::revolve, OpKind::sweep,  OpKind::loft,
                       OpKind::shell,     OpKind::fillet,  OpKind::chamfer, OpKind::boolean, OpKind::mirror};

bool has_runner(OpKind k) {
  return k == OpKind::face_mill || k == OpKind::pocket || k == OpKind::hole || k == OpKind::extrude ||
         k == OpKind::contour || k == OpKind::revolve || k == OpKind::edge_break ||
         k == OpKind::slot || k == OpKind::chamfer;  // chamfer: its list is T-331's
}

}  // namespace

CAD_TEST(the_keywords_of_each_kind) {
  const std::vector<std::string_view> face_mill = {"setup", "depth", "was"};
  const std::vector<std::string_view> pocket = {"setup", "profile", "depth", "corner_radius", "was"};
  const std::vector<std::string_view> hole = {"setup", "type", "diameter", "depth", "pattern", "skip", "was"};
  const std::vector<std::string_view> every = {"setup", "depth", "profile", "corner_radius", "type",
                                               "diameter", "pattern", "skip", "was"};
  for (const std::string_view k : every) {
    const auto in = [&](const std::vector<std::string_view>& v) {
      for (const std::string_view x : v)
        if (x == k) return true;
      return false;
    };
    CAD_CHECK(m::op_takes(OpKind::face_mill, k) == in(face_mill));
    CAD_CHECK(m::op_takes(OpKind::pocket, k) == in(pocket));
    CAD_CHECK(m::op_takes(OpKind::hole, k) == in(hole));
  }
  // Exact and case-sensitive; nothing that only starts or ends like a keyword.
  for (const OpKind kind : {OpKind::face_mill, OpKind::pocket, OpKind::hole}) {
    for (const std::string_view k : {"", "Setup", "DEPTH", "setups", "dept", "depth ", " depth", "skip_", "op",
                                     "units", "param", "material", "access", "stock", "feed", "x", "profile2",
                                     "corner", "radius", "corner-radius", "typ", "patterns", "dia", "Was", "wa", "wast"}) {
      CAD_CHECK(!m::op_takes(kind, k));
    }
  }
}

CAD_TEST(kinds_with_no_runner_take_anything) {
  // An op kind that cannot be built yet is refused by the build as a whole; nothing is known about
  // its statements, so nothing is called unknown.
  for (const OpKind kind : kAll) {
    if (has_runner(kind)) continue;
    for (const std::string_view k : {"setup", "depth", "skip", "anything", "", "Profile", "x y"}) {
      CAD_CHECK(m::op_takes(kind, k));
    }
  }
  CAD_CHECK(unknown_line("sweep", OpKind::sweep, "    sketch s\n    distance 5\n    whatever\n") == 0u);
  CAD_CHECK(unknown_line("loft", OpKind::loft, "    bogus 1\n") == 0u);
}

CAD_TEST(the_bracket_has_none) {
  CAD_CHECK(unknown_line("face_mill", OpKind::face_mill, "    setup top\n    depth 1\n") == 0u);
  CAD_CHECK(unknown_line("pocket", OpKind::pocket,
                         "    setup top\n    profile rect(center: (50, 30), size: (40, 12))\n    depth 8\n"
                         "    corner_radius 3\n") == 0u);
  CAD_CHECK(unknown_line("hole", OpKind::hole,
                         "    setup top\n    type tapped \"M5x0.8\"\n    depth 10\n"
                         "    pattern grid(origin: (10, 10), pitch: (80, 40), count: (2, 2))\n") == 0u);
  CAD_CHECK(unknown_line("hole", OpKind::hole,
                         "    setup top\n    type drilled\n    diameter 5\n    depth 10\n"
                         "    pattern circular(center: (50, 30), radius: 20, count: 6)\n    skip [2]\n") == 0u);
  // The rename record `cad mv` writes (docs/algorithms/rename.md) belongs in every op.
  CAD_CHECK(unknown_line("face_mill", OpKind::face_mill, "    was \"old\"\n    setup top\n    depth 1\n") == 0u);
  CAD_CHECK(unknown_line("pocket", OpKind::pocket, "    was \"a\"\n    was \"b\"\n") == 0u);
  CAD_CHECK(unknown_line("hole", OpKind::hole, "    setup top\n    was \"m\"\n") == 0u);
  // An empty block has nothing unknown (what is missing is the runner's to say).
  CAD_CHECK(unknown_line("pocket", OpKind::pocket, "") == 0u);
  // A statement that is there twice, or in the wrong form, is known: the runner reports it.
  CAD_CHECK(unknown_line("face_mill", OpKind::face_mill, "    depth 1\n    depth 2\n    setup\n") == 0u);
}

CAD_TEST(the_first_unknown_statement) {
  // skip belongs to a hole, not to a pocket or a face_mill.
  CAD_CHECK(unknown_line("pocket", OpKind::pocket, "    setup top\n    skip [2]\n    depth 8\n") == 4u);
  CAD_CHECK(unknown_line("face_mill", OpKind::face_mill, "    setup top\n    depth 1\n    profile rect(1, 2)\n") == 5u);
  CAD_CHECK(unknown_line("hole", OpKind::hole, "    corner_radius 3\n    setup top\n") == 3u);
  CAD_CHECK(unknown_line("hole", OpKind::hole, "    setup top\n    profile circle(center: (1, 1), diameter: 2)\n") == 4u);
  // A typo, a wrong case, a statement with a value or a block.
  CAD_CHECK(unknown_line("pocket", OpKind::pocket, "    setup top\n    dpeth 8\n") == 4u);
  CAD_CHECK(unknown_line("pocket", OpKind::pocket, "    Setup top\n    depth 8\n") == 3u);
  CAD_CHECK(unknown_line("hole", OpKind::hole, "    setup top\n    depth 8\n    note = 3\n") == 5u);
  CAD_CHECK(unknown_line("hole", OpKind::hole, "    setup top\n    extra { depth 8 }\n    depth 8\n") == 4u);
  // The first in file order, whatever follows.
  CAD_CHECK(unknown_line("face_mill", OpKind::face_mill, "    aaa\n    setup top\n    zzz\n    bbb\n") == 3u);
  CAD_CHECK(unknown_line("face_mill", OpKind::face_mill, "    setup top\n    zzz\n    aaa\n    depth 1\n") == 4u);
  CAD_CHECK(unknown_line("face_mill", OpKind::face_mill, "    setup top; depth 1; zzz; aaa\n") == 3u);
  // The same block read as another kind.
  const char* lines = "    setup top\n    depth 8\n    corner_radius 3\n    pattern grid()\n";
  CAD_CHECK(unknown_line("pocket", OpKind::face_mill, lines) == 5u);
  CAD_CHECK(unknown_line("pocket", OpKind::pocket, lines) == 6u);
  CAD_CHECK(unknown_line("pocket", OpKind::hole, lines) == 5u);
}

CAD_TEST(nested_statements_are_not_looked_at) {
  // Only the op block's direct children: what a known statement's block holds is that statement's.
  const l::SyntaxTree t = parse("part p {\n  op face_mill \"a\" {\n    setup top { bogus 1 }\n    depth 1 { zzz }\n  }\n"
                                "  op pocket \"b\" {\n    bogus 2\n  }\n}\n");
  CAD_REQUIRE(!t.statements.empty());
  const l::Statement& part = t.statements[t.root];
  CAD_REQUIRE(part.body.size() == 2u);
  const m::UnknownStmt a = m::unknown_statement(t, part.body[0], OpKind::face_mill);
  CAD_CHECK(!a.found && a.stmt == 0u);
  // Each op is asked on its own: the second op's unknown statement is not the first op's.
  const m::UnknownStmt b = m::unknown_statement(t, part.body[1], OpKind::pocket);
  CAD_REQUIRE(b.found);
  CAD_CHECK(t.statements[b.stmt].keyword == "bogus" && t.statements[b.stmt].line == 7u);
  CAD_CHECK(b.stmt == t.statements[part.body[1]].body[0]);
}
