// find_op_sketch_test.cpp — acceptance tests for T-405: find_op_sketch finds the `op sketch "<name>"`
// written above an op in the block that holds it (cad/model/profile_sketch.hpp; D-057 point 1, D-050).
//
// - found: the sketch above the op, the first of two with one name, past other ops and statements;
// - not found: a sketch below the op, a sketch of another name, a sketch in another block, an op of
//   another kind with the name, an `op sketch` whose name is not a string or that has a third argument, a statement of another keyword, a statement in no block.
// walk_sketch's own reports (unknown_sketch at the name) are pinned by model_profile_sketch.
#include "cad/model/profile_sketch.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/profile.hpp"

namespace l = cad::lang;
namespace m = cad::model;

namespace {

struct Tree {
  l::SyntaxTree t;
  bool ok = false;
};

Tree parse(const std::string& src) {
  Tree r;
  std::vector<l::Diagnostic> d;
  r.ok = l::parse_file(l::tokenize(src), r.t, d);
  return r;
}

// The id of the n-th (from 0) statement whose keyword is kw and whose second argument is the string
// text, anywhere in the tree.
l::StmtId find(const l::SyntaxTree& t, std::string_view kw, std::string_view text, std::size_t n = 0) {
  for (std::size_t i = 0; i < t.statements.size(); ++i) {
    const l::Statement& s = t.statements[i];
    if (s.keyword != kw || s.args.size() < 2) continue;
    const l::Expr& e = t.exprs[s.args[1]];
    if (e.kind == l::ExprKind::String && e.text == text) {
      if (n == 0) return static_cast<l::StmtId>(i);
      --n;
    }
  }
  return 0;
}

bool found_at(const m::SketchFind& f, l::StmtId want) { return f.found && f.stmt == want && want != 0; }
bool not_found(const m::SketchFind& f) { return !f.found && f.stmt == 0; }

const char* const kSrc =
    "part \"p\" {\n"
    "  units mm\n"
    "  op sketch \"s\" {\n    point a(0, 0)\n  }\n"
    "  op sketch s2 {\n    point a(0, 0)\n  }\n"
    "  op sketch \"s3\" extra {\n    point a(0, 0)\n  }\n"
    "  feature sketch \"s4\"\n"
    "  op pocket \"t\" {\n    depth 1\n  }\n"
    "  op sketch \"s\" {\n    point b(1, 1)\n  }\n"
    "  op hole \"h\" {\n    depth 1\n  }\n"
    "  op sketch \"late\" {\n    point a(0, 0)\n  }\n"
    "  group \"q\" {\n"
    "    op sketch \"other\" {\n      point a(0, 0)\n    }\n"
    "    op hole \"h2\" {\n      depth 1\n    }\n"
    "  }\n"
    "}\n";

}  // namespace

CAD_TEST(found) {
  const Tree tr = parse(kSrc);
  CAD_REQUIRE(tr.ok);
  const l::StmtId h = find(tr.t, "op", "h");
  CAD_REQUIRE(h != 0);
  // The first of the two sketches named s, past the unnamed one and the pocket.
  CAD_CHECK(found_at(m::find_op_sketch(tr.t, h, "s"), find(tr.t, "op", "s", 0)));
  // An op between two sketches of one name sees only the first.
  CAD_CHECK(found_at(m::find_op_sketch(tr.t, find(tr.t, "op", "t"), "s"), find(tr.t, "op", "s", 0)));
  // In the inner block, its own sketch.
  CAD_CHECK(found_at(m::find_op_sketch(tr.t, find(tr.t, "op", "h2"), "other"), find(tr.t, "op", "other")));
}

CAD_TEST(not_found) {
  const Tree tr = parse(kSrc);
  CAD_REQUIRE(tr.ok);
  const l::StmtId h = find(tr.t, "op", "h");
  CAD_CHECK(not_found(m::find_op_sketch(tr.t, h, "late")));    // written below the op
  CAD_CHECK(not_found(m::find_op_sketch(tr.t, h, "nope")));    // no such name
  CAD_CHECK(not_found(m::find_op_sketch(tr.t, h, "other")));   // another block's sketch
  CAD_CHECK(not_found(m::find_op_sketch(tr.t, h, "t")));       // an op of another kind
  CAD_CHECK(not_found(m::find_op_sketch(tr.t, h, "s2")));      // its name is not a string
  CAD_CHECK(not_found(m::find_op_sketch(tr.t, h, "s3")));      // three arguments, not two
  CAD_CHECK(not_found(m::find_op_sketch(tr.t, h, "s4")));      // not an op statement
  CAD_CHECK(not_found(m::find_op_sketch(tr.t, find(tr.t, "op", "h2"), "s")));  // the outer block's: only the block holding the op is searched
  // The sketch itself, asked for its own name: nothing above it.
  CAD_CHECK(not_found(m::find_op_sketch(tr.t, find(tr.t, "op", "s", 0), "s")));
  // A statement no block holds: the root (it holds the parts; nothing holds it).
  CAD_CHECK(not_found(m::find_op_sketch(tr.t, tr.t.root, "s")));
}
