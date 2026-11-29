// pattern_skip_test.cpp — acceptance tests for T-224: read_skip in cad/model/pattern_skip.hpp
// (SPEC §3.4.2: `skip [2]` leaves an instance out without renumbering the others), and the
// PatternError enumerators not_index, repeated and all_skipped with their names.
//
// - no skip statement: nothing skipped, no error; a list of one or several, in the order written;
//   elements are expressions and may use parameters; the range need not start at 1;
// - statement errors: a second skip, forms that are not exactly `skip <List>`;
// - element errors, each at its element: evaluation, not a whole plain number in the range,
//   an instance named twice; the first bad element in the order written is the one reported;
// - a list that names every instance;
// - a failure leaves the list empty;
// - the names of all the PatternError enumerators.
#include "cad/model/pattern_skip.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/ast.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/error_names.hpp"
#include "cad/model/eval.hpp"
#include "cad/model/params.hpp"
#include "cad/model/pattern.hpp"

namespace l = cad::lang;
namespace m = cad::model;
using m::EvalError;
using m::PatternError;
using Skips = std::vector<std::uint32_t>;

namespace {

l::SyntaxTree parse(std::string_view src) {
  l::SyntaxTree t;
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(src), t, d)) t.statements.clear();
  return t;
}

m::SkipResult run(const l::SyntaxTree& t, l::StmtId op, std::uint32_t first, std::uint32_t last) {
  const m::ParamsResult p = m::collect_params(t, t.root);
  return m::read_skip(t, op, std::span<const m::Param>(p.params.data(), p.params.size()), first, last);
}

// `part p {\n  param n = 3\n  param w = 2mm\n  op hole "h[1..6]" {\n    skip <rest>\n  }\n}\n`: the op
// is statement 3, the skip statement 4 on line 5, its first argument at column 10.
std::string src_of(std::string_view rest) {
  return "part p {\n  param n = 3\n  param w = 2mm\n  op hole \"h[1..6]\" {\n    skip " + std::string(rest) +
         "\n  }\n}\n";
}

// read_skip on src_of(rest) with the range first..last gives exactly `want`, in order, with no error.
bool skips(std::string_view rest, const Skips& want, std::uint32_t first = 1, std::uint32_t last = 6) {
  const l::SyntaxTree t = parse(src_of(rest));
  if (t.statements.empty()) return false;
  const m::SkipResult r = run(t, 3, first, last);
  return r.error == PatternError::none && r.skip == want && r.stmt == 4u && r.expr == 0u &&
         r.eval.error == EvalError::none;
}

// read_skip fails with e at statement stmt; col == 0: expr is 0; otherwise expr is the node at
// line 5, column col. The list is empty.
bool fails(std::string_view src, l::StmtId op, PatternError e, l::StmtId stmt, std::uint32_t col = 0,
           EvalError ee = EvalError::none, std::uint32_t first = 1, std::uint32_t last = 6) {
  const l::SyntaxTree t = parse(src);
  if (t.statements.empty()) return false;
  const m::SkipResult r = run(t, op, first, last);
  if (r.error != e || r.stmt != stmt || r.eval.error != ee || !r.skip.empty()) return false;
  if (col == 0) return r.expr == 0u;
  return r.expr != 0u && r.expr < t.exprs.size() && t.exprs[r.expr].line == 5u && t.exprs[r.expr].column == col;
}

// True when error_name(E(i)) == want[i] for every i, and a value far past the end is "unknown". (The
// value right after all_skipped is not pinned: D-057's along_curve values follow it, T-406.)
bool spelled(const std::vector<std::string_view>& want) {
  for (std::size_t i = 0; i < want.size(); ++i)
    if (m::error_name(static_cast<PatternError>(i)) != want[i]) return false;
  return m::error_name(static_cast<PatternError>(255)) == "unknown";
}

}  // namespace

CAD_TEST(no_skip_statement) {
  // Nothing skipped is not an error: stmt and expr stay 0.
  const l::SyntaxTree t = parse("part p {\n  op hole \"h[1..6]\" {\n    depth 8\n  }\n}\n");
  CAD_REQUIRE(!t.statements.empty());
  const m::SkipResult r = run(t, 1, 1, 6);
  CAD_CHECK(r.error == PatternError::none && r.skip.empty() && r.stmt == 0u && r.expr == 0u);
  // A skip inside a nested block is not the op's.
  const l::SyntaxTree u = parse("part p {\n  op hole \"h[1..6]\" {\n    x { skip [2] }\n  }\n}\n");
  CAD_REQUIRE(!u.statements.empty());
  const m::SkipResult s = run(u, 1, 1, 6);
  CAD_CHECK(s.error == PatternError::none && s.skip.empty() && s.stmt == 0u);
}

CAD_TEST(lists) {
  CAD_CHECK(skips("[2]", Skips{2}));
  CAD_CHECK(skips("[2, 5]", Skips{2, 5}));
  // In the order written, not sorted.
  CAD_CHECK(skips("[5, 2, 6, 1]", Skips{5, 2, 6, 1}));
  // The ends of the range, and all but one.
  CAD_CHECK(skips("[1]", Skips{1}));
  CAD_CHECK(skips("[6]", Skips{6}));
  CAD_CHECK(skips("[1, 2, 3, 4, 5]", Skips{1, 2, 3, 4, 5}));
  // Elements are expressions: parameters, arithmetic, a number written with a fraction of zero.
  CAD_CHECK(skips("[n, n + 1, 2 * n, 2.0]", Skips{3, 4, 6, 2}));
  CAD_CHECK(skips("[w / w, (n)]", Skips{1, 3}));
  // The range is the op name's: with h[3..8], 3 to 8 are the instances.
  CAD_CHECK(skips("[3, 8]", Skips{3, 8}, 3, 8));
  CAD_CHECK(skips("[7]", Skips{7}, 7, 8));
  // The statement is found among the others.
  const l::SyntaxTree t = parse("part p {\n  op hole \"h[1..4]\" {\n    depth 8\n    skip [4]\n    setup top\n  }\n}\n");
  CAD_REQUIRE(!t.statements.empty());
  const m::SkipResult r = run(t, 1, 1, 4);
  CAD_CHECK(r.error == PatternError::none && r.skip == Skips{4} && r.stmt == 3u);
}

CAD_TEST(statement_errors) {
  // A second skip statement: one way to write a list.
  CAD_CHECK(fails("part p { op hole \"h[1..6]\" { skip [1]; depth 1; skip [2] } }", 1, PatternError::duplicate, 4));
  CAD_CHECK(fails("part p { op hole \"h[1..6]\" { skip; skip } }", 1, PatternError::duplicate, 3));
  // Not exactly `skip <List>`.
  for (const char* rest : {"", "2", "(2, 3)", "[2] [3]", "[2] 3", "= [2]", "[2] { }", "[2] = 1", "skip([2])", "n",
                           "\"[2]\"", "m[2]", "-[2]"}) {
    CAD_CHECK(fails(src_of(rest), 3, PatternError::bad_form, 4));
  }
}

CAD_TEST(element_errors) {
  // Evaluation: an unknown name, a list inside the list, a dimension mismatch.
  CAD_CHECK(fails(src_of("[2, nope]"), 3, PatternError::eval, 4, 14, EvalError::unknown_name));
  CAD_CHECK(fails(src_of("[[2]]"), 3, PatternError::eval, 4, 11, EvalError::unsupported));
  CAD_CHECK(fails(src_of("[1, n + w]"), 3, PatternError::eval, 4, 14, EvalError::dim_mismatch));
  // Not a whole plain number in the range.
  CAD_CHECK(fails(src_of("[0]"), 3, PatternError::not_index, 4, 11));
  CAD_CHECK(fails(src_of("[7]"), 3, PatternError::not_index, 4, 11));
  CAD_CHECK(fails(src_of("[2.5]"), 3, PatternError::not_index, 4, 11));
  CAD_CHECK(fails(src_of("[-2]"), 3, PatternError::not_index, 4, 11));
  CAD_CHECK(fails(src_of("[2mm]"), 3, PatternError::not_index, 4, 11));
  CAD_CHECK(fails(src_of("[w]"), 3, PatternError::not_index, 4, 11));
  CAD_CHECK(fails(src_of("[2deg]"), 3, PatternError::not_index, 4, 11));
  CAD_CHECK(fails(src_of("[1, 2, 1e30]"), 3, PatternError::not_index, 4, 17));
  CAD_CHECK(fails(src_of("[5000000000]"), 3, PatternError::not_index, 4, 11));
  // The range is the op name's, not 1..n: with h[3..8], 2 and 9 are not instances.
  CAD_CHECK(fails(src_of("[2]"), 3, PatternError::not_index, 4, 11, EvalError::none, 3, 8));
  CAD_CHECK(fails(src_of("[8, 9]"), 3, PatternError::not_index, 4, 14, EvalError::none, 3, 8));
  // An instance named twice, at the second.
  CAD_CHECK(fails(src_of("[2, 2]"), 3, PatternError::repeated, 4, 14));
  CAD_CHECK(fails(src_of("[1, 3, 5, n]"), 3, PatternError::repeated, 4, 20));
  CAD_CHECK(fails(src_of("[4, 1 + 3]"), 3, PatternError::repeated, 4, 14));
  // The first bad element in the order written is the one reported.
  CAD_CHECK(fails(src_of("[9, nope]"), 3, PatternError::not_index, 4, 11));
  CAD_CHECK(fails(src_of("[nope, 9]"), 3, PatternError::eval, 4, 11, EvalError::unknown_name));
  CAD_CHECK(fails(src_of("[2, 2, 9]"), 3, PatternError::repeated, 4, 14));
  CAD_CHECK(fails(src_of("[2, 9, 2]"), 3, PatternError::not_index, 4, 14));
}

CAD_TEST(every_instance_skipped) {
  // An op that would make nothing is refused, at the list.
  CAD_CHECK(fails(src_of("[1, 2, 3, 4, 5, 6]"), 3, PatternError::all_skipped, 4, 10));
  CAD_CHECK(fails(src_of("[6, 5, 4, 3, 2, 1]"), 3, PatternError::all_skipped, 4, 10));
  CAD_CHECK(fails(src_of("[4]"), 3, PatternError::all_skipped, 4, 10, EvalError::none, 4, 4));
  CAD_CHECK(fails(src_of("[1]"), 3, PatternError::all_skipped, 4, 10, EvalError::none, 1, 1));
  CAD_CHECK(fails(src_of("[3, 4]"), 3, PatternError::all_skipped, 4, 10, EvalError::none, 3, 4));
  // An element error comes first.
  CAD_CHECK(fails(src_of("[1, 2, 3, 4, 5, 6, 6]"), 3, PatternError::repeated, 4, 29));
  // The widest range: no overflow in the count.
  CAD_CHECK(skips("[1, 4294967295]", Skips{1, 4294967295u}, 1, 4294967295u));
  CAD_CHECK(skips("[4294967295]", Skips{4294967295u}, 4294967294u, 4294967295u));
}

CAD_TEST(names) {
  CAD_CHECK(spelled({"none", "missing", "duplicate", "bad_form", "unknown_pattern", "bad_args", "not_pair", "eval",
                     "not_length", "not_finite", "not_positive", "not_count", "too_many", "not_angle", "not_index",
                     "repeated", "all_skipped"}));
  CAD_CHECK(static_cast<int>(PatternError::not_angle) == 13 && static_cast<int>(PatternError::not_index) == 14 &&
            static_cast<int>(PatternError::repeated) == 15 && static_cast<int>(PatternError::all_skipped) == 16);
}
