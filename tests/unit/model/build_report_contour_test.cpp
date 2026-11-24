// build_report_contour_test.cpp — acceptance tests for T-277: the error text of a failed contour op
// (cad/model/build_report.hpp; D-019).
//
// - contour_error_name: 0 none, 1 not_block, 2 solid, 3 outside, anything else "unknown";
// - run_detail and build_message: an op failure of a `contour` op names its error; the other kinds
//   still name their own enum for the same integer, and a kind with no table names nothing;
// - the other run errors of a contour op are as for any op.
#include "cad/model/build_report.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/build.hpp"
#include "cad/model/op_args.hpp"
#include "cad/model/profile.hpp"
#include "cad/model/run_ops.hpp"

namespace l = cad::lang;
namespace m = cad::model;

namespace {

// Line 3: `op contour "outline" {`, line 4 its setup, line 5 its corner_radius; line 7:
// `op extrude "body" {`; line 9: `op pocket "slot" {`; line 11: `op revolve "r" {`.
const char* const kSrc =
    "part \"p\" {\n  units mm\n  op contour \"outline\" {\n    setup top\n    corner_radius 0\n  }\n"
    "  op extrude \"body\" {\n  }\n  op pocket \"slot\" {\n  }\n  op revolve \"r\" {\n  }\n}\n";

struct Parsed {
  l::SyntaxTree tree;
  l::StmtId contour = 0, setup = 0, radius = 0, extrude = 0, pocket = 0, revolve = 0;
  bool ok = false;
};

Parsed parse() {
  Parsed p;
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(kSrc), p.tree, d)) return p;
  for (l::StmtId s = 0; s < p.tree.statements.size(); ++s) {
    const l::Statement& st = p.tree.statements[s];
    if (st.keyword == "setup") p.setup = s;
    if (st.keyword == "corner_radius") p.radius = s;
    if (st.keyword != "op") continue;
    if (st.line == 3u) p.contour = s;
    if (st.line == 7u) p.extrude = s;
    if (st.line == 9u) p.pocket = s;
    if (st.line == 11u) p.revolve = s;
  }
  p.ok = p.contour != 0 && p.setup != 0 && p.radius != 0 && p.extrude != 0 && p.pocket != 0 && p.revolve != 0;
  return p;
}

m::RunResult op_failure(std::uint8_t e, l::StmtId stmt) {
  m::RunResult r;
  r.error = m::RunError::op;
  r.op_error = e;
  r.stmt = stmt;
  return r;
}

m::BuildResult failed_op(std::size_t index, l::StmtId stmt, const m::RunResult& run) {
  m::BuildResult b;
  b.error = m::BuildError::op;
  b.op = index;
  b.stmt = stmt;
  b.run = run;
  return b;
}

}  // namespace

CAD_TEST(contour_error_names) {
  CAD_CHECK(m::detail::contour_error_name(0) == "none" && m::detail::contour_error_name(1) == "not_block");
  CAD_CHECK(m::detail::contour_error_name(2) == "solid" && m::detail::contour_error_name(3) == "outside");
  CAD_CHECK(m::detail::contour_error_name(4) == "unknown" && m::detail::contour_error_name(255) == "unknown");
}

CAD_TEST(the_detail_of_a_failed_contour) {
  const Parsed p = parse();
  CAD_REQUIRE(p.ok);
  CAD_CHECK(m::detail::run_detail(p.tree, p.contour, op_failure(1, p.contour)) == "not_block");
  CAD_CHECK(m::detail::run_detail(p.tree, p.contour, op_failure(2, p.contour)) == "solid");
  CAD_CHECK(m::detail::run_detail(p.tree, p.contour, op_failure(3, p.contour)) == "outside");
  CAD_CHECK(m::detail::run_detail(p.tree, p.contour, op_failure(0, p.contour)) == "none");
  CAD_CHECK(m::detail::run_detail(p.tree, p.contour, op_failure(9, p.contour)) == "unknown");
  // The same integer under another kind is that kind's enumerator; a kind with no table has none.
  CAD_CHECK(m::detail::run_detail(p.tree, p.extrude, op_failure(1, p.extrude)) == "bad_tolerance");
  CAD_CHECK(m::detail::run_detail(p.tree, p.extrude, op_failure(3, p.extrude)) == "bad_offset");
  const std::string pocket = m::detail::run_detail(p.tree, p.pocket, op_failure(1, p.pocket));
  CAD_CHECK(!pocket.empty() && pocket != "not_block");
  CAD_CHECK(m::detail::run_detail(p.tree, p.revolve, op_failure(1, p.revolve)).empty());
}

CAD_TEST(the_message) {
  const Parsed p = parse();
  CAD_REQUIRE(p.ok);
  CAD_CHECK(m::build_message(p.tree, failed_op(0, p.contour, op_failure(1, p.contour))) ==
            "op \"outline\": op: not_block");
  CAD_CHECK(m::build_message(p.tree, failed_op(0, p.contour, op_failure(2, p.contour))) == "op \"outline\": op: solid");
  CAD_CHECK(m::build_message(p.tree, failed_op(0, p.contour, op_failure(3, p.contour))) ==
            "op \"outline\": op: outside");
  // The other run errors of a contour op read as for any op.
  {
    m::RunResult r;
    r.error = m::RunError::setup;
    r.arg = m::ArgError::unknown_setup;
    r.stmt = p.setup;
    CAD_CHECK(m::build_message(p.tree, failed_op(0, p.contour, r)) == "op \"outline\": setup: unknown_setup");
  }
  {
    m::RunResult r;
    r.error = m::RunError::argument;
    r.arg = m::ArgError::not_positive;
    r.stmt = p.radius;
    CAD_CHECK(m::build_message(p.tree, failed_op(0, p.contour, r)) == "op \"outline\": argument: not_positive");
  }
  {
    m::RunResult r;
    r.error = m::RunError::profile;
    r.profile = m::ProfileError::missing;
    r.stmt = p.contour;
    CAD_CHECK(m::build_message(p.tree, failed_op(0, p.contour, r)) == "op \"outline\": profile: missing");
  }
  {
    m::RunResult r;
    r.error = m::RunError::count;
    r.stmt = p.contour;
    CAD_CHECK(m::build_message(p.tree, failed_op(0, p.contour, r)) == "op \"outline\": count");
  }
}
