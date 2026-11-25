// build_report_revolve_test.cpp — acceptance tests for T-285: the error text of a failed revolve op
// (cad/model/build_report.hpp; D-021).
//
// - revolve_error_name: the eleven values by name, anything else "unknown";
// - run_detail and build_message: an op failure of a `revolve` op names its error; the other kinds
//   still name their own enum for the same integer, and a kind with no table names nothing;
// - the other run errors of a revolve op are as for any op.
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

// Line 3: `op revolve "shaft" {`, line 4 its axis, line 5 its profile; line 7:
// `op contour "outline" {`; line 9: `op extrude "body" {`; line 11: `op sweep "s" {`.
const char* const kSrc =
    "part \"p\" {\n  units mm\n  op revolve \"shaft\" {\n    axis Q\n    profile polygon((0, 0), (10, 0), (8, 20), (0, 20))\n  }\n"
    "  op contour \"outline\" {\n  }\n  op extrude \"body\" {\n  }\n  op sweep \"s\" {\n  }\n}\n";

struct Parsed {
  l::SyntaxTree tree;
  l::StmtId revolve = 0, axis = 0, profile = 0, contour = 0, extrude = 0, sweep = 0;
  bool ok = false;
};

Parsed parse() {
  Parsed p;
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(kSrc), p.tree, d)) return p;
  for (l::StmtId s = 0; s < p.tree.statements.size(); ++s) {
    const l::Statement& st = p.tree.statements[s];
    if (st.keyword == "axis") p.axis = s;
    if (st.keyword == "profile") p.profile = s;
    if (st.keyword != "op") continue;
    if (st.line == 3u) p.revolve = s;
    if (st.line == 7u) p.contour = s;
    if (st.line == 9u) p.extrude = s;
    if (st.line == 11u) p.sweep = s;
  }
  p.ok = p.revolve != 0 && p.axis != 0 && p.profile != 0 && p.contour != 0 && p.extrude != 0 && p.sweep != 0;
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

const char* const kNames[] = {"none",  "onto_body", "too_few",   "bad_point",  "off_axis", "no_length",
                              "taper", "not_stair", "backwards", "bad_radius", "solid"};

}  // namespace

CAD_TEST(revolve_error_names) {
  for (std::uint8_t e = 0; e < 11; ++e) CAD_CHECK(m::detail::revolve_error_name(e) == kNames[e]);
  CAD_CHECK(m::detail::revolve_error_name(11) == "unknown" && m::detail::revolve_error_name(255) == "unknown");
}

CAD_TEST(the_detail_of_a_failed_revolve) {
  const Parsed p = parse();
  CAD_REQUIRE(p.ok);
  for (std::uint8_t e = 0; e < 11; ++e) CAD_CHECK(m::detail::run_detail(p.tree, p.revolve, op_failure(e, p.profile)) == kNames[e]);
  CAD_CHECK(m::detail::run_detail(p.tree, p.revolve, op_failure(40, p.revolve)) == "unknown");
  // The same integer under another kind is that kind's own; a kind with no table has none.
  CAD_CHECK(m::detail::run_detail(p.tree, p.contour, op_failure(1, p.contour)) == "not_block");
  CAD_CHECK(m::detail::run_detail(p.tree, p.contour, op_failure(3, p.contour)) == "outside");
  CAD_CHECK(m::detail::run_detail(p.tree, p.extrude, op_failure(1, p.extrude)) == "bad_tolerance");
  CAD_CHECK(m::detail::run_detail(p.tree, p.extrude, op_failure(6, p.extrude)) == "prism");
  CAD_CHECK(m::detail::run_detail(p.tree, p.sweep, op_failure(6, p.sweep)).empty());
}

CAD_TEST(the_message) {
  const Parsed p = parse();
  CAD_REQUIRE(p.ok);
  // The op named is the one the build stopped at (r.stmt), whatever statement the run blames.
  CAD_CHECK(m::build_message(p.tree, failed_op(0, p.revolve, op_failure(6, p.profile))) == "op \"shaft\": op: taper");
  CAD_CHECK(m::build_message(p.tree, failed_op(0, p.revolve, op_failure(1, p.revolve))) == "op \"shaft\": op: onto_body");
  CAD_CHECK(m::build_message(p.tree, failed_op(0, p.revolve, op_failure(8, p.profile))) == "op \"shaft\": op: backwards");
  {
    m::RunResult r;
    r.error = m::RunError::argument;
    r.arg = m::ArgError::bad_form;
    r.stmt = p.axis;
    CAD_CHECK(m::build_message(p.tree, failed_op(0, p.revolve, r)) == "op \"shaft\": argument: bad_form");
  }
  {
    m::RunResult r;
    r.error = m::RunError::profile;
    r.profile = m::ProfileError::unknown_shape;
    r.stmt = p.profile;
    CAD_CHECK(m::build_message(p.tree, failed_op(0, p.revolve, r)) == "op \"shaft\": profile: unknown_shape");
  }
}
