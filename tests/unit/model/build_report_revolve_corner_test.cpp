// build_report_revolve_corner_test.cpp — acceptance tests for T-293: revolve_error_name
// (cad/model/build_report.hpp) names the value 11, "no_corner" — a profile point that lies on the
// line through its two neighbours (D-023).
//
// - 11 is "no_corner"; the eleven older values keep their names; 12 and up are "unknown";
// - run_detail and build_message print it for a failed `revolve` op, and only for that kind.
#include "cad/model/build_report.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/build.hpp"
#include "cad/model/run_ops.hpp"

namespace l = cad::lang;
namespace m = cad::model;

namespace {

// Line 3: `op revolve "shaft" {`, line 4 its profile; line 6: `op contour "outline" {`;
// line 8: `op extrude "body" {`; line 10: `op sweep "s" {`.
const char* const kSrc =
    "part \"p\" {\n  units mm\n  op revolve \"shaft\" {\n    profile polygon((0, 0), (10, 0), (10, 8), (10, 20), (0, 20))\n  }\n"
    "  op contour \"outline\" {\n  }\n  op extrude \"body\" {\n  }\n  op sweep \"s\" {\n  }\n}\n";

struct Parsed {
  l::SyntaxTree tree;
  l::StmtId revolve = 0, profile = 0, contour = 0, extrude = 0, sweep = 0;
  bool ok = false;
};

Parsed parse() {
  Parsed p;
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(kSrc), p.tree, d)) return p;
  for (l::StmtId s = 0; s < p.tree.statements.size(); ++s) {
    const l::Statement& st = p.tree.statements[s];
    if (st.keyword == "profile") p.profile = s;
    if (st.keyword != "op") continue;
    if (st.line == 3u) p.revolve = s;
    if (st.line == 6u) p.contour = s;
    if (st.line == 8u) p.extrude = s;
    if (st.line == 10u) p.sweep = s;
  }
  p.ok = p.revolve != 0 && p.profile != 0 && p.contour != 0 && p.extrude != 0 && p.sweep != 0;
  return p;
}

m::RunResult op_failure(std::uint8_t e, l::StmtId stmt) {
  m::RunResult r;
  r.error = m::RunError::op;
  r.op_error = e;
  r.stmt = stmt;
  return r;
}

m::BuildResult failed_op(l::StmtId stmt, const m::RunResult& run) {
  m::BuildResult b;
  b.error = m::BuildError::op;
  b.op = 0;
  b.stmt = stmt;
  b.run = run;
  return b;
}

const char* const kNames[] = {"none",  "onto_body", "too_few",   "bad_point",  "off_axis", "no_length",
                              "taper", "not_stair", "backwards", "bad_radius", "solid",    "no_corner"};

}  // namespace

CAD_TEST(the_twelve_names) {
  for (std::uint8_t e = 0; e < 12; ++e) CAD_CHECK(m::detail::revolve_error_name(e) == kNames[e]);
  for (int e = 12; e < 256; ++e) CAD_CHECK(m::detail::revolve_error_name(static_cast<std::uint8_t>(e)) == "unknown");
}

CAD_TEST(the_detail_and_the_message) {
  const Parsed p = parse();
  CAD_REQUIRE(p.ok);
  CAD_CHECK(m::detail::run_detail(p.tree, p.revolve, op_failure(11, p.profile)) == "no_corner");
  CAD_CHECK(m::detail::run_detail(p.tree, p.revolve, op_failure(12, p.profile)) == "unknown");
  CAD_CHECK(m::build_message(p.tree, failed_op(p.revolve, op_failure(11, p.profile))) == "op \"shaft\": op: no_corner");
  CAD_CHECK(m::build_message(p.tree, failed_op(p.revolve, op_failure(10, p.revolve))) == "op \"shaft\": op: solid");
  // 11 under another kind is that kind's own business.
  CAD_CHECK(m::detail::run_detail(p.tree, p.contour, op_failure(11, p.contour)) == "unknown");
  CAD_CHECK(m::detail::run_detail(p.tree, p.sweep, op_failure(11, p.sweep)).empty());
  CAD_CHECK(m::detail::run_detail(p.tree, p.extrude, op_failure(11, p.extrude)) != "no_corner");
}
