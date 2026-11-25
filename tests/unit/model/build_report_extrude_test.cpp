// build_report_extrude_test.cpp — acceptance tests for T-246: the error text of a failed extrude op
// and of a part with nothing to start from (cad/ops/error_names.hpp, cad/model/build_report.hpp).
//
// - error_name(ExtrudeError): every enumerator by its spelling, "unknown" past the last;
// - run_detail and build_message: an op failure of an `extrude` op names the ExtrudeError; the other
//   kinds still name their own enum for the same integer; the other run errors of an extrude op are
//   as for any op;
// - no_process: the message names both ways to start a part.
#include "cad/model/build_report.hpp"
#include "cad/ops/error_names.hpp"
#include "cad_test.hpp"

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
#include "cad/ops/extrude.hpp"
#include "cad/ops/face_mill.hpp"
#include "cad/ops/pocket.hpp"

namespace l = cad::lang;
namespace m = cad::model;
namespace o = cad::ops;

namespace {

// Line 3: `op extrude "body" {`, line 4 its height; line 6: `op pocket "slot" {`; line 8:
// `op sweep "r" {`.
const char* const kSrc =
    "part \"p\" {\n  units mm\n  op extrude \"body\" {\n    height 20\n  }\n"
    "  op pocket \"slot\" {\n  }\n  op sweep \"r\" {\n  }\n}\n";

struct Parsed {
  l::SyntaxTree tree;
  l::StmtId extrude = 0, height = 0, pocket = 0, revolve = 0;
  bool ok = false;
};

Parsed parse() {
  Parsed p;
  std::vector<l::Diagnostic> d;
  if (!l::parse_file(l::tokenize(kSrc), p.tree, d)) return p;
  for (l::StmtId s = 0; s < p.tree.statements.size(); ++s) {
    const l::Statement& st = p.tree.statements[s];
    if (st.keyword == "height") p.height = s;
    if (st.keyword != "op") continue;
    if (st.line == 3u) p.extrude = s;
    if (st.line == 6u) p.pocket = s;
    if (st.line == 8u) p.revolve = s;
  }
  p.ok = p.extrude != 0 && p.height != 0 && p.pocket != 0 && p.revolve != 0;
  return p;
}

m::RunResult op_failure(o::ExtrudeError e, l::StmtId stmt) {
  m::RunResult r;
  r.error = m::RunError::op;
  r.op_error = static_cast<std::uint8_t>(e);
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

CAD_TEST(extrude_error_names) {
  using E = o::ExtrudeError;
  CAD_CHECK(o::error_name(E::none) == "none" && o::error_name(E::bad_tolerance) == "bad_tolerance");
  CAD_CHECK(o::error_name(E::bad_axis) == "bad_axis" && o::error_name(E::bad_offset) == "bad_offset");
  CAD_CHECK(o::error_name(E::bad_height) == "bad_height" && o::error_name(E::ring) == "ring");
  CAD_CHECK(o::error_name(E::prism) == "prism" && o::error_name(E::onto_body) == "onto_body");
  CAD_CHECK(static_cast<int>(E::onto_body) == 7);
  CAD_CHECK(o::error_name(static_cast<E>(8)) == "unknown" && o::error_name(static_cast<E>(255)) == "unknown");
  // The other enums are as they were.
  CAD_CHECK(o::error_name(o::PocketError::no_cut) == "no_cut" && o::error_name(o::FaceMillError::too_deep) == "too_deep");
}

CAD_TEST(an_extrude_op_failure) {
  const Parsed p = parse();
  CAD_REQUIRE(p.ok);
  using E = o::ExtrudeError;
  const struct {
    E e;
    const char* name;
  } all[] = {{E::bad_tolerance, "bad_tolerance"}, {E::bad_axis, "bad_axis"}, {E::bad_offset, "bad_offset"},
             {E::bad_height, "bad_height"},       {E::ring, "ring"},         {E::prism, "prism"},
             {E::onto_body, "onto_body"}};
  for (const auto& c : all) {
    const m::RunResult r = op_failure(c.e, p.extrude);
    CAD_CHECK(m::detail::run_detail(p.tree, p.extrude, r) == c.name);
    CAD_CHECK(m::build_message(p.tree, failed_op(0, p.extrude, r)) == std::string("op \"body\": op: ") + c.name);
  }
  CAD_CHECK(m::build_error_line(p.tree, failed_op(0, p.extrude, op_failure(E::onto_body, p.extrude)), "p.part") ==
            "p.part:3:3: error: op \"body\": op: onto_body\n");
  // A value past the enum.
  m::RunResult bad = op_failure(E::none, p.extrude);
  bad.op_error = 200;
  CAD_CHECK(m::detail::run_detail(p.tree, p.extrude, bad) == "unknown");
  // The same integer under another kind is that kind's enumerator; a kind with no enum gives nothing.
  const m::RunResult seven = op_failure(E::onto_body, p.pocket);
  CAD_CHECK(m::detail::run_detail(p.tree, p.pocket, seven) == o::error_name(static_cast<o::PocketError>(7)));
  CAD_CHECK(m::detail::run_detail(p.tree, p.pocket, seven) != "onto_body");
  CAD_CHECK(m::detail::run_detail(p.tree, p.revolve, seven).empty());
  CAD_CHECK(m::build_message(p.tree, failed_op(2, p.revolve, seven)) == "op \"r\": op");
}

CAD_TEST(other_failures_of_an_extrude_op) {
  const Parsed p = parse();
  CAD_REQUIRE(p.ok);
  {
    m::RunResult r;
    r.error = m::RunError::argument;
    r.arg = m::ArgError::not_positive;
    r.stmt = p.height;
    CAD_CHECK(m::detail::run_detail(p.tree, p.extrude, r) == "not_positive");
    CAD_CHECK(m::build_error_line(p.tree, failed_op(0, p.extrude, r), "p.part") ==
              "p.part:4:5: error: op \"body\": argument: not_positive\n");
  }
  {
    m::RunResult r;
    r.error = m::RunError::profile;
    r.profile = m::ProfileError::missing;
    r.stmt = p.extrude;
    CAD_CHECK(m::build_message(p.tree, failed_op(0, p.extrude, r)) == "op \"body\": profile: missing");
  }
  {
    m::RunResult r;
    r.error = m::RunError::count;
    r.stmt = p.extrude;
    CAD_CHECK(m::detail::run_detail(p.tree, p.extrude, r).empty());
    CAD_CHECK(m::build_message(p.tree, failed_op(0, p.extrude, r)) == "op \"body\": count");
  }
}

CAD_TEST(nothing_to_start_from) {
  const Parsed p = parse();
  CAD_REQUIRE(p.ok);
  m::BuildResult b;
  b.error = m::BuildError::no_process;
  b.stmt = p.tree.root;
  CAD_CHECK(m::build_message(p.tree, b) ==
            "no process: the part needs `process mill_3axis { stock block(x, y, z) }`, or an `op extrude` or `op revolve` as its first op");
  CAD_CHECK(m::build_error_line(p.tree, b, "x.part") ==
            "x.part:1:1: error: no process: the part needs `process mill_3axis { stock block(x, y, z) }`, or an "
            "`op extrude` or `op revolve` as its first op\n");
}
