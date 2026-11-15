// explain_args_test.cpp — acceptance tests for T-184: parse_explain_args in cad/cli/explain_cmd.hpp,
// the arguments of `cad explain [--] FILE NAME`.
//
// - a file and a name, also after "--" (where either may start with '-'); error untouched on success;
// - errors: any option before "--" (including "-" alone), checked in argument order; fewer or more
//   than two operands.
#include "cad/cli/explain_cmd.hpp"
#include "cad_test.hpp"

#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace c = cad::cli;
using Args = std::vector<std::string_view>;

namespace {

std::string error_of(const Args& args) {
  std::string error = "unset";
  const std::optional<c::ExplainOptions> o = c::parse_explain_args(args, error);
  return o ? "ok:" + o->file + "|" + o->name : error;
}

}  // namespace

CAD_TEST(accepted) {
  std::string error = "untouched";
  std::optional<c::ExplainOptions> o = c::parse_explain_args(Args{"bracket.part", "cable_slot.floor"}, error);
  CAD_CHECK(o.has_value() && o->file == "bracket.part" && o->name == "cable_slot.floor");
  o = c::parse_explain_args(Args{"--", "-odd.part", "-x"}, error);
  CAD_CHECK(o.has_value() && o->file == "-odd.part" && o->name == "-x");
  o = c::parse_explain_args(Args{"a.part", "--", "mount[1].bore"}, error);
  CAD_CHECK(o.has_value() && o->file == "a.part" && o->name == "mount[1].bore");
  CAD_CHECK(error == "untouched");
}

CAD_TEST(refused) {
  CAD_CHECK(error_of(Args{}) == "expected a file and a name");
  CAD_CHECK(error_of(Args{"a.part"}) == "expected a file and a name");
  CAD_CHECK(error_of(Args{"a", "b", "c"}) == "expected a file and a name");
  CAD_CHECK(error_of(Args{"--", "a"}) == "expected a file and a name");
  CAD_CHECK(error_of(Args{"--all", "a", "b"}) == "unknown option '--all'");
  CAD_CHECK(error_of(Args{"a", "-", "b"}) == "unknown option '-'");
  CAD_CHECK(error_of(Args{"a", "b", "c", "-x"}) == "unknown option '-x'");
}
