// names_args_test.cpp — acceptance tests for T-180: parse_names_args in cad/cli/names_cmd.hpp, the
// arguments of `cad names [--] FILE`.
//
// - one file, also after "--" (where it may start with '-'); error untouched on success;
// - errors: no file, a second file (also across "--"), any option before "--" including "-" alone;
//   the first error in argument order wins.
#include "cad/cli/names_cmd.hpp"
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
  const std::optional<std::string> f = c::parse_names_args(args, error);
  return f ? "ok:" + *f : error;
}

}  // namespace

CAD_TEST(accepted) {
  std::string error = "untouched";
  std::optional<std::string> f = c::parse_names_args(Args{"bracket.part"}, error);
  CAD_CHECK(f.has_value() && *f == "bracket.part");
  f = c::parse_names_args(Args{"--", "-odd.part"}, error);
  CAD_CHECK(f.has_value() && *f == "-odd.part");
  f = c::parse_names_args(Args{"--", "--"}, error);
  CAD_CHECK(f.has_value() && *f == "--");
  CAD_CHECK(error == "untouched");
}

CAD_TEST(refused) {
  CAD_CHECK(error_of(Args{}) == "no input file");
  CAD_CHECK(error_of(Args{"--"}) == "no input file");
  CAD_CHECK(error_of(Args{"a.part", "b.part"}) == "more than one input file");
  CAD_CHECK(error_of(Args{"a.part", "--", "b.part"}) == "more than one input file");
  CAD_CHECK(error_of(Args{"--all", "a.part"}) == "unknown option '--all'");
  CAD_CHECK(error_of(Args{"-", "a.part"}) == "unknown option '-'");
  CAD_CHECK(error_of(Args{"a.part", "b.part", "-x"}) == "more than one input file");
  CAD_CHECK(error_of(Args{"a.part", "-x", "b.part"}) == "unknown option '-x'");
}
