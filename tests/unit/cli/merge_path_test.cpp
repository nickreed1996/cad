// merge_path_test.cpp — acceptance tests for T-205: `cad merge -p PATH` (cad/cli/merge_cmd.hpp).
// git hands its merge driver temporary files; -p carries the real path (git's %P) so the messages
// can name the file the user knows.
//
// - parse_merge_args: -p takes the next argument; missing, twice, with -o, after --;
// - merge_sources: the count line names the path when one was given, ours otherwise; the parse
//   error lines still name the three files as given.
#include "cad/cli/merge_cmd.hpp"
#include "cad_test.hpp"

#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace c = cad::cli;

namespace {

std::string refusal(const std::vector<std::string_view>& args) {
  std::string error = "unset";
  CAD_CHECK(!c::parse_merge_args(args, error).has_value());
  return error;
}

const std::string kArrow = " \xE2\x86\x92 ";
const std::string kBase = "part \"p\" {\n  units mm\n  param w = 1\n}\n";
const std::string kOurs = "part \"p\" {\n  units mm\n  param w = 2\n}\n";
const std::string kTheirs = "part \"p\" {\n  units mm\n  param w = 3\n}\n";

}  // namespace

CAD_TEST(arguments) {
  std::string error = "unset";
  std::optional<c::MergeOptions> o = c::parse_merge_args(std::vector<std::string_view>{"b", "o", "t"}, error);
  CAD_REQUIRE(o.has_value());
  CAD_CHECK(o->path.empty() && o->out == "o");
  o = c::parse_merge_args(std::vector<std::string_view>{"-p", "parts/x.part", "b", "o", "t"}, error);
  CAD_REQUIRE(o.has_value());
  CAD_CHECK(o->path == "parts/x.part" && o->base == "b" && o->ours == "o" && o->theirs == "t" && o->out == "o");
  o = c::parse_merge_args(std::vector<std::string_view>{"b", "-o", "m", "o", "-p", "-o", "t"}, error);
  CAD_REQUIRE(o.has_value());
  CAD_CHECK(o->path == "-o" && o->out == "m" && o->theirs == "t");  // -p's value is taken verbatim
  o = c::parse_merge_args(std::vector<std::string_view>{"--", "-p", "o", "t"}, error);
  CAD_REQUIRE(o.has_value());
  CAD_CHECK(o->base == "-p" && o->path.empty());  // after --, a file
  CAD_CHECK(error == "unset");
  CAD_CHECK(refusal({"b", "o", "t", "-p"}) == "option '-p' needs a path");
  CAD_CHECK(refusal({"-p", "x", "-p", "y", "b", "o", "t"}) == "option '-p' given twice");
  CAD_CHECK(refusal({"-p", "x", "b", "o"}) == "expected the base, ours and theirs files");
}

CAD_TEST(count_line_names_the_path) {
  c::MergeOptions opt;
  opt.base = "base.tmp";
  opt.ours = "ours.tmp";
  opt.theirs = "theirs.tmp";
  opt.out = "ours.tmp";
  c::MergeRun r = c::merge_sources(kBase, kOurs, kTheirs, opt);
  CAD_CHECK(r.status == 1);
  CAD_CHECK(r.err == "conflict (parameter): param w = 1" + kArrow + "ours: w = 2, theirs: w = 3\n"
                     "cad merge: 1 conflict in ours.tmp\n");
  opt.path = "parts/bracket.part";
  r = c::merge_sources(kBase, kOurs, kTheirs, opt);
  CAD_CHECK(r.status == 1);
  CAD_CHECK(r.err == "conflict (parameter): param w = 1" + kArrow + "ours: w = 2, theirs: w = 3\n"
                     "cad merge: 1 conflict in parts/bracket.part\n");
  // A file that does not parse is still named as it was given: that is the file to open.
  r = c::merge_sources(kBase, kOurs, "part \"p\" {\n}\n}\n", opt);
  CAD_CHECK(r.status == 2 && r.err.rfind("theirs.tmp:3:1: error: ", 0) == 0);
  // A clean merge is the same with or without a path.
  r = c::merge_sources(kBase, kOurs, kBase, opt);
  CAD_CHECK(r.status == 0 && r.err.empty() && r.text == kOurs);
}
