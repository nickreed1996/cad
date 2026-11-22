// merge_cmd_test.cpp — acceptance tests for T-200: parse_merge_args and merge_sources
// (cad/cli/merge_cmd.hpp; docs/algorithms/merge.md; SPEC §7.2).
//
// - arguments: three files, -o, --, and each refusal's text;
// - a clean merge: canonical text with both sides' changes and comments, status 0, nothing on err;
//   inputs that are not canonical; a block both sides emptied closes to `{}`;
// - conflicts: status 1, one line per conflict then the count line naming ours, no text;
// - a file that does not parse: status 2, the compiler-style line naming that file, base first.
#include "cad/cli/merge_cmd.hpp"
#include "cad_test.hpp"

#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace c = cad::cli;

namespace {

std::optional<c::MergeOptions> parse(const std::vector<std::string_view>& args, std::string& error) {
  return c::parse_merge_args(args, error);
}

std::string refusal(const std::vector<std::string_view>& args) {
  std::string error = "unset";
  CAD_CHECK(!parse(args, error).has_value());
  return error;
}

c::MergeOptions names() {
  c::MergeOptions opt;
  opt.base = "base.part";
  opt.ours = "ours.part";
  opt.theirs = "theirs.part";
  opt.out = "ours.part";
  return opt;
}

const std::string kBase =
    "part \"p\" {\n  units mm\n\n  op face_mill \"top\" {\n    depth 1\n  }\n"
    "  op pocket \"slot\" {\n    setup top\n    depth 8\n    corner_radius 3\n  }\n}\n";
const std::string kArrow = " \xE2\x86\x92 ";

}  // namespace

CAD_TEST(arguments) {
  std::string error = "unset";
  std::optional<c::MergeOptions> o = parse({"b.part", "o.part", "t.part"}, error);
  CAD_REQUIRE(o.has_value());
  CAD_CHECK(o->base == "b.part" && o->ours == "o.part" && o->theirs == "t.part" && o->out == "o.part");
  CAD_CHECK(error == "unset");
  o = parse({"-o", "m.part", "b", "o", "t"}, error);
  CAD_REQUIRE(o.has_value());
  CAD_CHECK(o->base == "b" && o->ours == "o" && o->theirs == "t" && o->out == "m.part");
  o = parse({"b", "-o", "", "o", "t"}, error);  // -o takes the next argument whatever it is
  CAD_REQUIRE(o.has_value());
  CAD_CHECK(o->out.empty() && o->ours == "o");
  o = parse({"b", "o", "--", "-t"}, error);
  CAD_REQUIRE(o.has_value());
  CAD_CHECK(o->theirs == "-t" && o->out == "o");
  o = parse({"--", "-o", "--", "x"}, error);  // after --, everything is a file
  CAD_REQUIRE(o.has_value());
  CAD_CHECK(o->base == "-o" && o->ours == "--" && o->theirs == "x" && o->out == "--");
  o = parse({"-o", "--", "b", "o", "t"}, error);  // -o's value is taken verbatim
  CAD_REQUIRE(o.has_value());
  CAD_CHECK(o->out == "--" && o->base == "b");
}

CAD_TEST(argument_refusals) {
  CAD_CHECK(refusal({}) == "expected the base, ours and theirs files");
  CAD_CHECK(refusal({"b", "o"}) == "expected the base, ours and theirs files");
  CAD_CHECK(refusal({"b", "o", "t", "x"}) == "expected the base, ours and theirs files");
  CAD_CHECK(refusal({"b", "o", "t", "-o"}) == "option '-o' needs a file name");
  CAD_CHECK(refusal({"-o", "x", "-o", "y", "b", "o", "t"}) == "option '-o' given twice");
  CAD_CHECK(refusal({"--faces", "b", "o", "t"}) == "unknown option '--faces'");
  CAD_CHECK(refusal({"b", "-", "t"}) == "unknown option '-'");
  CAD_CHECK(refusal({"-x", "-o"}) == "unknown option '-x'");  // the first refusal, in argument order
}

CAD_TEST(clean_merge) {
  const std::string ours =
      "part \"p\" {\n  units mm\n\n  # deeper\n  op face_mill \"top\" {\n    depth 2\n  }\n"
      "  op pocket \"slot\" {\n    setup top\n    depth 8\n    corner_radius 3\n  }\n}\n";
  const std::string theirs =
      "part \"p\" {\n  units mm\n\n  op face_mill \"top\" {\n    depth 1\n  }\n"
      "  op pocket \"slot\" {\n    setup top\n    depth 8\n    corner_radius 4  # wider\n  }\n}\n";
  const std::string want =
      "part \"p\" {\n  units mm\n\n  # deeper\n  op face_mill \"top\" {\n    depth 2\n  }\n"
      "  op pocket \"slot\" {\n    setup top\n    depth 8\n    corner_radius 4  # wider\n  }\n}\n";
  c::MergeRun r = c::merge_sources(kBase, ours, theirs, names());
  CAD_CHECK(r.status == 0 && r.err.empty());
  CAD_CHECK(r.text == want);
  // The same three files, not canonical: the same result.
  r = c::merge_sources("part \"p\" { units mm; op face_mill \"top\" { depth 1.0 }\n"
                       "op pocket \"slot\" { setup top; depth 8; corner_radius 3 } }",
                       "part   \"p\" {\n units mm\n\n\n\n # deeper\n op face_mill \"top\" { depth 2 }\n"
                       "op pocket \"slot\" { setup top; depth 8; corner_radius 3 }\n}\n",
                       theirs, names());
  CAD_CHECK(r.status == 0 && r.err.empty());
  CAD_CHECK(r.text == want);
  // Nothing changed on either side: ours in canonical form.
  r = c::merge_sources(kBase, "part \"p\" { units mm; op face_mill \"top\" { depth 1 }\n"
                              "op pocket \"slot\" { setup top; depth 8; corner_radius 3 } }",
                       kBase, names());
  CAD_CHECK(r.status == 0 && r.text == "part \"p\" {\n  units mm\n  op face_mill \"top\" {\n    depth 1\n  }\n"
                                       "  op pocket \"slot\" {\n    setup top\n    depth 8\n    corner_radius 3\n  }\n}\n");
}

CAD_TEST(merged_text_is_formatted) {
  // Each side deleted one of the two lines of the op: the merged block is empty and closes to `{}`.
  c::MergeRun r = c::merge_sources("part \"p\" {\n  op x \"a\" {\n    depth 1\n    setup top\n  }\n}\n",
                                   "part \"p\" {\n  op x \"a\" {\n    depth 1\n  }\n}\n",
                                   "part \"p\" {\n  op x \"a\" {\n    setup top\n  }\n}\n", names());
  CAD_CHECK(r.status == 0 && r.text == "part \"p\" {\n  op x \"a\" {}\n}\n");
  // Blank lines travel with the statement below them, from the side it is taken from: `units` is
  // ours' (no blank line above it there), ours' new parameter brings its own.
  r = c::merge_sources("part \"p\" {\n  units mm\n}\n", "part \"p\" {\n  units mm\n\n  param w = 1\n}\n",
                       "part \"p\" {\n\n  op x \"a\" {\n    depth 1\n  }\n\n  units mm\n}\n", names());
  CAD_CHECK(r.status == 0);
  CAD_CHECK(r.text == "part \"p\" {\n  op x \"a\" {\n    depth 1\n  }\n  units mm\n\n  param w = 1\n}\n");
}

CAD_TEST(one_line_files) {
  // Everything on one line on both sides, each changing another statement.
  const std::string base = "part \"p\" {\n  units mm\n  param w = 1\n  note 1\n}\n";
  const c::MergeRun r = c::merge_sources(base, "part \"p\" { units mm; param w = 1; note 2 }",
                                         "part \"p\" { units mm; param w = 2; note 1 }\n", names());
  CAD_CHECK(r.status == 0 && r.err.empty());
  CAD_CHECK(r.text == "part \"p\" {\n  units mm\n  param w = 2\n  note 2\n}\n");
}

CAD_TEST(conflicts) {
  const std::string ours = "part \"p\" {\n  units mm\n  param w = 2\n}\n";
  const std::string base = "part \"p\" {\n  units mm\n  param w = 1\n}\n";
  c::MergeRun r = c::merge_sources(base, ours, "part \"p\" {\n  units inch\n  param w = 3\n}\n", names());
  CAD_CHECK(r.status == 1 && r.text.empty());
  CAD_CHECK(r.err == "conflict (parameter): param w = 1" + kArrow + "ours: w = 2, theirs: w = 3\n"
                     "cad merge: 1 conflict in ours.part\n");
  r = c::merge_sources("part \"p\" {\n  units mm\n  param w = 1\n  op x \"a\" {\n    depth 1\n  }\n}\n",
                       "part \"p\" {\n  units mm\n  param w = 2\n}\n",
                       "part \"p\" {\n  units mm\n  param w = 3\n  op x \"a\" {\n    depth 2\n  }\n}\n", names());
  CAD_CHECK(r.status == 1 && r.text.empty());
  CAD_CHECK(r.err == "conflict (parameter): param w = 1" + kArrow + "ours: w = 2, theirs: w = 3\n"
                     "conflict (structural): op x \"a\": deleted by ours, changed by theirs\n"
                     "cad merge: 2 conflicts in ours.part\n");
}

CAD_TEST(parse_errors) {
  const std::string bad = "part \"p\" {\n  units mm\n";
  c::MergeRun r = c::merge_sources(bad, bad, bad, names());
  CAD_CHECK(r.status == 2 && r.text.empty());
  CAD_CHECK(r.err.rfind("base.part:", 0) == 0);
  CAD_CHECK(r.err.find(": error: ") != std::string::npos && r.err.back() == '\n');
  r = c::merge_sources(kBase, bad, bad, names());
  CAD_CHECK(r.status == 2 && r.text.empty() && r.err.rfind("ours.part:", 0) == 0);
  r = c::merge_sources(kBase, kBase, "part \"p\" {\n  units mm\n}\n}\n", names());
  CAD_CHECK(r.status == 2 && r.text.empty() && r.err.rfind("theirs.part:4:1: error: ", 0) == 0);
}
