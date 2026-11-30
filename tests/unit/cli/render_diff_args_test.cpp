// render_diff_args_test.cpp — acceptance tests for T-427: `cad render --diff OLD` in parse_render_args
// (cad/cli/render_cmd.hpp; D-064 points 1 and 5).
//
// - --diff takes the next argument verbatim as the old part file, anywhere before "--"; diff is empty
//   without it; everything else parses as before;
// - refusals in argument order: --diff with nothing after it, --diff twice; after the loop, in order: no
//   file, the PNG extension, then --diff with an assembly on either side.
#include "cad/cli/render_cmd.hpp"
#include "cad_test.hpp"

#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace c = cad::cli;
namespace mm = cad::mesh;

namespace {

std::optional<c::RenderOptions> parse(std::vector<std::string_view> args, std::string& err) {
  return c::parse_render_args(std::span<const std::string_view>(args.data(), args.size()), err);
}

std::string refusal(std::vector<std::string_view> args) {
  std::string err = "untouched";
  const std::optional<c::RenderOptions> o = parse(std::move(args), err);
  if (o) return err == "untouched" ? "OK" : "OK but error set";
  return err;
}

}  // namespace

CAD_TEST(accepted) {
  std::string err;
  {
    const auto o = parse({"new.part"}, err);
    CAD_REQUIRE(o.has_value());
    CAD_CHECK(o->diff.empty() && o->file == "new.part" && o->out == "new.png");
  }
  {
    const auto o = parse({"--diff", "old.part", "new.part"}, err);
    CAD_REQUIRE(o.has_value());
    CAD_CHECK(o->diff == "old.part" && o->file == "new.part" && o->out == "new.png" && o->view == mm::View::iso &&
              o->size == 800u);
  }
  {
    // After the file, among the others, and taking a name that starts with '-' verbatim.
    const auto o = parse({"--view", "top", "n.part", "--diff", "-old.part", "-o", "d.png", "--size", "64"}, err);
    CAD_REQUIRE(o.has_value());
    CAD_CHECK(o->diff == "-old.part" && o->file == "n.part" && o->out == "d.png" && o->view == mm::View::top &&
              o->size == 64u);
  }
  {
    // After "--" it is a file name: here the second file.
    CAD_CHECK(refusal({"--", "--diff", "a.part"}) == "more than one input file");
    const auto o = parse({"--diff", "o.part", "--", "--diff"}, err);
    CAD_REQUIRE(o.has_value());
    CAD_CHECK(o->file == "--diff" && o->diff == "o.part");
  }
}

CAD_TEST(refused) {
  CAD_CHECK(refusal({"n.part", "--diff"}) == "option '--diff' needs a file name");
  CAD_CHECK(refusal({"--diff", "a.part", "--diff", "b.part", "n.part"}) == "option '--diff' given twice");
  // Missing before repeated: the second --diff has nothing after it.
  CAD_CHECK(refusal({"--diff", "a.part", "n.part", "--diff"}) == "option '--diff' needs a file name");
  // Argument order: an unknown view before a repeated --diff.
  CAD_CHECK(refusal({"--view", "x", "--diff", "a", "--diff", "b", "n.part"}) == "unknown view 'x': use iso, top, front or right");
  // After the loop: the file, then the extension, then assemblies.
  CAD_CHECK(refusal({"--diff", "a.part"}) == "no input file");
  CAD_CHECK(refusal({"--diff", "a.asm", "-o", "x.stl", "n.part"}) == "cad render writes PNG: 'x.stl' does not end in .png");
  CAD_CHECK(refusal({"--diff", "a.asm", "n.part"}) == "cad render --diff compares two part files, not assemblies");
  CAD_CHECK(refusal({"--diff", "a.part", "n.asm"}) == "cad render --diff compares two part files, not assemblies");
  // Without --diff an assembly is fine.
  CAD_CHECK(refusal({"n.asm"}) == "OK");
}
