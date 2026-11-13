// diff_cmd_test.cpp — acceptance tests for T-152: parse_diff_args and run_diff in
// cad/cli/diff_cmd.hpp (`cad diff`, SPEC §7.1, §7.4.1).
//
// - arguments: two files (with "--"), the git driver form `--git` + 7 arguments, and every refusal;
// - plain mode: status 0 and nothing for the same meaning, status 1 and the diff text for a change,
//   status 2 and the parse error for a file that does not parse (the old one first);
// - git mode: a header line naming the path, then the diff, "no change in meaning", "new file",
//   "deleted file" or "cannot compare: <error>"; always status 0 (git stops at a failing driver).
#include "cad/cli/diff_cmd.hpp"
#include "cad_test.hpp"

#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace c = cad::cli;
using Args = std::vector<std::string_view>;

namespace {

std::string refusal(const Args& a) {
  std::string error = "unchanged";
  const std::optional<c::DiffOptions> o = c::parse_diff_args(std::span<const std::string_view>(a.data(), a.size()), error);
  return o ? std::string("OK") : error;
}

std::optional<c::DiffOptions> parse(const Args& a) {
  std::string error;
  return c::parse_diff_args(std::span<const std::string_view>(a.data(), a.size()), error);
}

c::DiffInput in(std::string name, std::string text) { return c::DiffInput{std::move(name), true, std::move(text)}; }
c::DiffInput absent(std::string name) { return c::DiffInput{std::move(name), false, ""}; }

const char* kOld = "part \"p\" {\n  units mm\n  op pocket \"cable_slot\" {\n    depth 8\n  }\n}\n";
const char* kNew = "part \"p\" {\n  units mm\n  op pocket \"cable_slot\" {\n    depth 10\n  }\n}\n";
const char* kRelaid = "part \"p\" {\n  units   mm   # same\n\n  op pocket \"cable_slot\" {\n    depth 8.0\n  }\n}\n";
const char* kChange = "~ op pocket \"cable_slot\": depth 8 → 10\n";

}  // namespace

CAD_TEST(arguments) {
  {
    const std::optional<c::DiffOptions> o = parse(Args{"a.part", "b.part"});
    CAD_REQUIRE(o.has_value());
    CAD_CHECK(!o->git && o->old_file == "a.part" && o->new_file == "b.part" && o->path.empty());
  }
  {
    const std::optional<c::DiffOptions> o = parse(Args{"--", "-a.part", "--"});
    CAD_REQUIRE(o.has_value());
    CAD_CHECK(o->old_file == "-a.part" && o->new_file == "--");
  }
  {  // git calls the driver with: path old-file old-hex old-mode new-file new-hex new-mode
    const std::optional<c::DiffOptions> o =
        parse(Args{"--git", "parts/b.part", "/tmp/x_b.part", "1a2b", "100644", "parts/b.part", "3c4d", "100644"});
    CAD_REQUIRE(o.has_value());
    CAD_CHECK(o->git && o->path == "parts/b.part" && o->old_file == "/tmp/x_b.part" && o->new_file == "parts/b.part");
  }
  CAD_CHECK(refusal(Args{}) == "expected two files");
  CAD_CHECK(refusal(Args{"a.part"}) == "expected two files");
  CAD_CHECK(refusal(Args{"a", "b", "c"}) == "expected two files");
  CAD_CHECK(refusal(Args{"a", "-x", "b"}) == "unknown option '-x'");
  CAD_CHECK(refusal(Args{"a", "b", "--git"}) == "unknown option '--git'");
  CAD_CHECK(refusal(Args{"--git", "p", "o", "h", "m", "n", "h"}) ==
            "--git takes 7 arguments: path old-file old-hex old-mode new-file new-hex new-mode");
  CAD_CHECK(refusal(Args{"--git", "p", "o", "h", "m", "n", "h", "m", "extra"}) ==
            "--git takes 7 arguments: path old-file old-hex old-mode new-file new-hex new-mode");
}

CAD_TEST(plain) {
  const c::DiffOptions plain;
  {
    const c::DiffRun r = c::run_diff(plain, in("a.part", kOld), in("b.part", kRelaid));
    CAD_CHECK(r.status == 0 && r.out.empty() && r.err.empty());
  }
  {
    const c::DiffRun r = c::run_diff(plain, in("a.part", kOld), in("b.part", kNew));
    CAD_CHECK(r.status == 1 && r.out == kChange && r.err.empty());
  }
  {  // both broken: the old file's error
    const c::DiffRun r = c::run_diff(plain, in("a.part", "part {\n"), in("b.part", "part \"p\" {\n  x (\n}\n"));
    CAD_CHECK(r.status == 2 && r.out.empty() && r.err == "a.part:2:1: error: expected '}'\n");
  }
  {
    const c::DiffRun r = c::run_diff(plain, in("a.part", kOld), in("b.part", "part {\n"));
    CAD_CHECK(r.status == 2 && r.out.empty() && r.err == "b.part:2:1: error: expected '}'\n");
  }
}

CAD_TEST(git) {
  c::DiffOptions g;
  g.git = true;
  g.path = "parts/p.part";
  {
    const c::DiffRun r = c::run_diff(g, in("/tmp/old", kOld), in("parts/p.part", kNew));
    CAD_CHECK(r.status == 0 && r.err.empty() && r.out == std::string("cad diff parts/p.part\n") + kChange);
  }
  {
    const c::DiffRun r = c::run_diff(g, in("/tmp/old", kOld), in("parts/p.part", kRelaid));
    CAD_CHECK(r.status == 0 && r.out == "cad diff parts/p.part\nno change in meaning\n");
  }
  {
    const c::DiffRun r = c::run_diff(g, absent("/dev/null"), in("parts/p.part", kNew));
    CAD_CHECK(r.status == 0 && r.out == "cad diff parts/p.part\nnew file\n");
  }
  {
    const c::DiffRun r = c::run_diff(g, in("/tmp/old", kOld), absent("/dev/null"));
    CAD_CHECK(r.status == 0 && r.out == "cad diff parts/p.part\ndeleted file\n");
  }
  {
    const c::DiffRun r = c::run_diff(g, absent("/dev/null"), absent("/dev/null"));
    CAD_CHECK(r.status == 0 && r.out == "cad diff parts/p.part\n");
  }
  {
    const c::DiffRun r = c::run_diff(g, in("/tmp/old", kOld), in("parts/p.part", "part {\n"));
    CAD_CHECK(r.status == 0 && r.err.empty() &&
              r.out == "cad diff parts/p.part\ncannot compare: parts/p.part:2:1: error: expected '}'\n");
  }
}
