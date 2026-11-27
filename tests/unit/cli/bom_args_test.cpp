// bom_args_test.cpp — acceptance tests for T-347: the arguments of `cad bom [--mass] [--] FILE`
// (cad/cli/bom_args.hpp: BomOptions, parse_bom_args; D-040).
//
// - one file, with or without --mass, in either order; `--` ends the options, so a file may start
//   with '-' or be named --mass after it;
// - the errors, each with its exact message, the first one in argument order winning; error is
//   left untouched on success.
#include "cad/cli/bom_args.hpp"
#include "cad_test.hpp"

#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace c = cad::cli;

namespace {

struct Got {
  std::optional<c::BomOptions> o;
  std::string error = "untouched";
};

Got parse(const std::vector<std::string_view>& args) {
  Got g;
  g.o = c::parse_bom_args(args, g.error);
  return g;
}

bool ok(const std::vector<std::string_view>& args, bool mass, const std::string& file) {
  const Got g = parse(args);
  return g.o.has_value() && g.o->mass == mass && g.o->file == file && g.error == "untouched";
}

bool fails(const std::vector<std::string_view>& args, const std::string& message) {
  const Got g = parse(args);
  return !g.o.has_value() && g.error == message;
}

}  // namespace

CAD_TEST(a_file_and_the_option) {
  CAD_CHECK(ok({"e.asm"}, false, "e.asm"));
  CAD_CHECK(ok({"--mass", "e.asm"}, true, "e.asm"));
  CAD_CHECK(ok({"e.asm", "--mass"}, true, "e.asm"));
  CAD_CHECK(ok({"--mass", "--mass", "e.asm"}, true, "e.asm"));
  CAD_CHECK(ok({"--", "e.asm"}, false, "e.asm"));
  CAD_CHECK(ok({"--mass", "--", "e.asm"}, true, "e.asm"));
  CAD_CHECK(c::BomOptions{}.mass == false && c::BomOptions{}.file.empty());
}

CAD_TEST(after_the_double_dash_everything_is_a_file) {
  CAD_CHECK(ok({"--", "-x.asm"}, false, "-x.asm"));
  CAD_CHECK(ok({"--", "--mass"}, false, "--mass"));
  CAD_CHECK(ok({"--mass", "--", "--mass"}, true, "--mass"));
  CAD_CHECK(ok({"--", "--"}, false, "--"));
  // An empty argument does not start with '-': it is a file.
  CAD_CHECK(ok({""}, false, ""));
  CAD_CHECK(fails({"--", "e.asm", "--mass"}, "more than one input file"));
}

CAD_TEST(errors) {
  CAD_CHECK(fails({}, "no input file"));
  CAD_CHECK(fails({"--mass"}, "no input file"));
  CAD_CHECK(fails({"--"}, "no input file"));
  CAD_CHECK(fails({"a.asm", "b.asm"}, "more than one input file"));
  CAD_CHECK(fails({"", ""}, "more than one input file"));
  CAD_CHECK(fails({"--all", "e.asm"}, "unknown option '--all'"));
  CAD_CHECK(fails({"-"}, "unknown option '-'"));
  CAD_CHECK(fails({"--masses", "e.asm"}, "unknown option '--masses'"));
  CAD_CHECK(fails({"--mas", "e.asm"}, "unknown option '--mas'"));
  CAD_CHECK(fails({"-x.asm"}, "unknown option '-x.asm'"));
  // The first error in argument order is the one reported.
  CAD_CHECK(fails({"a.asm", "-q", "b.asm"}, "unknown option '-q'"));
  CAD_CHECK(fails({"a.asm", "b.asm", "-q"}, "more than one input file"));
  CAD_CHECK(fails({"-q", "-r"}, "unknown option '-q'"));
}
