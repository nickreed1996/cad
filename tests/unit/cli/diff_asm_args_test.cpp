// diff_asm_args_test.cpp — acceptance tests for T-351: the `--asm FILE` option of `cad diff` in
// parse_diff_args (cad/cli/diff_cmd.hpp: DiffOptions::asms; SPEC §6.4, D-043).
//
// - `--asm FILE` names an assembly to look at for broken mates; it may be given several times,
//   anywhere among the plain form's arguments, and the files are kept in the order given;
// - the argument after --asm is the file whatever it looks like; a missing one is an error;
// - it combines with the level options; after `--` it is a file like anything else;
// - the git form and every existing error are unchanged.
#include "cad/cli/diff_cmd.hpp"
#include "cad_test.hpp"

#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace c = cad::cli;

namespace {

using Args = std::vector<std::string_view>;
using Files = std::vector<std::string>;

struct Got {
  std::optional<c::DiffOptions> o;
  std::string error = "untouched";
};

Got parse(const Args& args) {
  Got g;
  g.o = c::parse_diff_args(args, g.error);
  return g;
}

bool ok(const Args& args, const Files& asms) {
  const Got g = parse(args);
  return g.o.has_value() && g.o->asms == asms && g.o->old_file == "a.part" &&
         g.o->new_file == "b.part" && !g.o->git && g.error == "untouched";
}

bool fails(const Args& args, const std::string& message) {
  const Got g = parse(args);
  return !g.o.has_value() && g.error == message;
}

}  // namespace

CAD_TEST(no_option_no_assemblies) {
  CAD_CHECK(c::DiffOptions{}.asms.empty());
  CAD_CHECK(ok({"a.part", "b.part"}, {}));
  CAD_CHECK(ok({"--faces", "a.part", "b.part"}, {}));
}

CAD_TEST(assemblies_in_the_order_given) {
  CAD_CHECK(ok({"--asm", "e.asm", "a.part", "b.part"}, {"e.asm"}));
  CAD_CHECK(ok({"a.part", "--asm", "e.asm", "b.part"}, {"e.asm"}));
  CAD_CHECK(ok({"a.part", "b.part", "--asm", "e.asm"}, {"e.asm"}));
  CAD_CHECK(ok({"--asm", "z.asm", "a.part", "--asm", "sub/e.asm", "b.part", "--asm", "m.asm"},
               {"z.asm", "sub/e.asm", "m.asm"}));
  // The same file twice is kept twice: nothing is sorted or merged here.
  CAD_CHECK(ok({"--asm", "e.asm", "--asm", "e.asm", "a.part", "b.part"}, {"e.asm", "e.asm"}));
}

CAD_TEST(the_next_argument_is_the_file) {
  // Whatever follows --asm is its file: a name starting with '-', an option's name, "--", "".
  CAD_CHECK(ok({"--asm", "-x.asm", "a.part", "b.part"}, {"-x.asm"}));
  CAD_CHECK(ok({"--asm", "--faces", "a.part", "b.part"}, {"--faces"}));
  CAD_CHECK(ok({"--asm", "--asm", "a.part", "b.part"}, {"--asm"}));
  CAD_CHECK(ok({"--asm", "", "a.part", "b.part"}, {""}));
  {  // "--" taken as --asm's file does not end the options
    const Got g = parse({"--asm", "--", "--faces", "a.part", "b.part"});
    CAD_CHECK(g.o.has_value() && g.o->asms == Files({"--"}) && g.o->faces);
  }
  CAD_CHECK(fails({"a.part", "b.part", "--asm"}, "--asm needs a file"));
  CAD_CHECK(fails({"--asm"}, "--asm needs a file"));
  // --asm's file is not one of the two files to compare.
  CAD_CHECK(fails({"--asm", "a.part", "b.part"}, "expected two files"));
  CAD_CHECK(fails({"--asm", "e.asm", "a.part", "b.part", "c.part"}, "expected two files"));
}

CAD_TEST(with_the_other_options) {
  {
    const Got g = parse({"--faces", "--asm", "e.asm", "a.part", "b.part"});
    CAD_CHECK(g.o.has_value() && g.o->faces && !g.o->checks && g.o->asms == Files({"e.asm"}));
  }
  {
    const Got g = parse({"--asm", "e.asm", "--geometry", "a.part", "b.part"});
    CAD_CHECK(g.o.has_value() && g.o->geometry && g.o->asms == Files({"e.asm"}));
  }
  // After "--" everything is a file, --asm included.
  {
    const Got g = parse({"--", "--asm", "e.asm"});
    CAD_CHECK(g.o.has_value() && g.o->asms.empty() && g.o->old_file == "--asm" && g.o->new_file == "e.asm");
  }
  {
    const Got g = parse({"--asm", "e.asm", "--", "--asm", "b.part"});
    CAD_CHECK(g.o.has_value() && g.o->asms == Files({"e.asm"}) && g.o->old_file == "--asm" &&
              g.o->new_file == "b.part");
  }
  // The existing errors, in the existing order.
  CAD_CHECK(fails({"--asm", "e.asm", "--faces", "--checks", "a.part", "b.part"},
                  "--faces and --checks cannot be combined"));
  CAD_CHECK(fails({"--asm", "e.asm", "--bogus", "a.part", "b.part"}, "unknown option '--bogus'"));
  CAD_CHECK(fails({"--asms", "e.asm", "a.part", "b.part"}, "unknown option '--asms'"));
  // The first error in argument order wins.
  CAD_CHECK(fails({"--bogus", "--asm"}, "unknown option '--bogus'"));
  CAD_CHECK(fails({"--faces", "--checks", "--asm"}, "--asm needs a file"));
}

CAD_TEST(the_git_form_is_unchanged) {
  const Got g = parse({"--git", "p.part", "old", "abc", "100644", "new", "def", "100644"});
  CAD_CHECK(g.o.has_value() && g.o->git && g.o->asms.empty() && g.o->path == "p.part" &&
            g.o->old_file == "old" && g.o->new_file == "new");
  CAD_CHECK(fails({"--git", "--asm", "e.asm", "abc", "100644", "new", "def", "100644", "x"},
                  "--git takes 7 arguments: path old-file old-hex old-mode new-file new-hex new-mode"));
  CAD_CHECK(fails({"--asm", "e.asm", "--git", "a.part", "b.part"}, "unknown option '--git'"));
}
