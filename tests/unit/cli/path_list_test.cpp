// path_list_test.cpp — acceptance tests for T-362: a list of paths in one text, as an environment
// variable holds it (cad/cli/path_text.hpp: split_path_list; D-047).
//
// - the paths are separated by ':'; they come back in order, as written, repeats included;
// - empty pieces — a leading, trailing or doubled ':' — are dropped; an empty text is no paths;
// - nothing else separates or is trimmed: spaces, ';' and ',' are part of a path.
#include "cad/cli/path_text.hpp"
#include "cad_test.hpp"

#include <string>
#include <vector>

namespace c = cad::cli;
using L = std::vector<std::string>;

CAD_TEST(paths_in_order) {
  CAD_CHECK(c::split_path_list("enclosure.asm") == L({"enclosure.asm"}));
  CAD_CHECK(c::split_path_list("a.asm:sub/b.asm:../c.asm") == L({"a.asm", "sub/b.asm", "../c.asm"}));
  CAD_CHECK(c::split_path_list("z.asm:a.asm:z.asm") == L({"z.asm", "a.asm", "z.asm"}));
  CAD_CHECK(c::split_path_list("/abs/e.asm:rel/e.asm") == L({"/abs/e.asm", "rel/e.asm"}));
  // The paths are not normalised here.
  CAD_CHECK(c::split_path_list("./a.asm:x/../a.asm") == L({"./a.asm", "x/../a.asm"}));
}

CAD_TEST(empty_pieces_are_dropped) {
  CAD_CHECK(c::split_path_list("").empty());
  CAD_CHECK(c::split_path_list(":").empty());
  CAD_CHECK(c::split_path_list(":::").empty());
  CAD_CHECK(c::split_path_list(":a.asm") == L({"a.asm"}));
  CAD_CHECK(c::split_path_list("a.asm:") == L({"a.asm"}));
  CAD_CHECK(c::split_path_list("a.asm::b.asm") == L({"a.asm", "b.asm"}));
  CAD_CHECK(c::split_path_list("::a.asm:::b.asm::") == L({"a.asm", "b.asm"}));
}

CAD_TEST(only_the_colon_separates) {
  CAD_CHECK(c::split_path_list("my parts/e.asm") == L({"my parts/e.asm"}));
  CAD_CHECK(c::split_path_list(" a.asm : b.asm ") == L({" a.asm ", " b.asm "}));
  CAD_CHECK(c::split_path_list("a.asm;b.asm,c.asm") == L({"a.asm;b.asm,c.asm"}));
  CAD_CHECK(c::split_path_list(" ") == L({" "}));
  CAD_CHECK(c::split_path_list("a\nb:c") == L({"a\nb", "c"}));
}
