// path_text_test.cpp — acceptance tests for T-348: a path's text brought to one spelling
// (cad/cli/path_text.hpp: normal_path, same_path; D-042).
//
// - `.` parts, empty parts (doubled and trailing slashes) are dropped;
// - `..` takes back the part before it; with nothing to take back it stays in a relative path and
//   is dropped in an absolute one;
// - what is left of nothing: "." for a relative path, "/" for an absolute one;
// - only the text is looked at: no file system, no case folding, '\' is an ordinary character;
// - same_path: two spellings of one path.
#include "cad/cli/path_text.hpp"
#include "cad_test.hpp"

#include <string>

namespace c = cad::cli;

CAD_TEST(dots_and_slashes) {
  CAD_CHECK(c::normal_path("parts/bracket.part") == "parts/bracket.part");
  CAD_CHECK(c::normal_path("./parts/bracket.part") == "parts/bracket.part");
  CAD_CHECK(c::normal_path("parts/./bracket.part") == "parts/bracket.part");
  CAD_CHECK(c::normal_path("parts//bracket.part") == "parts/bracket.part");
  CAD_CHECK(c::normal_path("parts/sub/") == "parts/sub");
  CAD_CHECK(c::normal_path("parts/sub/.") == "parts/sub");
  CAD_CHECK(c::normal_path("././a") == "a");
  CAD_CHECK(c::normal_path("a") == "a");
  // A name that only starts with dots is a name.
  CAD_CHECK(c::normal_path("a/.hidden/...") == "a/.hidden/...");
  CAD_CHECK(c::normal_path("..a/b..") == "..a/b..");
}

CAD_TEST(parent_parts) {
  CAD_CHECK(c::normal_path("asm/../parts/a.part") == "parts/a.part");
  CAD_CHECK(c::normal_path("a/b/../../c") == "c");
  CAD_CHECK(c::normal_path("a/b/c/../../d") == "a/d");
  CAD_CHECK(c::normal_path("a/./b/.././c") == "a/c");
  CAD_CHECK(c::normal_path("a/b/..") == "a");
  // Nothing to take back in a relative path: the `..` stays, and a later one does not eat it.
  CAD_CHECK(c::normal_path("../a") == "../a");
  CAD_CHECK(c::normal_path("../../a") == "../../a");
  CAD_CHECK(c::normal_path("a/../../b") == "../b");
  CAD_CHECK(c::normal_path("../a/../..") == "../..");
  CAD_CHECK(c::normal_path("..") == "..");
}

CAD_TEST(absolute_paths) {
  CAD_CHECK(c::normal_path("/home/u/p/a.part") == "/home/u/p/a.part");
  CAD_CHECK(c::normal_path("//home///u/./p/") == "/home/u/p");
  CAD_CHECK(c::normal_path("/a/../b") == "/b");
  // The parent of the root is the root.
  CAD_CHECK(c::normal_path("/..") == "/");
  CAD_CHECK(c::normal_path("/../a") == "/a");
  CAD_CHECK(c::normal_path("/a/../../b") == "/b");
  CAD_CHECK(c::normal_path("/") == "/");
  CAD_CHECK(c::normal_path("///") == "/");
  CAD_CHECK(c::normal_path("/.") == "/");
}

CAD_TEST(nothing_left) {
  CAD_CHECK(c::normal_path("") == ".");
  CAD_CHECK(c::normal_path(".") == ".");
  CAD_CHECK(c::normal_path("./") == ".");
  CAD_CHECK(c::normal_path("a/..") == ".");
  CAD_CHECK(c::normal_path("a/b/../..") == ".");
}

CAD_TEST(only_the_text) {
  // No case folding, and a backslash is not a separator.
  CAD_CHECK(c::normal_path("Parts/A.part") == "Parts/A.part");
  CAD_CHECK(c::normal_path("a\\..\\b") == "a\\..\\b");
  CAD_CHECK(c::normal_path("a b/ c") == "a b/ c");
  // Normalising twice changes nothing.
  for (const char* p : {"a/../../b", "//x/./y/", "", "/..", "a/b/../c/"}) {
    const std::string once = c::normal_path(p);
    CAD_CHECK(c::normal_path(once) == once);
  }
}

CAD_TEST(same_path_compares_spellings) {
  CAD_CHECK(c::same_path("parts/a.part", "./parts/a.part"));
  CAD_CHECK(c::same_path("asm/../parts/a.part", "parts//a.part"));
  CAD_CHECK(c::same_path("", "."));
  CAD_CHECK(c::same_path("/a/..", "/"));
  CAD_CHECK(!c::same_path("parts/a.part", "parts/b.part"));
  CAD_CHECK(!c::same_path("parts/a.part", "/parts/a.part"));
  CAD_CHECK(!c::same_path("a.part", "A.part"));
  CAD_CHECK(!c::same_path("../a", "a"));
}
