// asm_parts_test.cpp — acceptance tests for T-337: loading the part files an assembly uses
// (cad/cli/asm_parts.hpp: use_file_path and load_used_parts; SPEC §6.1, D-036).
//
// - use_file_path: the use's path is taken from the directory of the assembly file;
// - load_used_parts: one built part per use, in the order of the uses, each file read once per use
//   through the reader the caller gives, with a fresh text each time;
// - the one error line of each failure: a file that cannot be read (at the use statement, in the
//   assembly file), a part file that does not parse, is not a part or does not build (at its own
//   place, in the part file); the first failing use ends the call and nothing is returned.
#include "cad/cli/asm_parts.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <string>
#include <utility>
#include <vector>

#include "cad/cli/check_cmd.hpp"
#include "cad/lang/ast.hpp"
#include "cad/model/asm_uses.hpp"

namespace c = cad::cli;
namespace m = cad::model;

namespace {

// A part that builds: a block with its top faced; `name` is the face mill's name.
std::string part(const char* name, const char* stock = "block(100, 60, 20)") {
  return std::string("part \"p\" {\n"
                     "  units mm\n"
                     "  process mill_3axis { stock ") +
         stock +
         " }\n"
         "  setup top { access +Z }\n"
         "  op face_mill \"" +
         name +
         "\" {\n"
         "    setup top\n"
         "    depth 1\n"
         "  }\n"
         "}\n";
}

// Files by path, and the paths asked for, in order. The reader APPENDS to the text it is given, as
// a reader may: the caller must hand it an empty string every time.
struct Disk {
  std::vector<std::pair<std::string, std::string>> files;
  std::vector<std::string> asked;

  c::ReadFile reader() {
    return [this](const std::string& path, std::string& text) {
      asked.push_back(path);
      for (const auto& f : files) {
        if (f.first == path) {
          text += f.second;
          return true;
        }
      }
      text += "part \"ghost\" {\n  units mm\n}\n";  // what a failed read may leave behind
      return false;
    };
  }
};

// The assembly text parsed, its uses read, and load_used_parts run on them as file `name`.
c::UsedParts load(const std::string& uses, const char* name, Disk& disk) {
  const std::string text = "assembly \"e\" {\n" + uses + "}\n";
  cad::lang::SyntaxTree tree;
  std::string err;
  CAD_REQUIRE(c::detail::parse_text(text, name, tree, err));
  const m::UsesResult u = m::collect_uses(tree, tree.root);
  CAD_REQUIRE(u.error == m::UsesError::none);
  return c::load_used_parts(tree, name, u.uses, disk.reader());
}

bool has_name(const m::PartState& s, const char* name) {
  for (const std::string& n : s.names) {
    if (n == name) return true;
  }
  return false;
}

bool failed(const c::UsedParts& r, const std::string& line) {
  return r.status == 1 && r.parts.empty() && r.err == line;
}

const char* kTwo =
    "  use part bracket from \"parts/bracket.part\" rev \"v1.2\"\n"  // 2
    "  use part lid from \"lid.part\"\n";                            // 3

}  // namespace

CAD_TEST(file_path) {
  CAD_CHECK(c::use_file_path("e.asm", "a.part") == "a.part");
  CAD_CHECK(c::use_file_path("dir/e.asm", "parts/a.part") == "dir/parts/a.part");
  CAD_CHECK(c::use_file_path("/abs/x/e.asm", "a.part") == "/abs/x/a.part");
  CAD_CHECK(c::use_file_path("./e.asm", "a.part") == "./a.part");
  CAD_CHECK(c::use_file_path("a/b/c.asm", "../p.part") == "a/b/../p.part");
  CAD_CHECK(c::use_file_path("/e.asm", "a.part") == "/a.part");
  CAD_CHECK(c::use_file_path("d/", "a.part") == "d/a.part");
  CAD_CHECK(c::use_file_path("", "a.part") == "a.part");
  // Only '/' separates directories (a use path never holds a backslash, asm_uses.hpp).
  CAD_CHECK(c::use_file_path("d\\e.asm", "a.part") == "a.part");
}

CAD_TEST(loads_each_use) {
  Disk disk;
  disk.files = {{"work/lid.part", part("lid_top", "block(50, 40, 10)")},
                {"work/parts/bracket.part", part("bracket_top")}};
  const c::UsedParts r = load(kTwo, "work/e.asm", disk);
  CAD_CHECK(r.status == 0 && r.err.empty());
  CAD_REQUIRE(r.parts.size() == 2u);
  CAD_CHECK(r.parts[0].path == "work/parts/bracket.part");
  CAD_CHECK(r.parts[1].path == "work/lid.part");
  CAD_CHECK(has_name(r.parts[0].state, "bracket_top.floor") && !has_name(r.parts[0].state, "lid_top.floor"));
  CAD_CHECK(has_name(r.parts[1].state, "lid_top.floor") && !has_name(r.parts[1].state, "bracket_top.floor"));
  CAD_CHECK(r.parts[0].state.body.faces.size() == 6u && r.parts[0].state.names.size() == 6u);
  CAD_CHECK(r.parts[1].state.body.faces.size() == 6u);
  CAD_CHECK(disk.asked == std::vector<std::string>({"work/parts/bracket.part", "work/lid.part"}));
}

CAD_TEST(no_directory_and_no_uses) {
  Disk disk;
  disk.files = {{"lid.part", part("lid_top")}};
  const c::UsedParts one = load("  use part lid from \"lid.part\"\n", "e.asm", disk);
  CAD_CHECK(one.status == 0 && one.parts.size() == 1u && one.parts[0].path == "lid.part");

  Disk none;
  const c::UsedParts r = load("", "e.asm", none);
  CAD_CHECK(r.status == 0 && r.err.empty() && r.parts.empty() && none.asked.empty());
}

CAD_TEST(one_file_used_twice_is_read_twice) {
  Disk disk;
  disk.files = {{"a.part", part("a_top")}};
  const c::UsedParts r =
      load("  use part a from \"a.part\"\n  use part b from \"a.part\"\n", "e.asm", disk);
  CAD_CHECK(r.status == 0);
  CAD_REQUIRE(r.parts.size() == 2u);
  CAD_CHECK(has_name(r.parts[0].state, "a_top.floor") && has_name(r.parts[1].state, "a_top.floor"));
  CAD_CHECK(disk.asked == std::vector<std::string>({"a.part", "a.part"}));
}

CAD_TEST(cannot_read) {
  Disk disk;
  disk.files = {{"work/parts/bracket.part", part("bracket_top")}};
  const c::UsedParts r = load(kTwo, "work/e.asm", disk);
  CAD_CHECK(failed(r, "work/e.asm:3:3: error: use: cannot read 'work/lid.part'\n"));

  Disk empty;
  const c::UsedParts first = load(kTwo, "e.asm", empty);
  CAD_CHECK(failed(first, "e.asm:2:3: error: use: cannot read 'parts/bracket.part'\n"));
  // The first failure ends the call: the second file is not asked for.
  CAD_CHECK(empty.asked == std::vector<std::string>({"parts/bracket.part"}));
}

CAD_TEST(part_file_errors) {
  // Does not parse: the parser's own line, with the part file's path.
  const std::string broken = "part \"p\" {\n  units mm\n  op {\n";
  cad::lang::SyntaxTree t;
  std::string want;
  CAD_REQUIRE(!c::detail::parse_text(broken, "w/lid.part", t, want));
  CAD_REQUIRE(want.rfind("w/lid.part:", 0) == 0);
  Disk a;
  a.files = {{"w/parts/bracket.part", part("b")}, {"w/lid.part", broken}};
  CAD_CHECK(failed(load(kTwo, "w/e.asm", a), want));

  // Parses, but is not a part.
  Disk b;
  b.files = {{"w/parts/bracket.part", part("b")}, {"w/lid.part", "\n  assembly \"x\" {\n}\n"}};
  CAD_CHECK(failed(load(kTwo, "w/e.asm", b),
                   "w/lid.part:2:3: error: not a part: an assembly uses `part` files\n"));

  // Is a part, but does not build: the line `cad build` prints for it.
  Disk d;
  d.files = {{"w/parts/bracket.part", part("b")},
             {"w/lid.part", "part \"p\" {\n  units mm\n  param w = 2 * q\n}\n"}};
  CAD_CHECK(failed(load(kTwo, "w/e.asm", d), "w/lid.part:3:17: error: param: eval\n"));

  Disk e;
  e.files = {{"w/parts/bracket.part", "part \"p\" {\n  setup top { access +Z }\n}\n"},
             {"w/lid.part", broken}};
  const c::UsedParts r = load(kTwo, "w/e.asm", e);
  CAD_CHECK(failed(r, "w/parts/bracket.part:1:1: error: units: missing\n"));
  CAD_CHECK(e.asked.size() == 1u);
}
