// stmt_key_test.cpp — acceptance tests for T-149: stmt_key and block_keys in cad/diff/stmt_key.hpp.
//
// A statement's key is its identity in its block (docs/algorithms/diff.md): `op <base name>` for an
// op with a string name (the base of a pattern name; the whole string when it is not a valid op
// name), `param <name>` / `setup <name>` for those with a Name first argument, otherwise the keyword.
// block_keys makes the keys of one block unique with #2, #3, ... on repeats, in block order.
#include "cad/diff/stmt_key.hpp"
#include "cad_test.hpp"

#include <span>
#include <string>
#include <vector>

#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"

namespace l = cad::lang;
namespace df = cad::diff;
using Keys = std::vector<std::string>;

namespace {

const char* kSrc =
    "part \"bracket\" {\n"                       // 0
    "  units mm\n"                               // 1
    "  param wall = 2mm\n"                       // 2
    "  param w = 3\n"                            // 3
    "  tol = 0.01\n"                             // 4
    "  material \"6061-T6\"\n"                   // 5
    "  material \"7075\"\n"                      // 6
    "  material \"x\"\n"                         // 7
    "  setup top { access +Z }\n"                // 8, 9
    "  foo { }\n"                                // 10
    "  op pocket \"cable_slot\" {\n"             // 11
    "    depth 8\n"                              // 12
    "    depth 9\n"                              // 13
    "  }\n"
    "  op hole \"mount[1..4]\" {\n"              // 14
    "  }\n"
    "  op hole \"bad name\" {\n"                 // 15
    "  }\n"
    "  op hole x {\n"                            // 16
    "  }\n"
    "  param 3 = 4\n"                            // 17
    "  setup \"s\" { }\n"                        // 18
    "  op\n"                                     // 19
    "  op hole \"mount[1..6]\" {\n"              // 20
    "  }\n"
    "}\n";

}  // namespace

CAD_TEST(keys) {
  l::SyntaxTree t;
  std::vector<l::Diagnostic> d;
  CAD_REQUIRE(l::parse_file(l::tokenize(kSrc), t, d));
  CAD_REQUIRE(t.statements.size() == 21u);
  const Keys want = {"part",      "units",      "param wall",  "param w",    "tol",        "material",
                     "material",  "material",   "setup top",   "access",     "foo",        "op cable_slot",
                     "depth",     "depth",      "op mount",    "op bad name", "op",        "param",
                     "setup",     "op",         "op mount"};
  for (l::StmtId s = 0; s < 21u; ++s) CAD_CHECK(df::stmt_key(t, s) == want[s]);
  CAD_CHECK((df::block_keys(t, t.statements[t.root].body) ==
             Keys{"units", "param wall", "param w", "tol", "material", "material#2", "material#3", "setup top",
                  "foo", "op cable_slot", "op mount", "op bad name", "op", "param", "setup", "op#2", "op mount#2"}));
  CAD_CHECK((df::block_keys(t, t.statements[11].body) == Keys{"depth", "depth#2"}));
  CAD_CHECK((df::block_keys(t, t.statements[8].body) == Keys{"access"}));
  CAD_CHECK(df::block_keys(t, t.statements[10].body).empty());
  CAD_CHECK(df::block_keys(t, std::span<const l::StmtId>{}).empty());
}
