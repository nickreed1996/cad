// merge_text_test.cpp — acceptance tests for T-198: merge_text (cad/diff/merge_text.hpp;
// docs/algorithms/merge.md, "The merged text").
//
// Every input is put in canonical form first (format_file) and parsed again, as merge_text requires.
// - one side changed: the merged text is that side's file, byte for byte, comments included;
// - changes in two ops, in two lines of one op: lines from both sides; the comments and blank lines
//   above a statement and on its lines travel with it;
// - a statement merged inside: its header from the side that changed the head, an empty block
//   opened (`{}` → `{` ... `}`, the comment after it moved to the closing line), ours' own-line
//   comments before the closing line kept, the closing line with its comment;
// - a rename with its record merged with an edit; additions on both sides; a deleted statement;
// - the lines after the root: ours', or theirs' when the whole file is theirs';
// - the result parses, and formatting it again changes nothing but blank lines.
#include "cad/diff/merge_text.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <string>
#include <string_view>
#include <vector>

#include "cad/diff/merge3.hpp"
#include "cad/lang/format.hpp"
#include "cad/lang/lexer.hpp"
#include "cad/lang/parser.hpp"

namespace d = cad::diff;

namespace {

cad::lang::SyntaxTree parse(const std::string& src) {
  const std::vector<cad::lang::Token> tokens = cad::lang::tokenize(src);
  cad::lang::SyntaxTree tree;
  std::vector<cad::lang::Diagnostic> diags;
  CAD_CHECK(cad::lang::parse_file(tokens, tree, diags));
  return tree;
}

std::string canon(const std::string& src) { return cad::lang::format_file(parse(src)); }

// The merged text of three sources; conflicts (if any) are counted into *conflicts.
std::string merged(const std::string& base, const std::string& ours, const std::string& theirs,
                   std::size_t* conflicts = nullptr) {
  const cad::lang::SyntaxTree o = parse(base);
  const std::string ta = canon(ours);
  const std::string tb = canon(theirs);
  const cad::lang::SyntaxTree a = parse(ta);
  const cad::lang::SyntaxTree b = parse(tb);
  const d::Merge m = d::merge_trees(o, a, b);
  if (conflicts != nullptr) *conflicts = m.conflicts.size();
  return d::merge_text(m.root, a, ta, b, tb);
}

const std::string kBase =
    "part \"p\" {\n"
    "  units mm\n"
    "\n"
    "  op face_mill \"top\" {\n"
    "    depth 1\n"
    "  }\n"
    "  op pocket \"slot\" {\n"
    "    setup top\n"
    "    depth 8\n"
    "    corner_radius 3\n"
    "  }\n"
    "}\n";

}  // namespace

CAD_TEST(one_side_changed_is_that_file) {
  const std::string ours =
      "# the bracket\n"
      "part \"p\" {\n"
      "  units mm  # millimetres\n"
      "\n"
      "  # first the top\n"
      "  op face_mill \"top\" {\n"
      "    depth 2\n"
      "  }\n"
      "  op pocket \"slot\" {\n"
      "    setup top\n"
      "    depth 8  # deep\n"
      "    corner_radius 3\n"
      "    # more to come\n"
      "  }  # slot done\n"
      "  # the end\n"
      "}\n"
      "# after\n";
  CAD_REQUIRE(canon(ours) == ours);
  CAD_CHECK(merged(kBase, ours, kBase) == ours);
  CAD_CHECK(merged(kBase, kBase, ours) == ours);  // the whole file is theirs', its last line too
  CAD_CHECK(merged(kBase, kBase, kBase) == kBase);
  CAD_CHECK(merged(kBase, ours, ours) == ours);
  // Not canonical on the way in: canonical on the way out.
  CAD_CHECK(merged(kBase, "part \"p\" { units mm; op face_mill \"top\" { depth 1 }\n"
                          "op pocket   \"slot\" { setup top; depth 8.0; corner_radius 3 } }\n",
                   kBase) ==
            "part \"p\" {\n  units mm\n  op face_mill \"top\" {\n    depth 1\n  }\n"
            "  op pocket \"slot\" {\n    setup top\n    depth 8\n    corner_radius 3\n  }\n}\n");
}

CAD_TEST(two_ops_and_two_lines) {
  // Ours changed the face (and has comments); theirs changed the slot's radius and added a comment.
  const std::string ours =
      "# ours' file\n"
      "part \"p\" {\n"
      "  units mm\n"
      "\n"
      "  # the top, deeper\n"
      "  op face_mill \"top\" {\n"
      "    depth 2\n"
      "  }\n"
      "  op pocket \"slot\" {\n"
      "    setup top\n"
      "    depth 10  # ours\n"
      "    corner_radius 3\n"
      "    # ours' last word\n"
      "  }  # ours' slot\n"
      "}\n"
      "# ours' end\n";
  const std::string theirs =
      "# theirs' file\n"
      "part \"p\" {\n"
      "  units mm\n"
      "\n"
      "  op face_mill \"top\" {\n"
      "    depth 1\n"
      "  }\n"
      "\n"
      "  # theirs' slot\n"
      "  op pocket \"slot\" {\n"
      "    setup top\n"
      "    depth 8\n"
      "\n"
      "    # wider cutter\n"
      "    corner_radius 4  # theirs\n"
      "  }  # theirs' closing\n"
      "}\n"
      "# theirs' end\n";
  std::size_t conflicts = 9;
  const std::string got = merged(kBase, ours, theirs, &conflicts);
  CAD_CHECK(conflicts == 0);
  CAD_CHECK(got ==
            "# ours' file\n"
            "part \"p\" {\n"
            "  units mm\n"
            "\n"
            "  # the top, deeper\n"
            "  op face_mill \"top\" {\n"
            "    depth 2\n"
            "  }\n"
            "  op pocket \"slot\" {\n"
            "    setup top\n"
            "    depth 10  # ours\n"
            "\n"
            "    # wider cutter\n"
            "    corner_radius 4  # theirs\n"
            "    # ours' last word\n"
            "  }  # ours' slot\n"
            "}\n"
            "# ours' end\n");
  CAD_CHECK(canon(got) == got);
}

CAD_TEST(header_from_the_side_that_changed_it) {
  // Theirs renamed the op with the record; ours changed its depth: theirs' header, comments above it
  // and closing line; ours' depth line.
  const std::string ours =
      "part \"p\" {\n  units mm\n  op face_mill \"top\" {\n    depth 1\n  }\n"
      "  # ours' comment above the slot\n"
      "  op pocket \"slot\" {  # ours' header\n    setup top\n    depth 10\n    corner_radius 3\n  }\n}\n";
  const std::string theirs =
      "part \"p\" {\n  units mm\n  op face_mill \"top\" {\n    depth 1\n  }\n"
      "  # renamed\n"
      "  op pocket \"wire\" {  # theirs' header\n    was \"slot\"\n    setup top\n    depth 8\n    corner_radius 3\n"
      "  }  # theirs' closing\n}\n";
  std::size_t conflicts = 9;
  const std::string got = merged(kBase, ours, theirs, &conflicts);
  CAD_CHECK(conflicts == 0);
  CAD_CHECK(got ==
            "part \"p\" {\n  units mm\n  op face_mill \"top\" {\n    depth 1\n  }\n"
            "  # renamed\n"
            "  op pocket \"wire\" {  # theirs' header\n    was \"slot\"\n    setup top\n    depth 10\n    corner_radius 3\n"
            "  }  # theirs' closing\n}\n");
}

CAD_TEST(empty_block_opened) {
  // The base has `setup top {}`; ours changed its head, theirs gave it a line: the `{}` of ours'
  // header is opened and the comment after it goes to the closing line.
  const std::string base = "part \"p\" {\n  finish fine {}\n  units mm\n}\n";
  const std::string ours = "part \"p\" {\n  # how smooth\n  finish rough {}  # ours\n  units mm\n}\n";
  const std::string theirs = "part \"p\" {\n  finish fine {\n    passes 2\n  }\n  units inch\n}\n";
  std::size_t conflicts = 9;
  std::string got = merged(base, ours, theirs, &conflicts);
  CAD_CHECK(conflicts == 0);
  CAD_CHECK(got == "part \"p\" {\n  # how smooth\n  finish rough {\n    passes 2\n  }  # ours\n  units inch\n}\n");
  // Deeper, without a comment: the closing brace is indented like the statement.
  got = merged("part \"p\" {\n  op x \"a\" {\n    finish fine {}\n    depth 1\n  }\n}\n",
               "part \"p\" {\n  op x \"a\" {\n    finish rough {}\n    depth 1\n  }\n}\n",
               "part \"p\" {\n  op x \"a\" {\n    finish fine {\n      passes 2\n    }\n    depth 2\n  }\n}\n");
  CAD_CHECK(got == "part \"p\" {\n  op x \"a\" {\n    finish rough {\n      passes 2\n    }\n    depth 2\n  }\n}\n");
  // Both emptied a block in different ways: the open header stays open, with nothing in it; the
  // formatter closes it.
  got = merged("part \"p\" {\n  op x \"a\" {\n    depth 1\n    setup top\n  }\n}\n",
               "part \"p\" {\n  op x \"a\" {\n    depth 1\n  }\n}\n",
               "part \"p\" {\n  op x \"a\" {\n    setup top\n  }\n}\n");
  CAD_CHECK(got == "part \"p\" {\n  op x \"a\" {\n  }\n}\n");
  CAD_CHECK(canon(got) == "part \"p\" {\n  op x \"a\" {}\n}\n");
}

CAD_TEST(added_and_deleted) {
  // Ours added a parameter at the top and a comment at the end of the block; theirs added an op with
  // a comment above it at the end and deleted the face op.
  const std::string ours =
      "part \"p\" {\n  units mm\n  param wall = 2mm  # new\n\n  op face_mill \"top\" {\n    depth 1\n  }\n"
      "  op pocket \"slot\" {\n    setup top\n    depth 8\n    corner_radius 3\n  }\n  # ours' note at the end\n}\n";
  const std::string theirs =
      "part \"p\" {\n  units mm\n\n  op pocket \"slot\" {\n    setup top\n    depth 8\n    corner_radius 3\n  }\n"
      "\n  # a rib\n  op pocket \"rib\" {\n    depth 2\n  }\n}\n# theirs' end\n";
  std::size_t conflicts = 9;
  const std::string got = merged(kBase, ours, theirs, &conflicts);
  CAD_CHECK(conflicts == 0);
  CAD_CHECK(got ==
            "part \"p\" {\n  units mm\n  param wall = 2mm  # new\n"
            "  op pocket \"slot\" {\n    setup top\n    depth 8\n    corner_radius 3\n  }\n"
            "\n  # a rib\n  op pocket \"rib\" {\n    depth 2\n  }\n"
            "  # ours' note at the end\n}\n");
  // The lines after the root are ours' when the file is merged inside (theirs' end is not there).
  CAD_CHECK(canon(got) == got);
}

CAD_TEST(first_statement_from_theirs) {
  // The first statement of a block taken from theirs: its lines start right after theirs' `{`.
  const std::string ours = "part \"p\" {\n  units mm\n\n  op face_mill \"top\" {\n    depth 2\n  }\n"
                           "  op pocket \"slot\" {\n    setup top\n    depth 8\n    corner_radius 3\n  }\n}\n";
  const std::string theirs = "part \"p\" {\n\n  # inches now\n  units inch\n\n  op face_mill \"top\" {\n    depth 1\n  }\n"
                             "  op pocket \"slot\" {\n    setup top\n    depth 8\n    corner_radius 3\n  }\n}\n";
  // (format_file drops the blank line after `{`, so theirs' canonical text has none.)
  const std::string got = merged(kBase, ours, theirs);
  CAD_CHECK(got == "part \"p\" {\n  # inches now\n  units inch\n\n  op face_mill \"top\" {\n    depth 2\n  }\n"
                   "  op pocket \"slot\" {\n    setup top\n    depth 8\n    corner_radius 3\n  }\n}\n");
}

CAD_TEST(lines_after_the_root) {
  // Theirs changed the part's name (the root's head is theirs'), ours a line inside: the root is
  // merged inside, so the lines above it are theirs' (they travel with the header) and the lines
  // after it are ours'.
  const std::string ours = "# ours' top\npart \"p\" {\n  units inch\n}\n# ours' end\n";
  const std::string theirs = "# theirs' top\npart \"q\" {\n  units mm\n}\n# theirs' end\n";
  const std::string got = merged("part \"p\" {\n  units mm\n}\n", ours, theirs);
  CAD_CHECK(got == "# theirs' top\npart \"q\" {\n  units inch\n}\n# ours' end\n");
}

CAD_TEST(text_lines_split) {
  using Views = std::vector<std::string_view>;
  CAD_CHECK(d::detail::text_lines("").empty());
  CAD_CHECK(d::detail::text_lines("a\n") == Views({"a"}));
  CAD_CHECK(d::detail::text_lines("a\n\n  b\n") == Views({"a", "", "  b"}));
  CAD_CHECK(d::detail::text_lines("a\nb") == Views({"a", "b"}));  // a last line without its newline
  CAD_CHECK(d::detail::text_lines("\n") == Views({""}));
}

CAD_TEST(with_conflicts_ours_is_kept) {
  // A conflict keeps ours' statement; the text is still put together (the caller does not write it).
  std::size_t conflicts = 0;
  const std::string ours = "part \"p\" {\n  units mm\n  param w = 2\n}\n";
  const std::string got = merged("part \"p\" {\n  units mm\n  param w = 1\n}\n", ours,
                                 "part \"p\" {\n  units inch\n  param w = 3\n}\n", &conflicts);
  CAD_CHECK(conflicts == 1);
  CAD_CHECK(got == "part \"p\" {\n  units inch\n  param w = 2\n}\n");
}
