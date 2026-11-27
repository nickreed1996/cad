// path_text.hpp — brings the TEXT of a path to one spelling, so a command can tell whether two paths
// name the same file (D-042). `cad diff` needs this to check a `use` statement of an assembly against
// the part file being diffed: the two can be spelled differently ("asm/../parts/a.part" and
// "./parts/a.part") and mean one file.
//
// normal_path looks at the text only; '/' is the only separator. The rules, in order:
//   1. absolute = the path starts with '/'.
//   2. Split the path at every '/' and go through the parts in order, keeping a list:
//      - an empty part or "." : skipped;
//      - ".." : when the list is not empty and its last entry is not "..", remove that last entry;
//        otherwise, when the path is not absolute, append ".."; when it is absolute, skip it (the
//        parent of the root is the root);
//      - any other part (including names such as "...", ".hidden", "..a") : appended.
//   3. The result is "/" when absolute (else nothing), then the list joined with single '/'. No
//      trailing '/'.
//   4. When that result is empty (a relative path with nothing left), the result is ".".
//
//   "./parts//a.part" -> "parts/a.part"      "asm/../parts/a.part" -> "parts/a.part"
//   "a/../../b"       -> "../b"              "/a/../../b"          -> "/b"
//   "parts/sub/"      -> "parts/sub"         "" , "." , "a/.."     -> "."
//   "/" , "///" , "/.."  -> "/"              "a\\..\\b"            -> unchanged
//
// Why these rules:
// - Text only, no file system: the comparison must give the same answer on every machine and for a
//   file that no longer exists (the old side of a diff), so links are not followed and nothing is
//   looked up. Two spellings that differ only through a symbolic link compare different; that is
//   accepted (D-042).
// - '/' only: part and assembly files write their paths with '/' (D-036), and a backslash is a legal
//   character in a file name where these files are used.
// - No case folding: file systems differ, and treating `A.part` and `a.part` as one would hide a real
//   mistake on the ones that tell them apart.
// - A leading ".." stays in a relative path: dropping it would make `../a` and `a` the same file.
// - "." for nothing left, not "": an empty path means "no path" elsewhere in the program.
//
// Cost: O(length of the path) — one pass over the text, then the join. Thread safety: reads its
// argument, allocates only what it returns; safe to call from several threads at once.
// Only <cstddef>, <string>, <string_view>, <vector>.
#pragma once

#include <cstddef>
#include <string>
#include <string_view>
#include <vector>

namespace cad::cli {

// Brings the text of one path to the single spelling described in the file header.
// `path`: the path as written; '/' is its only separator, a backslash is an ordinary character.
// Returns the normalised text: never empty ("." for a relative path with nothing left, "/" for an
// absolute one), never with a trailing '/' except that bare "/". Applying it again changes nothing.
inline std::string normal_path(std::string_view path) {
  const bool absolute = (!path.empty() && path.front() == '/');
  std::vector<std::string_view> parts;
  std::size_t i = 0;
  while (i < path.size()) {
    const std::size_t slash = path.find('/', i);
    const std::size_t end = (slash == std::string_view::npos) ? path.size() : slash;
    const std::string_view part = path.substr(i, end - i);
    if (part == "..") {
      if (!parts.empty() && parts.back() != "..")
        parts.pop_back();
      else if (!absolute)
        parts.push_back(part);
    } else if (!part.empty() && part != ".") {
      parts.push_back(part);
    }
    i = end + 1;
  }
  std::string out = absolute ? std::string("/") : std::string();
  for (std::size_t k = 0; k < parts.size(); ++k) {
    if (k != 0) out += '/';
    out += parts[k];
  }
  if (out.empty()) out = '.';
  return out;
}

// Tells whether two spellings name one path: normal_path(a) == normal_path(b).
// `a`, `b`: the two paths as written. Text only, so a symbolic link is not followed and case is not
// folded. Returns true when the two normalise to the same text.
inline bool same_path(std::string_view a, std::string_view b) {
  return normal_path(a) == normal_path(b);
}

}  // namespace cad::cli
