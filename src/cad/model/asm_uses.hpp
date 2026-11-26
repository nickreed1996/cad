// asm_uses.hpp — collect_uses(): the `use part` statements of one block of a parsed assembly file,
// each with the name it introduces, the part file it names and the revision it pins. The first piece
// of assemblies (SPEC §6.1, D-031); the reader for `instance` statements comes later and resolves
// against this list.
//
// An assembly file lists the part files it uses:
//
//     assembly "enclosure" {
//       use part bracket from "parts/bracket.part" rev "v1.2"
//       use part lid from "lid.part"
//     }
//
// -> two records: {bracket, "parts/bracket.part", rev "v1.2"}, {lid, "lid.part", no rev}.
//
// The form is `use part <name> from "<path>"`, optionally followed by `rev "<text>"`, and nothing
// else: no `= value`, no block.
//
// Why the statement grammar as it is (D-031): an assembly file is written with the same statements as
// a part file, so `use` is an ordinary keyword statement and its parts ordinary arguments. The
// revision is the word `rev` and a string rather than `@ v1.2`: no new token is needed, and a revision
// changes in a diff like any other argument.
//
// Why the name must be a lowercase identifier: an instance refers to its part by that name
// (`instance bracket "left"`), so it has to be spellable as an identifier. The rule is the one setup
// names use (detail::setup_name_ok), which is why this file includes setups.hpp: one rule for every
// name that a later statement refers to, and — the rule having no capitals — no name that collides
// with the reserved capital names (X, Y, Z).
//
// Why the path is kept as written: it is relative to the assembly file, and the code that opens it
// resolves it against that file's own directory, so keeping the text keeps that resolution exact. A
// leading '/' and any backslash are refused: an absolute path and a backslash separator mean
// different things on different machines, and a file must mean the same on every machine and in every
// checkout (SPEC §7: files are version-controlled text). The `.part` ending is required because the
// statement says `use part`: the file it names has to be a part file.
//
// Why a revision is text and why an empty one is refused: recording it as text defers what it resolves
// to (D-031), and `rev ""` pins nothing — it says nothing an absent rev does not.
//
// Why a name may not repeat and a path may: names are what instances refer to, so two `use` statements
// of one block with the same name would leave an instance's part undecided. Two names for one file are
// a legitimate way to organize a large assembly.
//
// The order of the checks, and what is skipped, are written above collect_uses. The first failing
// statement stops the walk and gives exactly one error (D-004: same input, same diagnostic), with the
// list empty rather than a prefix a caller might mistake for the assembly's uses, and stmt the
// statement to fix — with the parser's positions, a line of the file.
//
// Cost: O(statements × uses) — the statements of the block walked once, each new name against the
// names already collected — and it allocates only the result. Reads the tree only, so it is safe to
// call concurrently on shared read-only trees. No tolerance: nothing here compares doubles.
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/ast.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/setups.hpp"

namespace cad::model {

// One `use part` statement: the name it introduces (what an instance refers to), the part file as
// written in the file (relative to the assembly file), the pinned revision, and the statement.
struct UseRecord {
  std::string name;            // the name instances refer to
  std::string path;            // the part file, as written
  std::string rev;             // the pinned revision, "" when there is none
  bool has_rev = false;        // false when the statement has no rev, and then rev is ""
  cad::lang::StmtId stmt = 0;  // the use statement
};

// Why collect_uses stopped. none on success.
enum class UsesError : std::uint8_t {
  none,       // 0
  bad_form,   // 1  not `use part <name> from "<path>"` with an optional `rev "<text>"`
  bad_name,   // 2  the name is not a lowercase identifier (detail::setup_name_ok)
  duplicate,  // 3  the name of an earlier use statement of the block (stmt = the later one)
  bad_path,   // 4  see detail::use_path_ok
  bad_rev,    // 5  `rev ""`
};

// The result of collect_uses. On success error == none, uses in file order, stmt 0. Otherwise uses is
// empty and stmt is the statement with the error.
struct UsesResult {
  UsesError error = UsesError::none;
  std::vector<UseRecord> uses;
  cad::lang::StmtId stmt = 0;
};

namespace detail {

// True when p is usable as a part path as written: longer than 5 characters (so something precedes
// the ending) with its last 5 exactly ".part" — case-sensitive, compared byte by byte — not starting
// with '/', and holding no backslash. An empty view and any other spelling give false.
inline bool use_path_ok(std::string_view p) noexcept {
  if (p.size() <= 5) return false;
  if (p.compare(p.size() - 5, 5, ".part") != 0) return false;
  if (p.front() == '/') return false;
  for (const char c : p) {
    if (c == '\\') return false;
  }
  return true;
}

}  // namespace detail

// The `use part` statements of block `block` (a statement id of `tree`; normally tree.root, the
// assembly). Takes the tree read-only; block is only indexed, never changed. For each id in
// tree.statements[block].body, in order (direct children only), with s = tree.statements[same id] and
// s.keyword == "use" (any other statement is skipped, and a nested block is not searched):
//   1. Form. With n = s.args.size(): bad_form unless n is 4 or 6 and !s.has_value and !s.has_block;
//      and unless args[0] is a Name with text "part", args[1] a Name (any text), args[2] a Name with
//      text "from" and args[3] a String. With n == 6 also bad_form unless args[4] is a Name with text
//      "rev" and args[5] a String.
//   2. bad_name unless detail::setup_name_ok(args[1]'s text), taken as the name.
//   3. duplicate when an earlier record of this block has the same name (stmt = this statement).
//   4. bad_path unless detail::use_path_ok(args[3]'s text), taken as the path.
//   5. With n == 6: bad_rev when args[5]'s text is empty; otherwise rev = that text, has_rev = true.
//      With n == 4: rev "" and has_rev false.
//   6. append UseRecord{name, path, rev, has_rev, id}.
// The first failure stops the walk: error and stmt are set and uses is cleared, so a call gives one
// error and no uses rather than a partial list; on success error is none and stmt 0. Two statements
// may name the same path under different names.
// Precondition: block < tree.statements.size(), and every id in the tree indexes it as the parser
// guarantees. Not checked.
// Cost: O(statements × uses) — each new name against the names already collected. Reads its inputs
// only. Takes no tolerance: nothing here compares doubles.
inline UsesResult collect_uses(const cad::lang::SyntaxTree& tree, cad::lang::StmtId block) {
  UsesResult out;
  const auto fail = [&](UsesError e, cad::lang::StmtId at) {
    out.error = e;
    out.stmt = at;
    out.uses.clear();
    return out;
  };
  const auto named = [&](cad::lang::ExprId e, std::string_view want) {
    const cad::lang::Expr& x = tree.exprs[e];
    return x.kind == cad::lang::ExprKind::Name && x.text == want;
  };
  for (const cad::lang::StmtId id : tree.statements[block].body) {
    const cad::lang::Statement& s = tree.statements[id];
    if (s.keyword != "use") continue;
    // 1: form.
    const std::size_t n = s.args.size();
    if ((n != 4 && n != 6) || s.has_value || s.has_block) return fail(UsesError::bad_form, id);
    const auto is_string = [&](cad::lang::ExprId e) {
      return tree.exprs[e].kind == cad::lang::ExprKind::String;
    };
    if (!named(s.args[0], "part") ||
        tree.exprs[s.args[1]].kind != cad::lang::ExprKind::Name || !named(s.args[2], "from") ||
        !is_string(s.args[3])) {
      return fail(UsesError::bad_form, id);
    }
    if (n == 6 && (!named(s.args[4], "rev") || !is_string(s.args[5]))) {
      return fail(UsesError::bad_form, id);
    }
    // 2: name.
    const std::string name = tree.exprs[s.args[1]].text;
    if (!detail::setup_name_ok(name)) return fail(UsesError::bad_name, id);
    // 3: a name an earlier use of the block already used.
    for (const UseRecord& r : out.uses) {
      if (r.name == name) return fail(UsesError::duplicate, id);
    }
    // 4: path.
    const std::string path = tree.exprs[s.args[3]].text;
    if (!detail::use_path_ok(path)) return fail(UsesError::bad_path, id);
    // 5: revision.
    std::string rev;
    bool has_rev = false;
    if (n == 6) {
      rev = tree.exprs[s.args[5]].text;
      has_rev = true;
      if (rev.empty()) return fail(UsesError::bad_rev, id);
    }
    // 6: keep it.
    out.uses.push_back(UseRecord{name, path, rev, has_rev, id});
  }
  return out;
}

}  // namespace cad::model
