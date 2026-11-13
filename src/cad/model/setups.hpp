// setups.hpp — collect_setups(): the setup statements of one block of a parsed file, each with its
// name and its access direction — the axis along which a 3-axis mill reaches the part. The third step
// of the op list (docs/roadmap.md, "The critical path", item 2, after collect_ops and read_process);
// SPEC §4.3, and the mill_3axis process of the §5 MVP.
//
// A setup says how the machine gets at the part for the operations that name it:
//
//     setup top { access +Z }
//     op face_mill "top_face" { setup top; depth 1 }
//
// The access direction is the side the tool comes from: `access +Z` means the tool comes down from
// above along -Z, and the top of the stock is the face it meets first. The face-mill and pocket ops
// cut from that side, so an operation's setup decides which face its depth is measured from.
//
// Why only the six axis directions: phase 1 is the 3-axis mill (SPEC §5 MVP), whose tool reaches the
// part along one axis only, so a direction is a sign and an axis name — +X, -X, +Y, -Y, +Z, -Z — held
// as the exact unit vector along that axis. A direction pointing anywhere else belongs to a process
// that tilts the tool or the table, which is a later phase; here it is bad_access rather than a
// direction that would quietly mean something else.
//
// Why the sign is required: `access Z` names an axis and leaves the side unstated, and the two sides
// of a part are reached by different setups. Requiring the sign keeps one file meaning one setup.
//
// Why the check is on the tree and not the source text: the parser stores `+Z` as a Unary node with
// op '+' whose child is the Name `Z`, so `+ Z` and `(+Z)` build the same tree and are the same
// statement; the formatter writes all three `+Z`. Matching characters would reject spellings the
// file means identically.
//
// Why a setup has a name and why it must be unique in the block: operations refer to their setup by
// name (`setup top`), resolved against this list by a later task, so a name used twice would leave an
// operation's setup undecided. A name follows the base-name rule of op names (T-118) — a non-empty
// run of a-z, 0-9 and '_' not starting with a digit, without "stock" and without a range — so it is
// spelled and referenced like every other name in the file.
//
// Why other statements are skipped: only `setup` statements of the block and only `access` statements
// inside one are this file's business. Fixtures and datums inside a setup block belong to later tasks,
// and statements around the setups are the part's own (ops, params, the file's settings), so each is
// left for the code that knows what it means rather than being guessed at or rejected here. Only
// direct children are walked: a block's statements are its own, as in collect_params.
//
// The walk and the order of its checks are written above collect_setups. The first failing statement
// stops it and gives exactly one error (D-004: same input, same diagnostic), with the list empty
// rather than a prefix a caller might mistake for the part's setups, and stmt the statement to fix —
// with the parser's positions, a line of the file.
//
// Cost: O(setups^2) name comparisons — each new name against the ones already collected — plus the
// statements walked. Reads its inputs only and allocates only the result, so it is safe to call
// concurrently on shared read-only trees. No tolerance: a direction is one of six exact vectors.
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/ast.hpp"
#include "cad/lang/parser.hpp"
#include "cad/math/vec3.hpp"

namespace cad::model {

// One setup: its name, its access direction as an exact unit vector along one axis ({0, 0, 1} for
// +Z, {-1, 0, 0} for -X, ...), and its statement.
struct SetupRecord {
  std::string name;
  cad::math::Vec3 access{0.0, 0.0, 0.0};
  cad::lang::StmtId stmt = 0;
};

// Why collect_setups stopped. none on success.
enum class SetupsError : std::uint8_t {
  none,
  bad_form,          // the setup statement is not exactly `setup <Name> { ... }`: see collect_setups
  bad_name,          // the name is not a lowercase identifier (detail::setup_name_ok)
  duplicate,         // the name is the name of an earlier setup of the block (stmt = the later one)
  no_access,         // the setup block has no access statement (stmt = the setup statement)
  duplicate_access,  // a second access statement in the setup block (stmt = the second)
  bad_access,        // the access statement is not exactly `access <sign><axis>`: see collect_setups
};

// The result of collect_setups. On success error == none, setups in file order, stmt 0. Otherwise
// setups is empty and stmt is the statement with the error.
struct SetupsResult {
  SetupsError error = SetupsError::none;
  std::vector<SetupRecord> setups;
  cad::lang::StmtId stmt = 0;
};

namespace detail {

// True when text is a non-empty run of the characters a-z, 0-9 and '_' whose first character is not a
// digit (the base-name rule of op names, T-118, without "stock" and without a range). An empty view
// and a view holding any other character give false.
inline bool setup_name_ok(std::string_view text) noexcept {
  if (text.empty()) return false;
  if (text[0] >= '0' && text[0] <= '9') return false;
  for (const char c : text) {
    const bool ok = (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_';
    if (!ok) return false;
  }
  return true;
}

}  // namespace detail

// The setup statements of block `block` (a statement id of `tree`; normally tree.root, the part).
// For each id in tree.statements[block].body, in order (direct children only), with
// s = tree.statements[same id] and s.keyword == "setup" (other statements are skipped):
//   1. bad_form unless s.args.size() == 1, the argument is a Name, !s.has_value and s.has_block.
//   2. bad_name unless detail::setup_name_ok(the Name's text).
//   3. duplicate when an earlier setup of the block has the same name (stmt = this one).
//   4. A = the direct children of s.body with keyword "access", in order (other statements in the
//      setup block are skipped: fixtures and datums come later). None: no_access at id. A second one:
//      duplicate_access at its id.
//   5. With k the access statement: bad_access at k unless k.args.size() == 1, !k.has_value,
//      !k.has_block, the argument u is a Unary with op '+' or '-', and u's child is a Name with text
//      "X", "Y" or "Z" (uppercase, exactly). access = the unit vector along that axis, negated for
//      '-' — built from 1.0 and -1.0 directly, with no arithmetic on them, so nothing is rounded.
//   6. append SetupRecord{name, access, id}.
// The first failure stops the walk: error and stmt are set and setups is cleared, so a call gives one
// error and no setups rather than a partial list. A setup with no access statement is an error, not a
// setup with a zero direction: SetupRecord::access's default is what a record with no direction
// written in the file would look like, and no collected setup looks like that.
// Takes no tolerance: a direction is one of six exact vectors and nothing here compares doubles.
// Precondition: block and every id reachable from it index the tree's vectors (the parser guarantees
// it). Not checked.
// Cost: O(n^2) name comparisons for n setups plus the statements walked. Reads its inputs only.
inline SetupsResult collect_setups(const cad::lang::SyntaxTree& tree, cad::lang::StmtId block) {
  SetupsResult out;
  const auto fail = [&](SetupsError e, cad::lang::StmtId at) {
    out.error = e;
    out.stmt = at;
    out.setups.clear();
    return out;
  };
  for (const cad::lang::StmtId id : tree.statements[block].body) {
    const cad::lang::Statement& s = tree.statements[id];
    if (s.keyword != "setup") continue;
    // 1: the shape of the statement. The args check comes first so args[0] is only read with one arg.
    if (s.args.size() != 1 || tree.exprs[s.args[0]].kind != cad::lang::ExprKind::Name || s.has_value ||
        !s.has_block) {
      return fail(SetupsError::bad_form, id);
    }
    // 2: the name.
    const std::string name = tree.exprs[s.args[0]].text;
    if (!detail::setup_name_ok(name)) return fail(SetupsError::bad_name, id);
    // 3: a name already used by an earlier setup of the block.
    for (const SetupRecord& r : out.setups) {
      if (r.name == name) return fail(SetupsError::duplicate, id);
    }
    // 4: the one access statement of the setup block.
    cad::lang::StmtId access_stmt = 0;
    bool found_access = false;
    for (const cad::lang::StmtId k : s.body) {
      if (tree.statements[k].keyword != "access") continue;
      if (found_access) return fail(SetupsError::duplicate_access, k);
      found_access = true;
      access_stmt = k;
    }
    if (!found_access) return fail(SetupsError::no_access, id);
    // 5: `access <sign><axis>`.
    const cad::lang::Statement& a = tree.statements[access_stmt];
    if (a.args.size() != 1 || a.has_value || a.has_block) return fail(SetupsError::bad_access, access_stmt);
    const cad::lang::Expr& u = tree.exprs[a.args[0]];
    if (u.kind != cad::lang::ExprKind::Unary || (u.op != '+' && u.op != '-') ||
        u.children.size() != 1) {
      return fail(SetupsError::bad_access, access_stmt);
    }
    const cad::lang::Expr& axis = tree.exprs[u.children[0]];
    if (axis.kind != cad::lang::ExprKind::Name) return fail(SetupsError::bad_access, access_stmt);
    cad::math::Vec3 access{0.0, 0.0, 0.0};
    const double sign = (u.op == '-') ? -1.0 : 1.0;
    if (axis.text == "X") {
      access.x = sign;
    } else if (axis.text == "Y") {
      access.y = sign;
    } else if (axis.text == "Z") {
      access.z = sign;
    } else {
      return fail(SetupsError::bad_access, access_stmt);
    }
    // 6: keep it.
    out.setups.push_back(SetupRecord{name, access, id});
  }
  return out;
}

}  // namespace cad::model
