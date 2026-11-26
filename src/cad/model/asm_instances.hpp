// asm_instances.hpp — collect_instances(): the `instance` statements of one block of a parsed
// assembly file, each with the part it is a copy of, its own name, the three position expressions and
// the rotation it asks for. The second piece of assemblies (SPEC §6.1, D-031, D-032); a later task
// turns the expressions into a transform.
//
// An instance statement places one copy of a used part:
//
//     assembly "enclosure" {
//       use part bracket from "parts/bracket.part"
//       instance bracket "left" at(0, 0, 0)
//       instance bracket "right" at(200, 0, 0) rotate(Z, 180deg)
//     }
//
// -> two records: {left, use 0, no rotation}, {right, use 0, axis 2 (Z), angle = the node 180deg}.
//
// The form is `instance <part> "<name>" at(x, y, z)`, optionally followed by `rotate(X|Y|Z, angle)`,
// and nothing else: no `= value`, no block. <part> must be the name of a `use` statement of the block
// (it is matched against the UseRecord list the caller passes); the three arguments of `at` and the
// angle of `rotate` are kept as expression node ids, never evaluated here.
//
// Why the position and the rotation are calls (D-032): the arguments of a statement are expressions
// set side by side, so `rotate Z -90deg` is the two arguments `rotate` and `Z - 90deg` — a
// subtraction, not an axis and an angle. Inside a call's brackets a sign cannot leak into its
// neighbour. A statement written the other way is refused as bad_form rather than misread.
//
// Why `at` is required: an instance with no position would stack silently on the origin.
//
// Why the name must be a lowercase identifier: mates refer to an instance's faces as
// `left.mount[1].bore`, so the name has to be spellable as an identifier. The rule is the one setup
// names use (detail::setup_name_ok), the same rule collect_uses takes for a part's name. An instance's
// name is unique among the instances of the block; it may equal a part's name — `instance lid "lid"`
// is fine — because the two are different things and appear in different places.
//
// Why the axis is a capital X, Y or Z: those are the axis names the rest of the language uses, as in
// `access +Z` and `axis Z`. This version reads one rotation, so a second call is bad_form.
//
// Why named arguments are refused: `at(z: 1, x: 0, y: 0)` states the axes out of order, and this
// reader keeps the three arguments by position; accepting it would let a call mean something other
// than the position its argument order says.
//
// Why the expressions are kept as node ids: evaluating them needs the assembly's parameters and units,
// which is a later task.
//
// The order of the checks, and what is skipped, are written above collect_instances. The first failing
// statement stops the walk and gives exactly one error (D-004: same input, same diagnostic), with the
// list empty rather than a prefix a caller might mistake for the assembly's instances, and stmt the
// statement to fix — with the parser's positions, a line of the file.
//
// Cost: O(statements × (uses + instances)) — the statements of the block walked once, each part name
// against the uses and each new name against the names already collected — and it allocates only the
// result. Reads the tree and `uses` only, so it is safe to call concurrently on shared read-only
// inputs. No tolerance: nothing here compares doubles.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/ast.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/asm_uses.hpp"
#include "cad/model/setups.hpp"

namespace cad::model {

// One `instance` statement: the name it gives the copy, which use statement names the part, the three
// position expressions, the rotation, and the statement.
struct InstanceRecord {
  std::string name;                         // the instance's own name
  std::size_t use = 0;                      // index into `uses`: the part it is a copy of
  std::array<cad::lang::ExprId, 3> at{};    // the three arguments of at(...), not evaluated
  bool has_rotate = false;                  // false when the statement has no rotate call
  std::uint8_t axis = 0;                    // 0 = X, 1 = Y, 2 = Z; meaningful with has_rotate
  cad::lang::ExprId angle = 0;              // the second argument of rotate(...); with has_rotate
  cad::lang::StmtId stmt = 0;               // the instance statement
};

// Why collect_instances stopped. none on success.
enum class InstancesError : std::uint8_t {
  none,          // 0
  bad_form,      // 1  not `instance <part> "<name>" <call> [<call>]`
  unknown_part,  // 2  <part> is not the name of a use statement
  bad_name,      // 3  the name is not a lowercase identifier
  duplicate,     // 4  the name of an earlier instance of the block (stmt = the later one)
  bad_at,        // 5  the first call is not at(x, y, z)
  bad_rotate,    // 6  the second call is not rotate(X|Y|Z, angle)
};

// The result of collect_instances. On success error == none, instances in file order, stmt 0.
// Otherwise instances is empty and stmt is the statement with the error.
struct InstancesResult {
  InstancesError error = InstancesError::none;
  std::vector<InstanceRecord> instances;
  cad::lang::StmtId stmt = 0;
};

// The `instance` statements of block `block` (a statement id of `tree`; normally tree.root, the
// assembly), resolved against `uses` (the block's UseRecords, in the order collect_uses returns them).
// Takes the tree and `uses` read-only; block is only indexed, never changed. For each id in
// tree.statements[block].body, in order (direct children only), with s = tree.statements[same id] and
// s.keyword == "instance" (any other statement is skipped, and a nested block is not searched):
//   1. Form. With n = s.args.size(): bad_form unless n is 3 or 4 and !s.has_value and !s.has_block;
//      and unless args[0] is a Name, args[1] a String and args[2] a Call. With n == 4 also bad_form
//      unless args[3] is a Call.
//   2. unknown_part unless some uses[i].name equals args[0]'s text; the part is that i.
//   3. bad_name unless detail::setup_name_ok(args[1]'s text), taken as the name.
//   4. duplicate when an earlier record of this block has the same name (stmt = this statement).
//   5. bad_at unless args[2] is a positional call of "at" with 3 arguments; the three position
//      expressions are its arguments, in the order written.
//   6. With n == 4: bad_rotate unless args[3] is a positional call of "rotate" with 2 arguments and
//      its first argument a Name whose text is exactly "X", "Y" or "Z" (axis 0, 1, 2); the angle is
//      its second argument. With n == 3: has_rotate false.
//   7. append InstanceRecord{name, use, at, has_rotate, axis, angle, id}.
// A call of W with K arguments is an Expr of kind Call with children = {callee, arg0, ..., argK-1},
// whose callee is a Name with text W and whose arg_names entries are all empty — a named argument
// (`at(z: 1, ...)`) is not one.
// The first failure stops the walk: error and stmt are set and instances is cleared, so a call gives
// one error and no instances rather than a partial list; on success error is none and stmt 0.
// Precondition: block < tree.statements.size(), and every id in the tree indexes it as the parser
// guarantees. Not checked.
// Cost: O(statements × (uses + instances)). Reads its inputs only. Takes no tolerance: nothing here
// compares doubles.
inline InstancesResult collect_instances(const cad::lang::SyntaxTree& tree, cad::lang::StmtId block,
                                         std::span<const UseRecord> uses) {
  InstancesResult out;
  const auto fail = [&](InstancesError e, cad::lang::StmtId id) {
    out.error = e;
    out.stmt = id;
    out.instances.clear();
    return out;
  };
  const auto kind_of = [&](cad::lang::ExprId e) { return tree.exprs[e].kind; };
  // True when e is a positional call of w with k arguments.
  const auto call_ok = [&](cad::lang::ExprId e, std::string_view w, std::size_t k) {
    const cad::lang::Expr& c = tree.exprs[e];
    if (c.kind != cad::lang::ExprKind::Call) return false;
    if (c.children.size() != k + 1) return false;
    const cad::lang::Expr& callee = tree.exprs[c.children[0]];
    if (callee.kind != cad::lang::ExprKind::Name || callee.text != w) return false;
    for (const std::string& a : c.arg_names) {
      if (!a.empty()) return false;
    }
    return true;
  };
  for (const cad::lang::StmtId id : tree.statements[block].body) {
    const cad::lang::Statement& s = tree.statements[id];
    if (s.keyword != "instance") continue;
    // 1: form.
    const std::size_t n = s.args.size();
    if ((n != 3 && n != 4) || s.has_value || s.has_block) return fail(InstancesError::bad_form, id);
    if (kind_of(s.args[0]) != cad::lang::ExprKind::Name ||
        kind_of(s.args[1]) != cad::lang::ExprKind::String ||
        kind_of(s.args[2]) != cad::lang::ExprKind::Call) {
      return fail(InstancesError::bad_form, id);
    }
    if (n == 4 && kind_of(s.args[3]) != cad::lang::ExprKind::Call) {
      return fail(InstancesError::bad_form, id);
    }
    // 2: the part it copies.
    const std::string part = tree.exprs[s.args[0]].text;
    std::size_t use_index = 0;
    bool found = false;
    for (std::size_t i = 0; i < uses.size(); ++i) {
      if (uses[i].name == part) {
        use_index = i;
        found = true;
        break;
      }
    }
    if (!found) return fail(InstancesError::unknown_part, id);
    // 3: name.
    const std::string name = tree.exprs[s.args[1]].text;
    if (!detail::setup_name_ok(name)) return fail(InstancesError::bad_name, id);
    // 4: a name an earlier instance of the block already used.
    for (const InstanceRecord& r : out.instances) {
      if (r.name == name) return fail(InstancesError::duplicate, id);
    }
    // 5: the position, kept as three unevaluated expressions.
    if (!call_ok(s.args[2], "at", 3)) return fail(InstancesError::bad_at, id);
    const cad::lang::Expr& at_call = tree.exprs[s.args[2]];
    const std::array<cad::lang::ExprId, 3> positions{at_call.children[1], at_call.children[2],
                                                     at_call.children[3]};
    // 6: the rotation, when the statement asks for one.
    bool has_rotate = false;
    std::uint8_t axis = 0;
    cad::lang::ExprId angle = 0;
    if (n == 4) {
      if (!call_ok(s.args[3], "rotate", 2)) return fail(InstancesError::bad_rotate, id);
      const cad::lang::Expr& rot_call = tree.exprs[s.args[3]];
      const cad::lang::Expr& axis_expr = tree.exprs[rot_call.children[1]];
      if (axis_expr.kind != cad::lang::ExprKind::Name) return fail(InstancesError::bad_rotate, id);
      if (axis_expr.text == "X") {
        axis = 0;
      } else if (axis_expr.text == "Y") {
        axis = 1;
      } else if (axis_expr.text == "Z") {
        axis = 2;
      } else {
        return fail(InstancesError::bad_rotate, id);
      }
      has_rotate = true;
      angle = rot_call.children[2];
    }
    // 7: keep it.
    out.instances.push_back(
        InstanceRecord{name, use_index, positions, has_rotate, axis, angle, id});
  }
  return out;
}

}  // namespace cad::model
