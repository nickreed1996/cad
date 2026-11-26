// asm_mates.hpp — collect_mates(): the `mate` statements of one block of a parsed assembly file, each
// with its kind and, for both sides, which instance it names and the face of that instance's part it
// names (SPEC §6.2, D-034). A later task checks the mates against the parts, once they are loaded.
//
// A mate statement says two faces of two different instances are to be concentric or coincident:
//
//     instance box "base" at(0, 0, 0)
//     instance cover "lid" at(0, 0, 40)
//     mate concentric(base.mount[1].bore, lid.hole[1].bore)
//
// -> one record: concentric, a = {instance 0, "mount[1].bore"}, b = {instance 1, "hole[1].bore"}.
//
// The form is `mate <kind>(<ref>, <ref>)` and nothing else: no `= value`, no block, two positional
// arguments whose callee is a name spelled "concentric" or "coincident".
//
// Why everything before the first '.' is the instance (D-034): an instance's name is a lowercase
// identifier (D-032) and so never contains a dot, so the split is unambiguous. Everything after that
// dot is the part's own face name, spelled as `cad names` prints it. The split is done on the text of
// the whole argument because face_ref_text removes the spaces a formatter may put inside a bracket —
// `base.slot.corner[+X + Y]` is read as "base.slot.corner[+X+Y]" — and only the first dot separates
// the two.
//
// The two kinds: concentric — two round faces share an axis; coincident — two plane faces lie in one
// plane. A callee that spells neither is an error, not a statement to skip: a mate nobody checks would
// look checked.
//
// Why a mate naming one instance twice is refused: a mate relates two parts, and a part cannot be
// mated to itself.
//
// What is NOT done here. The face names are not looked up — that needs the instance's part built, a
// later task — so a mate whose face name is misspelled passes this reader. Nothing is checked against
// the positions the instances have: a mate is a statement checked against those positions, and no
// solver moves anything (D-034 point 5).
//
// The order of the checks is written above collect_mates. The first failing statement stops the walk
// and gives exactly one error (D-004), with the list empty rather than a prefix a caller might mistake
// for the assembly's mates, and stmt the statement to fix.
//
// Cost: O(statements × instances) — the statements of the block walked once, each side's instance name
// against the names already collected — and it allocates only the result. Reads the tree and
// `instances` only, so it is safe to call concurrently on shared read-only inputs. No tolerance:
// nothing here compares doubles.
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
#include "cad/model/asm_instances.hpp"
#include "cad/model/edge_ref.hpp"

namespace cad::model {

// What a mate asks of its two faces.
enum class MateKind : std::uint8_t {
  concentric,  // 0  two round faces share an axis
  coincident,  // 1  two plane faces lie in one plane
};

// One side of a mate: which instance, which face of that instance's part.
struct MateSide {
  std::size_t instance = 0;     // index into `instances`
  std::string face;             // the face's name in that instance's part, e.g. "mount[1].bore"
  cad::lang::ExprId expr = 0;   // the reference as written (the call's argument)
};

// One `mate` statement.
struct MateRecord {
  MateKind kind = MateKind::concentric;  // what the callee names
  MateSide a;                            // the first argument
  MateSide b;                            // the second
  cad::lang::StmtId stmt = 0;            // the mate statement
};

// Why collect_mates stopped. none on success.
enum class MatesError : std::uint8_t {
  none,              // 0
  bad_form,          // 1  not `mate <name>(<ref>, <ref>)`
  unknown_kind,      // 2  the name is not a mate kind (expr = the callee)
  bad_ref,           // 3  a reference is not `<instance>.<face>` (expr = that argument)
  unknown_instance,  // 4  no instance has that name (expr = that argument)
  same_instance,     // 5  both sides name the same instance (expr = the call)
};

// The result of collect_mates. On success error == none, mates in file order, stmt 0 and expr 0.
// Otherwise mates is empty, stmt is the statement with the error and expr the expression at fault.
struct MatesResult {
  MatesError error = MatesError::none;
  std::vector<MateRecord> mates;
  cad::lang::StmtId stmt = 0;
  cad::lang::ExprId expr = 0;
};

// The `mate` statements of block `block` (a statement id of `tree`; normally tree.root, the assembly),
// resolved against `instances` (the block's InstanceRecords, in the order collect_instances returns
// them). Takes the tree and `instances` read-only; block is only indexed, never changed. For each id in
// tree.statements[block].body, in order (direct children only), with s = tree.statements[same id] and
// s.keyword == "mate" (any other statement is skipped, and a nested block is not searched):
//   1. bad_form with expr 0 unless s has exactly one argument, no value and no block.
//   2. With call = tree.exprs[s.args[0]]: bad_form with expr = s.args[0] unless call is a call with
//      exactly two arguments (children = {callee, arg0, arg1}), every entry of call.arg_names empty
//      (a named argument is not one), and its callee a Name.
//   3. unknown_kind unless the callee's text is exactly "concentric" or "coincident", which give the
//      kind.
//   4. For the first argument (side a) and then the second (side b), with e = that argument's id, and
//      text = face_ref_text(tree.exprs, e): bad_ref when text has no '.' or it is its last character;
//      unknown_instance when no instances[i].name equals text.substr(0, dot) exactly. The side is
//      {i, text.substr(dot + 1), e}.
//   5. same_instance when both sides name the same instance.
//   6. append MateRecord{kind, a, b, id}.
// The first failure stops the walk: error, stmt and expr are set and mates is cleared, so a call gives
// one error and no mates rather than a partial list; on success error is none and stmt and expr are 0.
// Precondition: block < tree.statements.size(), and every id in the tree indexes it as the parser
// guarantees. Not checked.
// Cost: O(statements × instances). Reads its inputs only. Takes no tolerance: nothing here compares
// doubles.
inline MatesResult collect_mates(const cad::lang::SyntaxTree& tree, cad::lang::StmtId block,
                                 std::span<const InstanceRecord> instances) {
  MatesResult out;
  const auto fail = [&](MatesError e, cad::lang::StmtId id, cad::lang::ExprId x) {
    out.error = e;
    out.stmt = id;
    out.expr = x;
    out.mates.clear();
    return out;
  };
  // True when name spells one of the two mate kinds; kind is it then.
  const auto kind_of = [](std::string_view name, MateKind& kind) {
    if (name == "concentric") {
      kind = MateKind::concentric;
      return true;
    }
    if (name == "coincident") {
      kind = MateKind::coincident;
      return true;
    }
    return false;
  };
  for (const cad::lang::StmtId id : tree.statements[block].body) {
    const cad::lang::Statement& s = tree.statements[id];
    if (s.keyword != "mate") continue;
    // 1: one argument, no value, no block.
    if (s.args.size() != 1 || s.has_value || s.has_block) return fail(MatesError::bad_form, id, 0);
    // 2: a positional call of a name with two arguments.
    const cad::lang::ExprId call_id = s.args[0];
    const cad::lang::Expr& call = tree.exprs[call_id];
    if (call.kind != cad::lang::ExprKind::Call || call.children.size() != 3) {
      return fail(MatesError::bad_form, id, call_id);
    }
    for (const std::string& arg_name : call.arg_names) {
      if (!arg_name.empty()) return fail(MatesError::bad_form, id, call_id);
    }
    const cad::lang::Expr& callee = tree.exprs[call.children[0]];
    if (callee.kind != cad::lang::ExprKind::Name) return fail(MatesError::bad_form, id, call_id);
    // 3: the kind.
    MateKind kind = MateKind::concentric;
    if (!kind_of(callee.text, kind)) return fail(MatesError::unknown_kind, id, call.children[0]);
    // 4: both sides, the first one checked before the second is looked at.
    std::array<MateSide, 2> sides{};
    for (std::size_t k = 0; k < sides.size(); ++k) {
      const cad::lang::ExprId e = call.children[k + 1];
      const std::string text = face_ref_text(tree.exprs, e);
      const std::size_t dot = text.find('.');
      if (dot == std::string::npos || dot + 1 == text.size()) {
        return fail(MatesError::bad_ref, id, e);
      }
      bool found = false;
      for (std::size_t i = 0; i < instances.size(); ++i) {
        if (instances[i].name == text.substr(0, dot)) {
          sides[k] = MateSide{i, text.substr(dot + 1), e};
          found = true;
          break;
        }
      }
      if (!found) return fail(MatesError::unknown_instance, id, e);
    }
    // 5: the two sides name two different instances.
    if (sides[0].instance == sides[1].instance) return fail(MatesError::same_instance, id, call_id);
    // 6: keep it.
    out.mates.push_back(MateRecord{kind, sides[0], sides[1], id});
  }
  return out;
}

}  // namespace cad::model
