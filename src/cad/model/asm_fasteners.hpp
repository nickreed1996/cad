// asm_fasteners.hpp — collect_fasteners(): the `fastener` statements of one block of a parsed
// assembly file, each with the standard designation it names, its own name, the instance it goes into
// and the face of that part it goes into. The fastener piece of assemblies (SPEC §6.5, D-035); the
// bill of materials and the check against the hole are later tasks.
//
// A fastener statement names a purchased part by its standard designation and says which face of
// which instance it goes into:
//
//     instance box "base" at(0, 0, 0)
//     fastener "ISO 4762 M5x12" "screw_1" into base.mount[1].bore
//
// -> one record: {"ISO 4762 M5x12", "screw_1", instance 0, face "mount[1].bore"}.
//
// The form is `fastener "<designation>" "<name>" into <reference>`, and nothing else: no `= value`,
// no block. The word `into` is the third argument, a Name whose text is exactly "into"; the reference
// may be any expression — it is read as text, not by shape.
//
// Why the designation is kept byte for byte: a fastener is bought, not modeled (D-035), and the
// designation is what the bill of materials prints and groups by. It only has to say something, so a
// designation whose every character is a space — an empty one included — is bad_designation; anything
// else is taken as written, and nothing here parses it.
//
// Why the name must be a lowercase identifier: it is what a later statement refers to, so it has to be
// spellable as an identifier. The rule is the one setup names use (detail::setup_name_ok). The name
// shares one space with the instances' names: both are things placed in the assembly, and a later
// statement may refer to either, so a name already used by an instance or by an earlier fastener of
// the block is duplicate.
//
// Why the reference is split at the first '.': the reference follows the mates' rule (D-034) —
// everything before the first '.' is an instance (instance names never contain one), the rest is the
// part's face name as `cad names` spells it. The text is face_ref_text of the reference, so every
// space is removed and `base.slot.corner[+X + Y]` reads as "base.slot.corner[+X+Y]". A reference with
// no '.' or with the '.' as its last character is bad_ref; a first word that no instance is named
// gives unknown_instance, and a fastener's name is not an instance, so a reference to another fastener
// is unknown_instance too.
//
// Why the fourth argument's shape is not checked: `into(base.a)` is a call and `into -base.a` a
// subtraction in this grammar; both give a different number of arguments and are refused as bad_form
// rather than misread.
//
// What is NOT done here: the face is not looked up (that needs the part built), the designation is not
// parsed, and nothing is checked against the hole.
//
// The order of the checks, and what is skipped, are written above collect_fasteners. The first failing
// statement stops the walk and gives exactly one error (D-004: same input, same diagnostic), with the
// list empty rather than a prefix a caller might mistake for the assembly's fasteners, and stmt the
// statement to fix — with the parser's positions, a line of the file.
//
// Cost: O(statements × (instances + fasteners)) — the statements of the block walked once, each new
// name against the instance names and the names already collected — and it allocates only the result.
// Reads the tree and `instances` only, so it is safe to call concurrently on shared read-only inputs.
// No tolerance: nothing here compares doubles.
#pragma once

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
#include "cad/model/setups.hpp"

namespace cad::model {

// One `fastener` statement: the purchased part it names, the name it gives the fastener, the instance
// it goes into, the face of that part, and the statement.
struct FastenerRecord {
  std::string designation;        // as written, e.g. "ISO 4762 M5x12"
  std::string name;               // the fastener's own name
  std::size_t instance = 0;       // index into `instances`: the part it goes into
  std::string face;               // the face's name in that part, e.g. "mount[1].bore"
  cad::lang::ExprId expr = 0;     // the reference as written (the fourth argument)
  cad::lang::StmtId stmt = 0;     // the fastener statement
};

// Why collect_fasteners stopped. none on success.
enum class FastenersError : std::uint8_t {
  none,              // 0
  bad_form,          // 1  not `fastener "<text>" "<text>" into <reference>`
  bad_designation,   // 2  the designation is empty or only spaces
  bad_name,          // 3  the name is not a lowercase identifier
  duplicate,         // 4  the name of an instance or of an earlier fastener
  bad_ref,           // 5  the reference is not `<instance>.<face>`
  unknown_instance,  // 6  no instance has that name
};

// The result of collect_fasteners. On success error == none, fasteners in file order, stmt 0.
// Otherwise fasteners is empty and stmt is the statement with the error.
struct FastenersResult {
  FastenersError error = FastenersError::none;
  std::vector<FastenerRecord> fasteners;
  cad::lang::StmtId stmt = 0;
};

// The `fastener` statements of block `block` (a statement id of `tree`; normally tree.root, the
// assembly), resolved against `instances` (the block's InstanceRecords, in the order
// collect_instances returns them). Takes the tree and `instances` read-only; block is only indexed,
// never changed. For each id in tree.statements[block].body, in order (direct children only), with
// s = tree.statements[same id] and s.keyword == "fastener" (any other statement is skipped, and a
// nested block is not searched):
//   1. Form. bad_form unless s.args.size() == 4 and !s.has_value and !s.has_block; and unless
//      args[0] and args[1] are Strings and args[2] is a Name whose text is exactly "into". args[3] may
//      be any expression.
//   2. designation = args[0]'s text, kept as it is; bad_designation when every character of it is a
//      space ' ' (an empty one included).
//   3. name = args[1]'s text; bad_name unless detail::setup_name_ok(name).
//   4. duplicate when an instance has that name, or an earlier record of this block has it.
//   5. With text = face_ref_text(tree.exprs, args[3]) and dot = text.find('.'): bad_ref when there is
//      no '.' or the '.' is text's last character.
//   6. The instance is the FIRST instances[i] whose name equals text.substr(0, dot) exactly; none:
//      unknown_instance. face = text.substr(dot + 1).
//   7. append FastenerRecord{designation, name, i, face, args[3], id}.
// The first failure stops the walk: error and stmt are set and fasteners is cleared, so a call gives
// one error and no fasteners rather than a partial list; on success error is none and stmt 0.
// Precondition: block < tree.statements.size(), and every id in the tree indexes it as the parser
// guarantees. Not checked.
// Cost: O(statements × (instances + fasteners)). Reads its inputs only. Takes no tolerance: nothing
// here compares doubles.
inline FastenersResult collect_fasteners(const cad::lang::SyntaxTree& tree, cad::lang::StmtId block,
                                         std::span<const InstanceRecord> instances) {
  FastenersResult out;
  const auto fail = [&](FastenersError e, cad::lang::StmtId id) {
    out.error = e;
    out.stmt = id;
    out.fasteners.clear();
    return out;
  };
  for (const cad::lang::StmtId id : tree.statements[block].body) {
    const cad::lang::Statement& s = tree.statements[id];
    if (s.keyword != "fastener") continue;
    const std::size_t n = s.args.size();
    if (n != 4 || s.has_value || s.has_block) return fail(FastenersError::bad_form, id);
    if (tree.exprs[s.args[0]].kind != cad::lang::ExprKind::String ||
        tree.exprs[s.args[1]].kind != cad::lang::ExprKind::String) {
      return fail(FastenersError::bad_form, id);
    }
    const cad::lang::Expr& keyword_expr = tree.exprs[s.args[2]];
    if (keyword_expr.kind != cad::lang::ExprKind::Name || keyword_expr.text != "into") {
      return fail(FastenersError::bad_form, id);
    }
    const std::string designation = tree.exprs[s.args[0]].text;
    if (designation.find_first_not_of(' ') == std::string::npos) {
      return fail(FastenersError::bad_designation, id);
    }
    const std::string name = tree.exprs[s.args[1]].text;
    if (!detail::setup_name_ok(name)) return fail(FastenersError::bad_name, id);
    for (const InstanceRecord& placed : instances) {
      if (placed.name == name) return fail(FastenersError::duplicate, id);
    }
    for (const FastenerRecord& earlier : out.fasteners) {
      if (earlier.name == name) return fail(FastenersError::duplicate, id);
    }
    const cad::lang::ExprId ref = s.args[3];
    const std::string text = face_ref_text(tree.exprs, ref);
    const std::size_t dot = text.find('.');
    if (dot == std::string::npos || dot + 1 == text.size()) {
      return fail(FastenersError::bad_ref, id);
    }
    std::size_t target = 0;
    bool found = false;
    for (std::size_t i = 0; i < instances.size(); ++i) {
      if (instances[i].name == std::string_view(text).substr(0, dot)) {
        target = i;
        found = true;
        break;
      }
    }
    if (!found) return fail(FastenersError::unknown_instance, id);
    out.fasteners.push_back(
        FastenerRecord{designation, name, target, text.substr(dot + 1), ref, id});
  }
  return out;
}

}  // namespace cad::model
