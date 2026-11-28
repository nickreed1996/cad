// op_list.hpp — collect_ops(): the op statements of one block of a parsed file (normally the part),
// in file order, each checked for its form, its kind (SPEC §4.1) and its name (SPEC §2.7, §3.1, §3.4),
// with base names unique within the block. The first step of the op list (docs/roadmap.md, "The
// critical path", item 2): the later steps read each op's own block (setup, depth, profile, ...)
// starting from the records returned here.
//
// The form is `op <kind> "<name>" { ... }`, for example `op pocket "cable_slot" { setup top; depth 8 }`
// (SPEC §0): the statement keyword `op`, a Name argument for the kind, a String argument for the name,
// no value, and a block (which may be empty). The name is a string, not a bare identifier, because it
// may hold a pattern range — `mount[1..4]` — and a range is not an identifier. The string's decoded
// text is split by detail::parse_op_name.
// The parser knows no keywords, so deciding that only `op` takes this shape and what it is, is this
// file's job; anything else that calls itself `op` is bad_form rather than something guessed at.
//
// Why the name is the op's identity (SPEC §2.7), and what the rules of detail::parse_op_name are for:
//   - A name is a plain lowercase identifier (a-z, 0-9, '_', not starting with a digit). Written that
//     way, names compare as written — no case folding to decide at every comparison — and read as
//     paths, since the names below an op are its name with a suffix (`cable_slot.floor`).
//   - "stock" is not allowed: the faces of the stock are named stock.<role> (SPEC §3.1), so an op
//     called stock would make `stock.top` mean two things at once. `stock2` is fine; only the exact
//     base is reserved.
//   - A range `[first..last]` numbers its instances from 1 (SPEC §3.4.1), so `mount[1..4]` has a
//     mount[3]. Bounds carry no leading zeros and no zero, and one value has one spelling, so
//     `mount[3]` names exactly one thing: `mount[03]` would be a second spelling of the same instance
//     to match against everywhere.
//   - A bound is at most 9 digits, the longest run that fits std::uint32_t whatever its digits are, so
//     a bound is stored as read rather than checked again later.
//   - first <= last: an empty range names nothing, and an op that builds nothing is a mistake in the
//     file rather than something the later steps should have to handle.
//   - One base name per op, even across ranges: `op hole "mount[1..4]"` and `op hole "mount"` both
//     make a mount[3]-shaped name, so a shared base leaves a later reference ambiguous.
//
// The checks for one statement run form, kind, name, then duplicate, and the first statement that
// fails stops the walk with one error. That order is the order a reader meets the problems: a
// statement whose shape is wrong has no kind or name to read yet, and an unknown kind is fixed before
// arguing about a name. Stopping at the first failure keeps the result one error rather than a list
// whose later entries are guesses about a file the person has not started fixing; the statement id,
// with the parser's positions, points at the line to fix.
//
// Why only the block's direct children: the ops of a block are its own. An op inside a nested block
// belongs to that block, and which way a nested block sees the block around it is scoping, decided
// later. A caller that wants a nested block's ops asks for that block by its statement id; statements
// inside it stay unlooked at there too.
//
// Why `sketch` is one of these kinds although it makes no shape (D-050): `op sketch "outline" { ... }`
// holds points, lines and constraints in two dimensions with no plane, and changes nothing in the part by
// itself. Being an op gives it a name, a place in the file's order and a rename record like every other
// op, which is how another op refers to it — `profile sketch(outline)`. It is neither process-native nor
// one of the process-neutral shape ops (is_shape_op), so SPEC §4.1.1's "no process assigned" warning does
// not apply to it (D-050 point 6).
//
// Cost: O(n^2) base-name comparisons for n ops (n is small: the ops of one part), plus one length
// scan and at most two bound parses per op. Reads its inputs only — it allocates only the result — so
// it is safe to call concurrently on shared read-only trees.
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/ast.hpp"
#include "cad/lang/parser.hpp"

namespace cad::model {

// The op types of SPEC §4.1, in its order: the six process-native ones, then the process-neutral shape
// ones, then sketch, which is an op but makes no shape (D-050).
enum class OpKind : std::uint8_t {
  face_mill, pocket, contour, slot, hole, edge_break,                      // process-native
  extrude, revolve, sweep, loft, shell, fillet, chamfer, boolean, mirror,  // process-neutral
  sketch,                                                                  // not a shape (D-050)
};

// The kind spelled `name` (exactly the enumerator's spelling, case-sensitive): true and kind set, or
// false and kind unchanged.
inline bool op_kind(std::string_view name, OpKind& kind) noexcept {
  struct Spelling {
    std::string_view text;
    OpKind kind;
  };
  static constexpr Spelling kSpellings[] = {
      {"face_mill", OpKind::face_mill},   {"pocket", OpKind::pocket},
      {"contour", OpKind::contour},       {"slot", OpKind::slot},
      {"hole", OpKind::hole},             {"edge_break", OpKind::edge_break},
      {"extrude", OpKind::extrude},       {"revolve", OpKind::revolve},
      {"sweep", OpKind::sweep},           {"loft", OpKind::loft},
      {"shell", OpKind::shell},           {"fillet", OpKind::fillet},
      {"chamfer", OpKind::chamfer},       {"boolean", OpKind::boolean},
      {"mirror", OpKind::mirror},         {"sketch", OpKind::sketch},
  };
  for (const Spelling& s : kSpellings) {
    if (s.text == name) {
      kind = s.kind;
      return true;
    }
  }
  return false;
}

// The spelling of k (the inverse of op_kind).
inline std::string_view op_kind_name(OpKind k) noexcept {
  switch (k) {
    case OpKind::face_mill: return "face_mill";
    case OpKind::pocket: return "pocket";
    case OpKind::contour: return "contour";
    case OpKind::slot: return "slot";
    case OpKind::hole: return "hole";
    case OpKind::edge_break: return "edge_break";
    case OpKind::extrude: return "extrude";
    case OpKind::revolve: return "revolve";
    case OpKind::sweep: return "sweep";
    case OpKind::loft: return "loft";
    case OpKind::shell: return "shell";
    case OpKind::fillet: return "fillet";
    case OpKind::chamfer: return "chamfer";
    case OpKind::boolean: return "boolean";
    case OpKind::mirror: return "mirror";
    case OpKind::sketch: return "sketch";
  }
  return "face_mill";
}

// True for face_mill .. edge_break (process-native, SPEC §4.1), false for the others.
inline bool is_process_native(OpKind k) noexcept {
  return k <= OpKind::edge_break;
}

// False for sketch, true for every other kind.
inline bool is_shape_op(OpKind k) noexcept {
  return k != OpKind::sketch;
}

// One op. name is the base name (without the range). pattern is true when the name had a range; first
// and last are then its bounds (1 <= first <= last), otherwise both 0. stmt is the op statement.
struct OpRecord {
  OpKind kind = OpKind::face_mill;
  std::string name;
  bool pattern = false;
  std::uint32_t first = 0;
  std::uint32_t last = 0;
  cad::lang::StmtId stmt = 0;
};

// Why collect_ops stopped. none on success.
enum class OpsError : std::uint8_t {
  none,
  bad_form,      // not exactly `op <kind> "<name>" { ... }`: see collect_ops
  unknown_kind,  // the kind is not one of OpKind (op_kind is false)
  bad_name,      // the name breaks the rules of detail::parse_op_name
  duplicate,     // the base name is the base name of an earlier op of the block
};

// On success error == none, ops the ops in file order, stmt 0. Otherwise ops is empty and stmt is the
// op statement with the error.
struct OpsResult {
  OpsError error = OpsError::none;
  std::vector<OpRecord> ops;
  cad::lang::StmtId stmt = 0;
};

namespace detail {

// True for the characters a base name may hold: a-z, 0-9 and '_'.
inline bool is_op_name_char(char c) noexcept {
  return (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_';
}

// Reads one range bound at `p` (1 to 9 decimal digits, first digit 1-9) into `v`, leaving p just past
// it. False when there is no such bound.
inline bool parse_op_bound(std::string_view text, std::size_t& p, std::uint32_t& v) noexcept {
  const std::size_t start = p;
  while (p < text.size() && text[p] >= '0' && text[p] <= '9') ++p;
  const std::size_t digits = p - start;
  if (digits < 1 || digits > 9) return false;
  if (text[start] == '0') return false;
  v = 0;
  for (std::size_t k = start; k < p; ++k) {
    v = v * 10U + static_cast<std::uint32_t>(text[k] - '0');
  }
  return true;
}

// Splits an op name. The rules, in this order (any failure: return false, outputs unspecified):
//   1. base: the longest prefix of text made of the characters a-z, 0-9 and '_'. It must be non-empty
//      and its first character must not be a digit. It must not be "stock" (stock faces are named
//      stock.<role>, SPEC §3.1).
//   2. If nothing follows the base: pattern = false, first = last = 0, return true.
//   3. Otherwise the rest must be exactly '[' A ".." B ']' with A and B each 1 to 9 decimal digits, the
//      first digit 1-9 (so no leading zero and no 0). first = A, last = B. first <= last is required.
//      pattern = true, return true.
// Examples: "cable_slot", "_", "a1", "stock2" and "mount[1..4]" are good; "", "Slot", "1a", "a-b",
// "a.b", "stock", "a[1]", "a[0..2]", "a[01..3]", "a[2..1]", "a[1..2]x", "a[1..1234567890]" are bad.
inline bool parse_op_name(std::string_view text, std::string& base, bool& pattern, std::uint32_t& first,
                          std::uint32_t& last) {
  std::size_t p = 0;
  while (p < text.size() && is_op_name_char(text[p])) ++p;
  if (p == 0) return false;
  if (text[0] >= '0' && text[0] <= '9') return false;
  base = std::string(text.substr(0, p));
  if (base == "stock") return false;
  pattern = false;
  first = 0;
  last = 0;
  if (p == text.size()) return true;
  if (text[p] != '[') return false;
  ++p;
  if (!parse_op_bound(text, p, first)) return false;
  if (text.size() - p < 2 || text[p] != '.' || text[p + 1] != '.') return false;
  p += 2;
  if (!parse_op_bound(text, p, last)) return false;
  if (p + 1 != text.size() || text[p] != ']') return false;
  if (first > last) return false;
  pattern = true;
  return true;
}

}  // namespace detail

// The op statements of block `block` (a statement id of `tree`; normally tree.root).
// For each id in tree.statements[block].body, in order (direct children only; op statements inside
// nested blocks are not looked at), with s = tree.statements[id] and s.keyword == "op" (any other
// statement is skipped):
//   1. bad_form unless s.args.size() == 2, the first argument is a Name, the second a String,
//      !s.has_value and s.has_block (an empty block is fine);
//   2. unknown_kind unless op_kind(text of the Name, kind);
//   3. bad_name unless detail::parse_op_name(text of the String, ...);
//   4. duplicate when an op already collected has the same base name;
//   5. append OpRecord{kind, base, pattern, first, last, id}.
// The first failure stops the walk: error and stmt are set and ops is cleared.
// Precondition: block and every id and ExprId reachable from it index the tree's vectors, as the parser
// guarantees. Not checked.
// Cost: O(n^2) name comparisons for n ops (n is small: the ops of one part). Reads its inputs only.
inline OpsResult collect_ops(const cad::lang::SyntaxTree& tree, cad::lang::StmtId block) {
  OpsResult out;
  const auto fail = [&out](OpsError error, cad::lang::StmtId id) -> OpsResult {
    out.error = error;
    out.stmt = id;
    out.ops.clear();
    return out;
  };
  for (const cad::lang::StmtId id : tree.statements[block].body) {
    const cad::lang::Statement& s = tree.statements[id];
    if (s.keyword != "op") continue;
    // The args check comes first so args[1] is only read when there are two arguments.
    if (s.args.size() != 2 || tree.exprs[s.args[0]].kind != cad::lang::ExprKind::Name ||
        tree.exprs[s.args[1]].kind != cad::lang::ExprKind::String || s.has_value || !s.has_block) {
      return fail(OpsError::bad_form, id);
    }
    OpKind kind = OpKind::face_mill;
    const std::string_view kind_text = tree.exprs[s.args[0]].text;
    if (!op_kind(kind_text, kind)) return fail(OpsError::unknown_kind, id);
    std::string base;
    bool pattern = false;
    std::uint32_t first = 0;
    std::uint32_t last = 0;
    const std::string_view name_text = tree.exprs[s.args[1]].text;
    if (!detail::parse_op_name(name_text, base, pattern, first, last)) {
      return fail(OpsError::bad_name, id);
    }
    for (const OpRecord& op : out.ops) {
      if (op.name == base) return fail(OpsError::duplicate, id);
    }
    out.ops.push_back(OpRecord{kind, base, pattern, first, last, id});
  }
  return out;
}

}  // namespace cad::model
