// units.hpp — file_units() and as_length(): the length unit a file declares and the step that applies
// it to a value. The third file of the model module (docs/architecture.md, rank 6); eval.hpp evaluates
// an expression and params.hpp collects a block's parameters.
//
// SPEC §2.4: a part MUST declare its units at file level (`units mm`), and a number written without a
// unit is in those units. file_units finds that one statement in a block; as_length converts a
// quantity to millimetres with its factor. Every length the kernel uses is in millimetres, so
// as_length is the last place a file's unit matters: below it there is only one length unit.
//
// Why the file unit applies only where a length is expected, and not inside evaluate: evaluate gives a
// number without a unit dimension {0, 0} and leaves it plain, because at that point nothing says what
// the number counts. `param n = 4` is a hole count and `depth 8` is a length, and both reach evaluate
// as the same plain 4 and 8; only the place a value is used knows which. A file-level multiplication
// inside evaluate would turn `param n = 4` into 4 mm and make a count carry a dimension through the
// operations that use it, so the unit is applied by the caller that has already decided a length is
// what it needs — which is what as_length is.
//
// Why exactly one units statement: two would make every plain number ambiguous — `depth 8` in a file
// that says both `units mm` and `units in` has two different depths — and none would make a file's
// meaning depend on a default the author never wrote and might not know. Either way the file stops
// being self-describing, so both are errors rather than a pick.
//
// Why only a unit of dimension length is accepted: the file unit scales plain numbers that turn out to
// be lengths, and `units deg` or `units rad` would scale them by a factor with an angle's meaning,
// leaving a plain length with no interpretation at all. An angle in a file is written with its unit or
// stays a plain number in radians, so an angle unit as the file unit buys nothing.
//
// The order of the checks is written next to file_units, and the first failure stops the walk: it is
// the problem a person reading the file top to bottom reaches first, and the statement id it carries
// is — with the parser's positions — a diagnostic pointing at a line of the file. On failure the
// factor is 0.0 and the name empty, so a caller cannot use a factor from a file whose unit was not
// settled.
//
// Cost: O(statements in the block) for file_units, O(1) for as_length. Reads its inputs only; it
// allocates nothing, so both are safe to call concurrently on shared read-only trees.
#pragma once

#include <cstdint>
#include <string>

#include "cad/lang/ast.hpp"
#include "cad/lang/parser.hpp"
#include "cad/model/eval.hpp"

namespace cad::model {

// Why file_units failed. none on success.
enum class UnitsError : std::uint8_t {
  none,
  missing,    // no units statement among the block's direct children
  duplicate,  // a second units statement (stmt = the second one)
  bad_form,   // not exactly `units <name>`: one argument, a Name node, no value, no block
  not_length, // the name is not a unit of unit_factor's table with dimension {1, 0} (deg, rad and
              // unknown names included; names are case-sensitive)
};

// The file's length unit. On success error == none, factor is unit_factor's factor for the unit (mm per
// unit), name its text and stmt the units statement. On failure factor is 0.0, name is empty and stmt
// is the offending statement (0 for missing).
struct FileUnits {
  UnitsError error = UnitsError::none;
  double factor = 0.0;
  std::string name;
  cad::lang::StmtId stmt = 0;
};

// The units statement of block `block` (a statement id of `tree`; normally tree.root, the part).
// For each id in tree.statements[block].body, in order (direct children only; statements inside nested
// blocks are not looked at), with s = tree.statements[id] and s.keyword == "units" (any other statement
// is skipped):
//   1. if a units statement was already accepted: duplicate at id;
//   2. bad_form unless s.args.size() == 1, !s.has_value, !s.has_block and the argument is a Name;
//   3. not_length unless unit_factor(name, factor, dim) is true and dim == Dim{1, 0};
//   4. accept it (factor, name, stmt = id) and go on looking for a duplicate.
// The first failure in that order stops the walk: error is set, stmt is its id, factor is 0.0 and name
// is empty. After the walk, nothing accepted: missing with stmt 0.
// A unit name is compared case-sensitively, and deg and rad are not_length — a unit of the table whose
// dimension is angle is still not a length.
// Precondition: block indexes tree.statements, every id of that statement's body and every args entry
// index the vectors they name, as the parser guarantees. None of this is checked here.
// Cost: O(statements in the block). Reads its inputs only.
inline FileUnits file_units(const cad::lang::SyntaxTree& tree, cad::lang::StmtId block) {
  FileUnits out;
  bool accepted = false;
  for (const cad::lang::StmtId id : tree.statements[block].body) {
    const cad::lang::Statement& s = tree.statements[id];
    if (s.keyword != "units") continue;
    // The duplicate check comes before anything else about this statement, so a second units
    // statement is a duplicate even when its own form would also have failed.
    if (accepted) {
      out.error = UnitsError::duplicate;
      out.stmt = id;
      out.factor = 0.0;
      out.name.clear();
      return out;
    }
    // The args check comes first so args[0] is only read when there is exactly one argument.
    if (s.args.size() != 1 || s.has_value || s.has_block ||
        tree.exprs[s.args[0]].kind != cad::lang::ExprKind::Name) {
      out.error = UnitsError::bad_form;
      out.stmt = id;
      return out;
    }
    const std::string name = tree.exprs[s.args[0]].text;
    double factor = 0.0;
    Dim dim{};
    if (!unit_factor(name, factor, dim) || dim != Dim{1, 0}) {
      out.error = UnitsError::not_length;
      out.stmt = id;
      return out;
    }
    accepted = true;
    out.factor = factor;
    out.name = name;
    out.stmt = id;
  }
  if (!accepted) {
    out.error = UnitsError::missing;
    out.stmt = 0;
  }
  return out;
}

// Why as_length refused a quantity. none on success.
enum class LengthError : std::uint8_t {
  none,
  not_length,  // the quantity is neither a plain number nor a length
};

// The result: on success error == none and mm the length in millimetres; otherwise mm is 0.0.
struct LengthResult {
  LengthError error = LengthError::none;
  double mm = 0.0;  // the length in millimetres; 0.0 on error
};

// `q` as a length in millimetres, with `file_factor` the factor of the file's units statement (a
// plain number in the file's unit times that factor gives millimetres; evaluate's factor for a unit
// written on a number is already applied and `file_factor` is not used again):
//   dim {0, 0} (a plain number): q.value * file_factor — the number was written in the file's unit.
//   dim {1, 0} (a length):       q.value unchanged — evaluate already converted it to millimetres.
//   any other dimension:         not_length, mm 0.0 — an angle, an area, a per-length or a product of
//                                length and angle is not a length.
// Zero, negative, infinite and NaN values pass through with the arithmetic above; finiteness is
// evaluate's business and is not checked again here. One multiplication at most, so the result is
// exact whenever the product is (D-004).
// Cost: O(1). Thread safety: pure.
inline LengthResult as_length(Quantity q, double file_factor) noexcept {
  if (q.dim == Dim{0, 0}) return LengthResult{LengthError::none, q.value * file_factor};
  if (q.dim == Dim{1, 0}) return LengthResult{LengthError::none, q.value};
  return LengthResult{LengthError::not_length, 0.0};
}

}  // namespace cad::model
