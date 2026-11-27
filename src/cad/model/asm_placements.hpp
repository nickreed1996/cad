// asm_placements.hpp — place_instances(): the transforms that place every instance of an assembly,
// read from one block of a parsed assembly file, and placements_message(): the one-line text a command
// prints when that fails (SPEC §6.2, D-038). It is the step around instance_transform (T-326), which
// places a single instance.
//
//     instance base "base" at(0, 0, 0)
//     instance cover "cover" at(0, 0, 40)
//
// -> factor 1.0 and two transforms: the identity linear part with translation (0, 0, 0) for `base`
//    and the same linear part with translation (0, 0, 40) for `cover`.
// The same file with a first line of `units cm`:
//
// -> factor 10.0 and the same two transforms except `cover`'s translation, which is (0, 0, 400): the
//    plain number 40 was written in centimetres and is stored in the kernel's unit, the millimetre.
//
// Three steps, in this order:
//   1. the units statement. Its factor is what a plain number in the file is worth in millimetres.
//      A missing statement is not an error and leaves the factor 1.0; any other failure sets step
//      units, units, stmt (the statement at fault) and an empty `at`.
//   2. the params of the block. A failure sets step params, params, stmt, expr (ps.eval.at, 0 when the
//      failure names no expression) and an empty `at`.
//   3. every instance, in file order. A failure sets step place, place, stmt (the instance's own
//      statement), expr (p.expr, 0 when the failure names no expression) and EMPTIES `at`: the
//      transforms of the instances placed before it are not returned. Otherwise `at[i]` is the
//      transform of instances[i] and step stays none.
// The fields a failure does not name keep their defaults, so on success `step` is none and `stmt`,
// `expr` and the three errors are 0 and none.
//
// Why an assembly without `units` is in millimetres (D-038): a part's numbers become metal, so its
// unit must be written, while an assembly only places parts whose files state their own units; the
// kernel unit is the millimetre, and the SPEC's own assembly example has no units line.
//
// Why a wrong units statement is still an error: a file that says something about its unit must say
// it correctly.
//
// Why units, then params, then instances in file order: one fixed order, one error (D-004).
//
// Why no prefix of transforms on failure: a caller could mistake it for the whole assembly.
//
// Cost: O(instances × the cost of instance_transform) on top of reading the units statement and the
// params; it allocates only the result. Reads the tree and `instances` only, so it is safe to call
// concurrently on shared read-only inputs. No tolerance: nothing here compares doubles.
#pragma once

#include <cstddef>
#include <cstdint>
#include <iterator>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/lang/ast.hpp"
#include "cad/math/transform.hpp"
#include "cad/model/asm_instances.hpp"
#include "cad/model/asm_place.hpp"
#include "cad/model/error_names.hpp"
#include "cad/model/params.hpp"
#include "cad/model/units.hpp"

namespace cad::model {

// Which of the three steps stopped place_instances.
enum class AsmPlaceStep : std::uint8_t {
  none = 0,   // every instance is placed
  units = 1,  // the units statement is wrong
  params = 2, // a param statement is wrong
  place = 3,  // an instance could not be placed
};

// Everything place_instances worked out: the failure it stopped at, or the placement of every
// instance. Defaulted so a success needs no field set by hand.
struct AsmPlacements {
  AsmPlaceStep step = AsmPlaceStep::none; // which step failed; none on success
  UnitsError units = UnitsError::none;    // how the units statement failed; set when step is units
  ParamError params = ParamError::none;   // how the params failed; set when step is params
  PlaceError place = PlaceError::none;    // how an instance failed; set when step is place
  cad::lang::StmtId stmt = 0;             // the statement at fault; 0 when step is none
  cad::lang::ExprId expr = 0;             // the expression at fault, 0 when there is none
  double factor = 1.0;                    // mm per plain number of the file
  std::vector<cad::math::Transform> at;   // at[i] places instances[i]; empty on failure
};

// The spelling of a PlaceError: "none", "eval", "not_length", "not_angle"; "unknown" for a value past
// the last enumerator.
inline std::string_view place_error_name(PlaceError e) noexcept {
  constexpr std::string_view k[] = {"none", "eval", "not_length", "not_angle"};
  const std::size_t i = static_cast<std::size_t>(e);
  return i < std::size(k) ? k[i] : "unknown";
}

// The transforms that place every instance of the block: `block` the assembly statement (tree.root),
// `instances` what collect_instances returned for the same block. The units statement, then the
// params, then the instances in the order they were collected; the first failure stops the walk and
// leaves step, the matching error, stmt, expr and an empty `at`. On success step is none, factor is
// the file's unit in mm (1.0 when the block has no units statement) and at has one transform per
// instance. Reads only: safe to call concurrently on shared read-only inputs.
inline AsmPlacements place_instances(const cad::lang::SyntaxTree& tree, cad::lang::StmtId block,
                                     std::span<const InstanceRecord> instances) {
  AsmPlacements out;
  const FileUnits fu = file_units(tree, block);
  if (fu.error != UnitsError::none && fu.error != UnitsError::missing) {
    out.step = AsmPlaceStep::units;
    out.units = fu.error;
    out.stmt = fu.stmt;
    return out;
  }
  // A missing statement is not an error and leaves the factor at 1.0, since file_units gives 0.0 for
  // every failure.
  if (fu.error == UnitsError::none) {
    out.factor = fu.factor;
  }
  const ParamsResult ps = collect_params(tree, block);
  if (ps.error != ParamError::none) {
    out.step = AsmPlaceStep::params;
    out.params = ps.error;
    out.stmt = ps.stmt;
    out.expr = ps.eval.at;
    return out;
  }
  out.at.reserve(instances.size());
  for (const InstanceRecord& r : instances) {
    const Placement p = instance_transform(tree.exprs, r, ps.params, out.factor);
    if (p.error != PlaceError::none) {
      out.step = AsmPlaceStep::place;
      out.place = p.error;
      out.stmt = r.stmt;
      out.expr = p.expr;
      out.at.clear();
      return out;
    }
    out.at.push_back(p.transform);
  }
  return out;
}

// The text a command prints after "error: " for a failure: "units: " or "param: " or "instance: "
// followed by the name of that step's error. `p` is assumed to be a failure — the step of a success
// gives "".
inline std::string placements_message(const AsmPlacements& p) {
  switch (p.step) {
  case AsmPlaceStep::units:
    return std::string("units: ") + std::string(error_name(p.units));
  case AsmPlaceStep::params:
    return std::string("param: ") + std::string(error_name(p.params));
  case AsmPlaceStep::place:
    return std::string("instance: ") + std::string(place_error_name(p.place));
  case AsmPlaceStep::none:
    break;
  }
  return std::string();
}

} // namespace cad::model
