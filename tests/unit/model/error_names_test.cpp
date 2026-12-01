// error_names_test.cpp — acceptance tests for T-142: error_name for the model and naming error enums
// in cad/model/error_names.hpp.
//
// Every enumerator of every enum, in order, is spelled exactly as in its declaration; a value past the
// last enumerator gives "unknown".
#include "cad/model/error_names.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <cstdint>
#include <string_view>
#include <vector>

#include "cad/model/build.hpp"
#include "cad/model/hole.hpp"
#include "cad/model/op_args.hpp"
#include "cad/model/op_list.hpp"
#include "cad/model/params.hpp"
#include "cad/model/pattern.hpp"
#include "cad/model/process.hpp"
#include "cad/model/profile.hpp"
#include "cad/model/run_ops.hpp"
#include "cad/model/setups.hpp"
#include "cad/model/units.hpp"
#include "cad/naming/face_names.hpp"

namespace m = cad::model;

namespace {

// True when error_name(E(i)) == want[i] for every i, and error_name(E(want.size())) and E(255) are "unknown".
template <typename E>
bool spelled(const std::vector<std::string_view>& want) {
  for (std::size_t i = 0; i < want.size(); ++i)
    if (m::error_name(static_cast<E>(i)) != want[i]) return false;
  return m::error_name(static_cast<E>(want.size())) == "unknown" && m::error_name(static_cast<E>(255)) == "unknown";
}

}  // namespace

CAD_TEST(units_error) {
  CAD_CHECK(spelled<m::UnitsError>({"none", "missing", "duplicate", "bad_form", "not_length"}));
}

CAD_TEST(param_error) {
  CAD_CHECK(spelled<m::ParamError>({"none", "bad_form", "duplicate", "eval"}));
}

CAD_TEST(process_error) {
  CAD_CHECK(spelled<m::ProcessError>({"none", "duplicate", "bad_form", "unknown_process", "no_stock", "duplicate_stock", "bad_stock", "eval", "not_length", "not_positive"}));
}

CAD_TEST(setups_error) {
  CAD_CHECK(spelled<m::SetupsError>({"none", "bad_form", "bad_name", "duplicate", "no_access", "duplicate_access", "bad_access"}));
}

CAD_TEST(ops_error) {
  CAD_CHECK(spelled<m::OpsError>({"none", "bad_form", "unknown_kind", "bad_name", "duplicate"}));
}

CAD_TEST(arg_error) {
  CAD_CHECK(spelled<m::ArgError>({"none", "missing", "duplicate", "bad_form", "unknown_setup", "eval", "not_length", "not_positive"}));
}

CAD_TEST(profile_error) {
  // The first eleven values. T-378 adds the sketch values after them; those, and "unknown" past the
  // last, are checked in profile_sketch_test.cpp.
  const std::vector<std::string_view> first = {"none", "missing", "duplicate", "bad_form", "unknown_shape", "bad_args", "not_pair", "eval", "not_length", "not_finite", "not_positive"};
  for (std::size_t i = 0; i < first.size(); ++i) CAD_CHECK(m::error_name(static_cast<m::ProfileError>(i)) == first[i]);
  CAD_CHECK(m::error_name(static_cast<m::ProfileError>(255)) == "unknown");
}

// PatternError: checked in pattern_skip_test.cpp (T-224), with the list that ends in all_skipped.

CAD_TEST(hole_error) {
  {  // HoleError grows with through holes (T-434, through_not_supported after extra_countersink), so only
     // its first fifteen values are pinned here, and 255.
    const std::vector<std::string_view> want = {"none", "missing_type", "duplicate_type", "bad_type", "unknown_type", "unknown_thread", "diameter", "extra_diameter", "counterbore", "counterbore_small", "extra_counterbore", "countersink", "countersink_small", "countersink_angle", "extra_countersink"};
    for (std::size_t i = 0; i < want.size(); ++i) CAD_CHECK(m::error_name(static_cast<m::HoleError>(i)) == want[i]);
    CAD_CHECK(m::error_name(static_cast<m::HoleError>(255)) == "unknown");
  }
}

CAD_TEST(run_error) {
  CAD_CHECK(spelled<m::RunError>({"none", "setup", "argument", "op", "names", "profile", "pattern", "hole_type", "count", "recess"}));
}

// BuildError: checked in build_part_statement_test.cpp (T-231), with the list that ends in part_statement.

CAD_TEST(carry_error) {
  CAD_CHECK(spelled<cad::naming::CarryError>({"none", "bad_which", "old_face", "tool_face", "no_role"}));
}
