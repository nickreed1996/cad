// error_names.hpp — error_name(E): the source spelling of an error enumerator, for the error lines
// `cad build` prints (SPEC §10). One overload per error enum of the build.
//
// The name is the enumerator's own spelling ("not_positive"), not a readable phrase, because the
// spelling is searchable: a person or an AI who sees `recess: placement` can grep for `placement` and
// land on the enumerator's comment, which is the one place each error is explained (D-006). Readable
// phrases can come later; the spelling is the stable part.
//
// Rule for every overload: a constexpr std::string_view array of the spellings in declaration order,
// the index the enumerator's value, and "unknown" for an index past the last entry — a value cast
// from a wider integer, e.g. RunResult::op_error. The array is correct only while the enum's
// enumerators are 0, 1, 2, ... with no explicit values, so a new enumerator MUST be added to its
// array in the same place (the test checks every enumerator of every enum). O(1). Thread safe:
// nothing but constexpr data is read.

#pragma once

#include <cstddef>
#include <iterator>
#include <string_view>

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

namespace cad::model {

// The spelling of e's enumerator exactly as declared ("none" for none); "unknown" past the last.
inline std::string_view error_name(UnitsError e) noexcept {
  constexpr std::string_view k[] = {"none", "missing", "duplicate", "bad_form", "not_length"};
  const std::size_t i = static_cast<std::size_t>(e);
  return i < std::size(k) ? k[i] : "unknown";
}

// The spelling of e's enumerator exactly as declared ("none" for none); "unknown" past the last.
inline std::string_view error_name(ParamError e) noexcept {
  constexpr std::string_view k[] = {"none", "bad_form", "duplicate", "eval"};
  const std::size_t i = static_cast<std::size_t>(e);
  return i < std::size(k) ? k[i] : "unknown";
}

// The spelling of e's enumerator exactly as declared ("none" for none); "unknown" past the last.
inline std::string_view error_name(ProcessError e) noexcept {
  constexpr std::string_view k[] = {"none",
                                    "duplicate",
                                    "bad_form",
                                    "unknown_process",
                                    "no_stock",
                                    "duplicate_stock",
                                    "bad_stock",
                                    "eval",
                                    "not_length",
                                    "not_positive"};
  const std::size_t i = static_cast<std::size_t>(e);
  return i < std::size(k) ? k[i] : "unknown";
}

// The spelling of e's enumerator exactly as declared ("none" for none); "unknown" past the last.
inline std::string_view error_name(SetupsError e) noexcept {
  constexpr std::string_view k[] = {"none",
                                    "bad_form",
                                    "bad_name",
                                    "duplicate",
                                    "no_access",
                                    "duplicate_access",
                                    "bad_access"};
  const std::size_t i = static_cast<std::size_t>(e);
  return i < std::size(k) ? k[i] : "unknown";
}

// The spelling of e's enumerator exactly as declared ("none" for none); "unknown" past the last.
inline std::string_view error_name(OpsError e) noexcept {
  constexpr std::string_view k[] = {
      "none", "bad_form", "unknown_kind", "bad_name", "duplicate"};
  const std::size_t i = static_cast<std::size_t>(e);
  return i < std::size(k) ? k[i] : "unknown";
}

// The spelling of e's enumerator exactly as declared ("none" for none); "unknown" past the last.
inline std::string_view error_name(ArgError e) noexcept {
  constexpr std::string_view k[] = {"none",
                                    "missing",
                                    "duplicate",
                                    "bad_form",
                                    "unknown_setup",
                                    "eval",
                                    "not_length",
                                    "not_positive"};
  const std::size_t i = static_cast<std::size_t>(e);
  return i < std::size(k) ? k[i] : "unknown";
}

// The spelling of e's enumerator exactly as declared ("none" for none); "unknown" past the last.
inline std::string_view error_name(ProfileError e) noexcept {
  constexpr std::string_view k[] = {"none",
                                    "missing",
                                    "duplicate",
                                    "bad_form",
                                    "unknown_shape",
                                    "bad_args",
                                    "not_pair",
                                    "eval",
                                    "not_length",
                                    "not_finite",
                                    "not_positive",
                                    "unknown_sketch",
                                    "sketch_failed",
                                    "sketch_empty",
                                    "sketch_open",
                                    "sketch_branching",
                                    "sketch_split",
                                    "sketch_too_few",
                                    "sketch_arc"};
  const std::size_t i = static_cast<std::size_t>(e);
  return i < std::size(k) ? k[i] : "unknown";
}

// The spelling of e's enumerator exactly as declared ("none" for none); "unknown" past the last.
inline std::string_view error_name(PatternError e) noexcept {
  constexpr std::string_view k[] = {"none",
                                    "missing",
                                    "duplicate",
                                    "bad_form",
                                    "unknown_pattern",
                                    "bad_args",
                                    "not_pair",
                                    "eval",
                                    "not_length",
                                    "not_finite",
                                    "not_positive",
                                    "not_count",
                                    "too_many",
                                    "not_angle",
                                    "not_index",
                                    "repeated",
                                    "all_skipped",
                                    "not_sketch",
                                    "unknown_sketch",
                                    "sketch_failed",
                                    "not_a_path",
                                    "bad_path"};
  const std::size_t i = static_cast<std::size_t>(e);
  return i < std::size(k) ? k[i] : "unknown";
}

// The spelling of e's enumerator exactly as declared ("none" for none); "unknown" past the last.
inline std::string_view error_name(HoleError e) noexcept {
  constexpr std::string_view k[] = {"none",
                                    "missing_type",
                                    "duplicate_type",
                                    "bad_type",
                                    "unknown_type",
                                    "unknown_thread",
                                    "diameter",
                                    "extra_diameter",
                                    "counterbore",
                                    "counterbore_small",
                                    "extra_counterbore",
                                    "countersink",
                                    "countersink_small",
                                    "countersink_angle",
                                    "extra_countersink",
                                    "through_not_supported"};
  const std::size_t i = static_cast<std::size_t>(e);
  return i < std::size(k) ? k[i] : "unknown";
}

// The spelling of e's enumerator exactly as declared ("none" for none); "unknown" past the last.
inline std::string_view error_name(RunError e) noexcept {
  constexpr std::string_view k[] = {"none",
                                    "setup",
                                    "argument",
                                    "op",
                                    "names",
                                    "profile",
                                    "pattern",
                                    "hole_type",
                                    "count",
                                    "recess"};
  const std::size_t i = static_cast<std::size_t>(e);
  return i < std::size(k) ? k[i] : "unknown";
}

// The spelling of e's enumerator exactly as declared ("none" for none); "unknown" past the last.
inline std::string_view error_name(BuildError e) noexcept {
  constexpr std::string_view k[] = {"none",
                                    "units",
                                    "params",
                                    "process",
                                    "no_process",
                                    "setups",
                                    "ops",
                                    "unsupported",
                                    "stock",
                                    "op",
                                    "statement",
                                    "part_statement"};
  const std::size_t i = static_cast<std::size_t>(e);
  return i < std::size(k) ? k[i] : "unknown";
}

// The spelling of e's enumerator exactly as declared ("none" for none); "unknown" past the last.
inline std::string_view error_name(cad::naming::CarryError e) noexcept {
  constexpr std::string_view k[] = {"none", "bad_which", "old_face", "tool_face", "no_role"};
  const std::size_t i = static_cast<std::size_t>(e);
  return i < std::size(k) ? k[i] : "unknown";
}

}  // namespace cad::model
