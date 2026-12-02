// The spelling of each ops error enumerator, for `cad build`'s error lines (SPEC §10).
//
// A person or an AI who reads "recess: placement" can search the source for the word and land on the
// enumerator's comment, which is the one place its meaning is explained (D-006). The source spelling is
// used rather than a phrase: it is searchable, stable, and needs no second list to keep in step. The
// model's enums have the same in cad/model/error_names.hpp.
//
// Rule: each overload has a constexpr std::string_view array of the spellings in declaration order and
// returns k[i] with i = static_cast<std::size_t>(e), or "unknown" when i is past the last entry. The
// arrays are only correct because none of these enums gives its enumerators values: they are 0, 1, 2,
// ... in order. "unknown" is the fallback because RunResult carries an op's error as an integer, so a
// wrong cast must not read past the array. A new enumerator must be added to its array in the same
// place; the test checks every enumerator of every enum here. RingError is included because geom ranks
// below ops and only the recess ops report it. Every call is O(1); all functions are noexcept and
// read only constant storage, so they are safe to call from several threads at once.

#pragma once

#include <cstddef>
#include <iterator>
#include <string_view>

#include "cad/geom/ring2.hpp"
#include "cad/ops/boolean.hpp"
#include "cad/ops/extrude.hpp"
#include "cad/ops/face_mill.hpp"
#include "cad/ops/pocket.hpp"
#include "cad/ops/prism.hpp"
#include "cad/ops/recess.hpp"
#include "cad/ops/recess_check.hpp"
#include "cad/ops/recess_op.hpp"
#include "cad/ops/stock.hpp"

namespace cad::ops {

// The spelling of e's enumerator exactly as declared ("none" for none); "unknown" for a value past the
// last enumerator.
inline std::string_view error_name(StockError e) noexcept {
  constexpr std::string_view k[] = {"none", "bad_size", "bad_tolerance", "too_thin", "prism"};
  const std::size_t i = static_cast<std::size_t>(e);
  return i < std::size(k) ? k[i] : "unknown";
}

// The spelling of e's enumerator exactly as declared ("none" for none); "unknown" for a value past the
// last enumerator.
inline std::string_view error_name(PrismError e) noexcept {
  constexpr std::string_view k[] = {
      "none",      "too_few_points", "bad_tolerance", "not_finite",  "degenerate_base",
      "not_planar", "self_intersecting", "flat",      "clockwise"};
  const std::size_t i = static_cast<std::size_t>(e);
  return i < std::size(k) ? k[i] : "unknown";
}

// The spelling of e's enumerator exactly as declared ("none" for none); "unknown" for a value past the
// last enumerator.
inline std::string_view error_name(BooleanError e) noexcept {
  constexpr std::string_view k[] = {"none",      "bad_tolerance", "points",   "segments",
                                    "pieces",    "classify",      "build",    "short_edge"};
  const std::size_t i = static_cast<std::size_t>(e);
  return i < std::size(k) ? k[i] : "unknown";
}

// The spelling of e's enumerator exactly as declared ("none" for none); "unknown" for a value past the
// last enumerator.
inline std::string_view error_name(FaceMillError e) noexcept {
  constexpr std::string_view k[] = {"none",   "bad_tolerance", "bad_depth", "bad_access",
                                    "no_vertices", "too_deep", "slab",      "boolean"};
  const std::size_t i = static_cast<std::size_t>(e);
  return i < std::size(k) ? k[i] : "unknown";
}

// The spelling of e's enumerator exactly as declared ("none" for none); "unknown" for a value past the
// last enumerator.
inline std::string_view error_name(PocketError e) noexcept {
  constexpr std::string_view k[] = {"none",   "bad_tolerance", "bad_depth", "bad_access",
                                    "bad_profile", "no_vertices", "too_deep", "tool",
                                    "boolean", "no_cut"};
  const std::size_t i = static_cast<std::size_t>(e);
  return i < std::size(k) ? k[i] : "unknown";
}

// The spelling of e's enumerator exactly as declared ("none" for none); "unknown" for a value past the
// last enumerator.
inline std::string_view error_name(ExtrudeError e) noexcept {
  constexpr std::string_view k[] = {"none",         "bad_tolerance", "bad_axis", "bad_offset",
                                    "bad_height",   "ring",          "prism",    "onto_body"};
  const std::size_t i = static_cast<std::size_t>(e);
  return i < std::size(k) ? k[i] : "unknown";
}

// The spelling of e's enumerator exactly as declared ("none" for none); "unknown" for a value past the
// last enumerator.
inline std::string_view error_name(cad::geom::RingError e) noexcept {
  constexpr std::string_view k[] = {"none",      "bad_center", "bad_size",      "bad_radius",
                                    "too_round", "too_few",    "bad_point",     "degenerate",
                                    "crossing",  "bad_tolerance", "bad_arc"};
  const std::size_t i = static_cast<std::size_t>(e);
  return i < std::size(k) ? k[i] : "unknown";
}

// The spelling of e's enumerator exactly as declared ("none" for none); "unknown" for a value past the
// last enumerator.
inline std::string_view error_name(RecessError e) noexcept {
  constexpr std::string_view k[] = {"none",    "bad_face",  "not_planar", "reversed_face",
                                    "bad_depth", "bad_ring", "topology"};
  const std::size_t i = static_cast<std::size_t>(e);
  return i < std::size(k) ? k[i] : "unknown";
}

// The spelling of e's enumerator exactly as declared ("none" for none); "unknown" for a value past the
// last enumerator.
inline std::string_view error_name(PlacementError e) noexcept {
  constexpr std::string_view k[] = {
      "none",      "bad_face",   "not_planar", "reversed_face", "bad_tolerance", "bad_depth",
      "bad_ring",  "small_edge", "crosses_edge", "outside_face", "too_close"};
  const std::size_t i = static_cast<std::size_t>(e);
  return i < std::size(k) ? k[i] : "unknown";
}

// The spelling of e's enumerator exactly as declared ("none" for none); "unknown" for a value past the
// last enumerator.
inline std::string_view error_name(RecessOpError e) noexcept {
  constexpr std::string_view k[] = {"none",    "bad_tolerance", "bad_depth",       "bad_access",
                                    "ring",    "no_vertices",   "no_face",         "skew_face",
                                    "placement", "build",         "clockwise_arc",
                                    "no_exit",   "through_placement", "through_build"};
  const std::size_t i = static_cast<std::size_t>(e);
  return i < std::size(k) ? k[i] : "unknown";
}

}  // namespace cad::ops
