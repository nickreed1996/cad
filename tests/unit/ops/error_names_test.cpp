// error_names_test.cpp — acceptance tests for T-143: error_name for the ops (and ring) error enums in
// cad/ops/error_names.hpp.
//
// Every enumerator of every enum, in order, is spelled exactly as in its declaration; a value past the
// last enumerator gives "unknown".
#include "cad/ops/error_names.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <cstdint>
#include <string_view>
#include <vector>

#include "cad/geom/ring2.hpp"
#include "cad/ops/boolean.hpp"
#include "cad/ops/face_mill.hpp"
#include "cad/ops/pocket.hpp"
#include "cad/ops/prism.hpp"
#include "cad/ops/recess.hpp"
#include "cad/ops/recess_check.hpp"
#include "cad/ops/recess_op.hpp"
#include "cad/ops/stock.hpp"

namespace o = cad::ops;

namespace {

// True when error_name(E(i)) == want[i] for every i, and error_name(E(want.size())) and E(255) are "unknown".
template <typename E>
bool spelled(const std::vector<std::string_view>& want) {
  for (std::size_t i = 0; i < want.size(); ++i)
    if (o::error_name(static_cast<E>(i)) != want[i]) return false;
  return o::error_name(static_cast<E>(want.size())) == "unknown" && o::error_name(static_cast<E>(255)) == "unknown";
}

}  // namespace

CAD_TEST(stock_error) {
  CAD_CHECK(spelled<o::StockError>({"none", "bad_size", "bad_tolerance", "too_thin", "prism"}));
}

CAD_TEST(prism_error) {
  CAD_CHECK(spelled<o::PrismError>({"none", "too_few_points", "bad_tolerance", "not_finite", "degenerate_base", "not_planar", "self_intersecting", "flat", "clockwise"}));
}

CAD_TEST(boolean_error) {
  CAD_CHECK(spelled<o::BooleanError>({"none", "bad_tolerance", "points", "segments", "pieces", "classify", "build", "short_edge"}));
}

CAD_TEST(face_mill_error) {
  CAD_CHECK(spelled<o::FaceMillError>({"none", "bad_tolerance", "bad_depth", "bad_access", "no_vertices", "too_deep", "slab", "boolean"}));
}

CAD_TEST(pocket_error) {
  CAD_CHECK(spelled<o::PocketError>({"none", "bad_tolerance", "bad_depth", "bad_access", "bad_profile", "no_vertices", "too_deep", "tool", "boolean", "no_cut"}));
}

// RingError: checked in ring_error_names_test.cpp (T-217), with the list that ends in crossing.

CAD_TEST(recess_error) {
  CAD_CHECK(spelled<o::RecessError>({"none", "bad_face", "not_planar", "reversed_face", "bad_depth", "bad_ring", "topology"}));
}

CAD_TEST(placement_error) {
  CAD_CHECK(spelled<o::PlacementError>({"none", "bad_face", "not_planar", "reversed_face", "bad_tolerance", "bad_depth", "bad_ring", "small_edge", "crosses_edge", "outside_face", "too_close"}));
}

CAD_TEST(recess_op_error) {
  {  // RecessOpError grows with outline_pocket (T-400, clockwise_arc after build), so only its first ten
     // values and a far value are pinned here; outline_pocket_test.cpp pins the rest.
    const std::vector<std::string_view> want = {"none", "bad_tolerance", "bad_depth", "bad_access", "ring",
                                                "no_vertices", "no_face", "skew_face", "placement", "build"};
    for (std::size_t i = 0; i < want.size(); ++i) CAD_CHECK(o::error_name(static_cast<o::RecessOpError>(i)) == want[i]);
    CAD_CHECK(o::error_name(static_cast<o::RecessOpError>(255)) == "unknown");
  }
}
