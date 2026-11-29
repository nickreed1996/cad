// ring_error_names_outline_test.cpp — acceptance test for T-402: error_name spells the two RingError
// values outline_ring added (T-393, D-056) after crossing, and every older one as before.
#include "cad/ops/error_names.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <string_view>
#include <vector>

#include "cad/geom/ring2.hpp"

using cad::geom::RingError;

CAD_TEST(ring_error_with_the_outline_values) {
  const std::vector<std::string_view> want = {"none",     "bad_center", "bad_size",   "bad_radius",
                                              "too_round", "too_few",   "bad_point",  "degenerate",
                                              "crossing", "bad_tolerance", "bad_arc"};
  for (std::size_t i = 0; i < want.size(); ++i) CAD_CHECK(cad::ops::error_name(static_cast<RingError>(i)) == want[i]);
  CAD_CHECK(cad::ops::error_name(static_cast<RingError>(want.size())) == "unknown");
  CAD_CHECK(cad::ops::error_name(static_cast<RingError>(255)) == "unknown");
  CAD_CHECK(static_cast<int>(RingError::bad_tolerance) == 9 && static_cast<int>(RingError::bad_arc) == 10);
  CAD_CHECK(cad::ops::error_name(RingError::bad_tolerance) == "bad_tolerance" &&
            cad::ops::error_name(RingError::bad_arc) == "bad_arc");
}
