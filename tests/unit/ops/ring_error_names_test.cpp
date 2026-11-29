// ring_error_names_test.cpp — acceptance test for T-217: error_name spells every RingError
// (cad/ops/error_names.hpp), the four polygon_ring errors last.
#include "cad/ops/error_names.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <string_view>
#include <vector>

#include "cad/geom/ring2.hpp"

using cad::geom::RingError;

CAD_TEST(ring_error) {
  const std::vector<std::string_view> want = {"none",    "bad_center", "bad_size",   "bad_radius", "too_round",
                                              "too_few", "bad_point",  "degenerate", "crossing"};
  for (std::size_t i = 0; i < want.size(); ++i) CAD_CHECK(cad::ops::error_name(static_cast<RingError>(i)) == want[i]);
  // The values after crossing belong to outline_ring (T-393) and are named in ring_error_names_outline_test.cpp.
  CAD_CHECK(cad::ops::error_name(static_cast<RingError>(255)) == "unknown");
  CAD_CHECK(static_cast<int>(RingError::too_round) == 4 && static_cast<int>(RingError::too_few) == 5 &&
            static_cast<int>(RingError::bad_point) == 6 && static_cast<int>(RingError::degenerate) == 7 &&
            static_cast<int>(RingError::crossing) == 8);
}
