// png_test.cpp — acceptance tests for T-408: adler32 is zlib's checksum, and png_rgb refuses bad input
// (cad/io/png.hpp; D-058 point 5).
//
// - adler32 of known inputs;
// - bad input gives an empty result.
// The file's bytes (golden files, a larger image decoded back) are checked by png_deflate_test.cpp since
// png_rgb compresses with deflate_fixed (T-419, D-061); T-408's stored-block checks were retired then.
#include "cad/io/png.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>
#include <vector>

namespace io = cad::io;
using Bytes = std::vector<std::uint8_t>;

namespace {

Bytes bytes_of(std::string_view s) { return Bytes(s.begin(), s.end()); }

}  // namespace

CAD_TEST(adler32) {
  CAD_CHECK(io::adler32({}) == 1u);
  const Bytes w = bytes_of("Wikipedia");
  CAD_CHECK(io::adler32(w) == 0x11E60398u);
  // 70000 bytes of 255: a and b both wrap the modulus many times.
  const Bytes big(70000, 255);
  std::uint32_t a = 1, b = 0;
  for (std::size_t i = 0; i < big.size(); ++i) {
    a = (a + 255u) % 65521u;
    b = (b + a) % 65521u;
  }
  CAD_CHECK(io::adler32(big) == ((b << 16) | a));
}

CAD_TEST(bad_input) {
  const Bytes three = {1, 2, 3};
  CAD_CHECK(io::png_rgb(0, 1, three).empty());
  CAD_CHECK(io::png_rgb(1, 0, three).empty());
  CAD_CHECK(io::png_rgb(0, 5, Bytes{}).empty());  // no pixels, and none given: still refused
  CAD_CHECK(io::png_rgb(5, 0, Bytes{}).empty());
  CAD_CHECK(io::png_rgb(2, 1, three).empty());   // too few bytes
  const Bytes four = {1, 2, 3, 4};
  CAD_CHECK(io::png_rgb(1, 1, four).empty());    // too many
  // 3 * w * h overflows 32 bits but is computed in 64: 65536 x 65536 asks for 12 GiB, not 0 bytes.
  CAD_CHECK(io::png_rgb(65536, 65536, Bytes{}).empty());
  // A size that matches but whose IDAT would pass 2^31 - 1 bytes cannot be tested without the memory;
  // the rule is in the task file.
}
