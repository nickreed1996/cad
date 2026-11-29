// png_test.cpp — acceptance tests for T-408: png_rgb writes 8-bit RGB pixels as a PNG file with stored
// deflate blocks, and adler32 is zlib's checksum (cad/io/png.hpp; D-058 point 5).
//
// - adler32 of known inputs;
// - golden files: a 1 x 1 red pixel and a 2 x 2 image, byte for byte (computed independently with
//   Python's zlib and binascii, and checked to decompress);
// - a larger image decoded back: chunk lengths and CRCs, IHDR, the zlib header, the stored blocks cut at
//   65535 bytes (the last flagged), NLEN, the Adler-32, the filter bytes and every pixel;
// - bad input gives an empty result.
#include "cad/io/png.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>
#include <vector>

#include "cad/core/crc32.hpp"

namespace io = cad::io;
using Bytes = std::vector<std::uint8_t>;

namespace {

std::uint32_t be32(const Bytes& b, std::size_t i) {
  return (std::uint32_t{b[i]} << 24) | (std::uint32_t{b[i + 1]} << 16) | (std::uint32_t{b[i + 2]} << 8) | std::uint32_t{b[i + 3]};
}

Bytes bytes_of(std::string_view s) { return Bytes(s.begin(), s.end()); }

struct Chunk {
  std::string_view type;
  Bytes data;
  bool crc_ok = false;
};

// Splits a PNG after its signature into chunks; empty when the layout is broken.
std::vector<Chunk> chunks(const Bytes& f) {
  std::vector<Chunk> out;
  const Bytes sig = {137, 80, 78, 71, 13, 10, 26, 10};
  if (f.size() < 8 || !std::equal(sig.begin(), sig.end(), f.begin())) return {};
  std::size_t i = 8;
  while (i < f.size()) {
    if (i + 12 > f.size()) return {};
    const std::uint32_t len = be32(f, i);
    if (i + 12 + len > f.size()) return {};
    Chunk c;
    c.type = std::string_view(reinterpret_cast<const char*>(f.data() + i + 4), 4);
    c.data.assign(f.begin() + static_cast<std::ptrdiff_t>(i + 8), f.begin() + static_cast<std::ptrdiff_t>(i + 8 + len));
    const std::span<const std::uint8_t> typed(f.data() + i + 4, 4 + len);
    c.crc_ok = cad::core::crc32(typed) == be32(f, i + 8 + len);
    out.push_back(c);
    i += 12 + len;
  }
  return out;
}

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

CAD_TEST(golden_files) {
  const Bytes red = {255, 0, 0};
  const Bytes want1 = {137, 80, 78, 71, 13, 10, 26, 10, 0, 0, 0, 13, 73, 72, 68, 82, 0, 0, 0, 1, 0, 0, 0, 1, 8, 2, 0, 0, 0,
                       144, 119, 83, 222, 0, 0, 0, 15, 73, 68, 65, 84, 120, 1, 1, 4, 0, 251, 255, 0, 255, 0, 0, 3, 1, 1, 0,
                       141, 29, 229, 130, 0, 0, 0, 0, 73, 69, 78, 68, 174, 66, 96, 130};
  CAD_CHECK(io::png_rgb(1, 1, red) == want1);
  const Bytes four = {255, 0, 0, 0, 255, 0, 0, 0, 255, 255, 255, 255};
  const Bytes want2 = {137, 80, 78, 71, 13, 10, 26, 10, 0, 0, 0, 13, 73, 72, 68, 82, 0, 0, 0, 2, 0, 0, 0, 2, 8, 2, 0, 0, 0,
                       253, 212, 154, 115, 0, 0, 0, 25, 73, 68, 65, 84, 120, 1, 1, 14, 0, 241, 255, 0, 255, 0, 0, 0, 255, 0, 0,
                       0, 0, 255, 255, 255, 255, 31, 238, 5, 251, 222, 221, 236, 43, 0, 0, 0, 0, 73, 69, 78, 68, 174, 66, 96, 130};
  CAD_CHECK(io::png_rgb(2, 2, four) == want2);
}

CAD_TEST(decoded_back) {
  // 200 x 120: each raw row is 1 + 600 bytes, 72120 in all — two stored blocks, 65535 and 6585.
  const std::uint32_t w = 200, h = 120;
  Bytes rgb(std::size_t{3} * w * h);
  for (std::size_t i = 0; i < rgb.size(); ++i) rgb[i] = static_cast<std::uint8_t>((i * 7u + i / 600u) % 256u);
  const Bytes f = io::png_rgb(w, h, rgb);
  const std::vector<Chunk> cs = chunks(f);
  CAD_REQUIRE(cs.size() == 3u);
  CAD_CHECK(cs[0].type == "IHDR" && cs[1].type == "IDAT" && cs[2].type == "IEND");
  CAD_CHECK(cs[0].crc_ok && cs[1].crc_ok && cs[2].crc_ok);
  CAD_CHECK(cs[2].data.empty());
  const Bytes& ih = cs[0].data;
  CAD_REQUIRE(ih.size() == 13u);
  CAD_CHECK(be32(ih, 0) == w && be32(ih, 4) == h && ih[8] == 8 && ih[9] == 2 && ih[10] == 0 && ih[11] == 0 && ih[12] == 0);
  const Bytes& z = cs[1].data;
  CAD_REQUIRE(z.size() >= 6u);
  CAD_CHECK(z[0] == 0x78 && z[1] == 0x01);
  Bytes raw;
  std::vector<std::size_t> lens;
  std::size_t i = 2;
  bool last = false;
  bool flags_ok = true;
  while (!last && i + 5 <= z.size()) {
    last = z[i] == 1;
    flags_ok = flags_ok && (z[i] == 0 || z[i] == 1);
    const std::size_t len = std::size_t{z[i + 1]} | (std::size_t{z[i + 2]} << 8);
    const std::size_t nlen = std::size_t{z[i + 3]} | (std::size_t{z[i + 4]} << 8);
    flags_ok = flags_ok && (len ^ 0xFFFFu) == nlen;
    i += 5;
    if (i + len > z.size()) break;
    raw.insert(raw.end(), z.begin() + static_cast<std::ptrdiff_t>(i), z.begin() + static_cast<std::ptrdiff_t>(i + len));
    lens.push_back(len);
    i += len;
  }
  CAD_CHECK(last && flags_ok);
  CAD_CHECK(lens == std::vector<std::size_t>({65535u, 6585u}));
  CAD_REQUIRE(i + 4 == z.size());
  CAD_CHECK(be32(z, i) == io::adler32(raw));
  CAD_REQUIRE(raw.size() == std::size_t{h} * (1u + 3u * w));
  bool pixels = true;
  for (std::size_t r = 0; r < h; ++r) {
    pixels = pixels && raw[r * (1u + 3u * w)] == 0;
    for (std::size_t k = 0; k < 3u * w; ++k) pixels = pixels && raw[r * (1u + 3u * w) + 1u + k] == rgb[r * 3u * w + k];
  }
  CAD_CHECK(pixels);
  // Width 1, height 16384: 4 raw bytes a row, 65536 in all — one full block of 65535 (flag 0, LEN
  // FF FF, NLEN 00 00) and a last block of 1 byte (flag 1, LEN 01 00, NLEN FE FF).
  const Bytes tall(3u * 16384u, 9);
  const std::vector<Chunk> ct = chunks(io::png_rgb(1, 16384, tall));
  CAD_REQUIRE(ct.size() == 3u);
  const Bytes& zt = ct[1].data;
  CAD_REQUIRE(zt.size() == 2u + 5u + 65535u + 5u + 1u + 4u);
  CAD_CHECK(zt[2] == 0 && zt[3] == 0xFF && zt[4] == 0xFF && zt[5] == 0 && zt[6] == 0);
  CAD_CHECK(zt[7 + 65535] == 1 && zt[8 + 65535] == 1 && zt[9 + 65535] == 0 && zt[10 + 65535] == 0xFE && zt[11 + 65535] == 0xFF);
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
