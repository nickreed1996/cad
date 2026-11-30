// png_deflate_test.cpp — acceptance tests for T-419: png_rgb compresses the image with deflate_fixed
// (cad/io/png.hpp, cad/io/deflate.hpp; D-061 point 4).
//
// - golden files: a 1 x 1 red pixel and a 2 x 2 image, byte for byte (each checked to decompress with
//   Python's zlib, Adler-32 included);
// - a larger image decoded back: chunk lengths and CRCs, IHDR, the zlib header 0x78 0x01, then exactly
//   deflate_fixed of the raw image (a filter byte 0 before each row), then its Adler-32; the stream
//   inflates (this file's own small inflater) to the raw image;
// - a flat 800 x 800 image is small, its size pinned; a noisy one still round-trips.
#include "cad/io/png.hpp"
#include "cad_test.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>
#include <vector>

#include "cad/core/crc32.hpp"
#include "cad/io/deflate.hpp"

namespace io = cad::io;
using Bytes = std::vector<std::uint8_t>;

namespace {

std::uint32_t be32(const Bytes& b, std::size_t i) {
  return (std::uint32_t{b[i]} << 24) | (std::uint32_t{b[i + 1]} << 16) | (std::uint32_t{b[i + 2]} << 8) | std::uint32_t{b[i + 3]};
}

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

constexpr std::array<std::uint32_t, 29> kLenBase{3,  4,  5,  6,  7,  8,  9,  10, 11,  13,  15,  17,  19,  23, 27,
                                                 31, 35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258};
constexpr std::array<std::uint32_t, 29> kLenExtra{0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2,
                                                  2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0};
constexpr std::array<std::uint32_t, 30> kDistBase{1,   2,   3,   4,   5,   7,    9,    13,   17,   25,
                                                  33,  49,  65,  97,  129, 193,  257,  385,  513,  769,
                                                  1025, 1537, 2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577};
constexpr std::array<std::uint32_t, 30> kDistExtra{0, 0, 0, 0, 1, 1, 2, 2,  3,  3,  4,  4,  5,  5,  6,
                                                   6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13};

// Inflates s[begin, end) as one final fixed-code block that ends exactly at end; false otherwise.
bool inflate_fixed(const Bytes& s, std::size_t begin, std::size_t end, Bytes& out) {
  std::size_t pos = begin * 8;
  bool bad = false;
  const auto bit = [&]() -> std::uint32_t {
    if (pos / 8 >= end) {
      bad = true;
      return 0;
    }
    const std::uint32_t b = (static_cast<std::uint32_t>(s[pos / 8]) >> (pos % 8)) & 1u;
    ++pos;
    return b;
  };
  const auto bits = [&](std::uint32_t n) {
    std::uint32_t v = 0;
    for (std::uint32_t k = 0; k < n; ++k) v |= bit() << k;
    return v;
  };
  const auto code = [&](std::uint32_t n) {
    std::uint32_t v = 0;
    for (std::uint32_t k = 0; k < n; ++k) v = (v << 1) | bit();
    return v;
  };
  if (bits(1) != 1u || bits(2) != 1u) return false;
  for (;;) {
    if (bad) return false;
    std::uint32_t c = code(7);
    std::uint32_t sym = 0;
    if (c <= 23u) {
      sym = 256u + c;
    } else {
      c = (c << 1) | bit();
      if (c >= 0x30u && c <= 0xBFu) {
        sym = c - 0x30u;
      } else if (c >= 0xC0u && c <= 0xC7u) {
        sym = 280u + (c - 0xC0u);
      } else {
        c = (c << 1) | bit();
        if (c < 0x190u || c > 0x1FFu) return false;
        sym = 144u + (c - 0x190u);
      }
    }
    if (bad) return false;
    if (sym < 256u) {
      out.push_back(static_cast<std::uint8_t>(sym));
      continue;
    }
    if (sym == 256u) break;
    if (sym > 285u) return false;
    const std::uint32_t len = kLenBase[sym - 257u] + bits(kLenExtra[sym - 257u]);
    const std::uint32_t dc = code(5);
    if (dc > 29u) return false;
    const std::uint32_t dist = kDistBase[dc] + bits(kDistExtra[dc]);
    if (bad || dist > out.size()) return false;
    for (std::uint32_t k = 0; k < len; ++k) out.push_back(out[out.size() - dist]);
  }
  while (pos % 8 != 0)
    if (bit() != 0u) return false;
  return !bad && pos / 8 == end;
}

// The raw image png_rgb compresses: per row a filter byte 0, then the row's pixels.
Bytes raw_rows(std::uint32_t w, std::uint32_t h, const Bytes& rgb) {
  Bytes raw;
  for (std::size_t r = 0; r < h; ++r) {
    raw.push_back(0);
    raw.insert(raw.end(), rgb.begin() + static_cast<std::ptrdiff_t>(r * 3u * w),
               rgb.begin() + static_cast<std::ptrdiff_t>((r + 1) * 3u * w));
  }
  return raw;
}

// Checks one png_rgb file whole: three chunks with good CRCs, the IHDR, and an IDAT that is the zlib
// header, exactly deflate_fixed(raw), and the Adler-32 of raw; the stream inflates to raw.
bool well_formed(std::uint32_t w, std::uint32_t h, const Bytes& rgb, const Bytes& f) {
  const std::vector<Chunk> cs = chunks(f);
  if (cs.size() != 3u || cs[0].type != "IHDR" || cs[1].type != "IDAT" || cs[2].type != "IEND") return false;
  if (!cs[0].crc_ok || !cs[1].crc_ok || !cs[2].crc_ok || !cs[2].data.empty()) return false;
  const Bytes& ih = cs[0].data;
  if (ih.size() != 13u || be32(ih, 0) != w || be32(ih, 4) != h || ih[8] != 8 || ih[9] != 2 || ih[10] != 0 ||
      ih[11] != 0 || ih[12] != 0)
    return false;
  const Bytes raw = raw_rows(w, h, rgb);
  const Bytes stream = io::deflate_fixed(raw);
  const Bytes& z = cs[1].data;
  if (z.size() != 2u + stream.size() + 4u || z[0] != 0x78 || z[1] != 0x01) return false;
  if (!std::equal(stream.begin(), stream.end(), z.begin() + 2)) return false;
  if (be32(z, z.size() - 4) != io::adler32(raw)) return false;
  Bytes back;
  return inflate_fixed(z, 2, z.size() - 4, back) && back == raw;
}

}  // namespace

CAD_TEST(golden_files) {
  const Bytes red = {255, 0, 0};
  const Bytes want1 = {137, 80, 78, 71, 13, 10, 26, 10, 0, 0, 0, 13, 73, 72, 68, 82, 0, 0, 0, 1, 0, 0, 0, 1, 8, 2, 0, 0, 0, 144, 119, 83, 222, 0, 0, 0, 12, 73, 68, 65, 84, 120, 1, 99, 248, 207, 192, 0, 0, 3, 1, 1, 0, 219, 125, 46, 188, 0, 0, 0, 0, 73, 69, 78, 68, 174, 66, 96, 130};
  CAD_CHECK(io::png_rgb(1, 1, red) == want1);
  const Bytes four = {255, 0, 0, 0, 255, 0, 0, 0, 255, 255, 255, 255};
  const Bytes want2 = {137, 80, 78, 71, 13, 10, 26, 10, 0, 0, 0, 13, 73, 72, 68, 82, 0, 0, 0, 2, 0, 0, 0, 2, 8, 2, 0, 0, 0, 253, 212, 154, 115, 0, 0, 0, 17, 73, 68, 65, 84, 120, 1, 99, 248, 207, 192, 0, 198, 12, 255, 129, 0, 0, 31, 238, 5, 251, 89, 236, 21, 221, 0, 0, 0, 0, 73, 69, 78, 68, 174, 66, 96, 130};
  CAD_CHECK(io::png_rgb(2, 2, four) == want2);
}

CAD_TEST(decoded_back) {
  const std::uint32_t w = 200, h = 120;
  Bytes rgb(std::size_t{3} * w * h);
  for (std::size_t i = 0; i < rgb.size(); ++i) rgb[i] = static_cast<std::uint8_t>((i * 7u + i / 600u) % 256u);
  CAD_CHECK(well_formed(w, h, rgb, io::png_rgb(w, h, rgb)));
  // Noise: the stream is longer than the raw image and still decodes.
  Bytes noise(std::size_t{3} * 150u * 90u);
  std::uint32_t x = 99;
  for (std::uint8_t& v : noise) {
    x = x * 1103515245u + 12345u;
    v = static_cast<std::uint8_t>(x >> 24);
  }
  const Bytes fn = io::png_rgb(150, 90, noise);
  CAD_CHECK(well_formed(150, 90, noise, fn));
  CAD_CHECK(fn.size() > noise.size());
  // One pixel wide and tall: the rows are four bytes each.
  const Bytes tall(3u * 16384u, 9);
  CAD_CHECK(well_formed(1, 16384, tall, io::png_rgb(1, 16384, tall)));
}

CAD_TEST(flat_images_are_small) {
  // 800 x 800 white with a grey square: 1,920,800 raw bytes.
  const std::uint32_t n = 800;
  Bytes rgb(std::size_t{3} * n * n, 255);
  for (std::size_t j = 200; j < 600; ++j)
    for (std::size_t i = 3u * 200u; i < 3u * 600u; ++i) rgb[j * 3u * n + i] = 150;
  const Bytes f = io::png_rgb(n, n, rgb);
  CAD_CHECK(well_formed(n, n, rgb, f));
  CAD_CHECK(f.size() == 17514u);
  CAD_CHECK(f.size() * 100u < rgb.size());
}
