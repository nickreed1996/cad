// png.hpp — an 8-bit RGB image written as the bytes of a PNG file (SPEC §11, D-058 point 5).
//
// What it is for: `cad render` has to hand out an image, and PNG is what review platforms and
// browsers show. The encoder is ours, so the project keeps no third-party dependency (D-001).
//
// The deflate stream uses stored (uncompressed) blocks only. That is what makes the encoder small:
// no match finder, no Huffman tables, no hash chains. The bytes it produces are a valid PNG that
// every reader opens, and they are bit-for-bit the same on every machine and in every build (D-004)
// because nothing here rounds, reassociates or orders by an address.
//
// The layout, in short:
//   signature 137 80 78 71 13 10 26 10
//   chunk IHDR: width, height, bit depth 8, colour type 2, compression 0, filter 0, interlace 0
//   chunk IDAT: the zlib stream 0x78 0x01, then the raw image in stored blocks of at most 65535
//     bytes (block byte, LEN and NLEN little-endian), then the Adler-32 of the raw image
//   chunk IEND: empty
// A chunk is its data length, its four type bytes, its data, then the CRC-32 of type and data
// together; every multi-byte integer of the PNG and zlib layers is big-endian except LEN and NLEN.
// The raw image is, per row from the top, one filter byte 0 then that row's pixels.
//
// What it does not do: no compression (the stored blocks hold the pixels as they came), no alpha or
// greyscale (colour type 2 only), no bit depth other than 8, no interlacing, no other chunk types,
// and no reading of PNG files.
//
// Filter 0 is used on every row: a filter only helps compression, which stored blocks do not do. The
// image goes into a single IDAT chunk, which the format allows and which is the simplest writer.
//
// Constants that come from the format: 65535 is the largest LEN a stored block can hold, and
// 2147483647 (2^31 - 1) is PNG's limit on the length of one chunk.
//
// Cost: O(bytes) time and memory. Thread safety: both functions are pure — they read their input and
// allocate only for the result — so any number of threads may call them concurrently.
//
// Decisions: D-058 (PNG output for `cad render`), D-001 (no third-party encoder), D-004
// (reproducible bytes).
#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "cad/core/crc32.hpp"

namespace cad::io {

// The zlib Adler-32 checksum, which every zlib stream ends with. a starts at 1 and b at 0; for each
// byte x of data, in order, a = (a + x) % 65521 and then b = (b + a) % 65521; the result is
// (b << 16) | a. Empty data gives 1. Exact integers only, so the value is reproducible (D-004).
inline std::uint32_t adler32(std::span<const std::uint8_t> data) {
  std::uint32_t a = 1u;
  std::uint32_t b = 0u;
  for (const std::uint8_t x : data) {
    a = (a + static_cast<std::uint32_t>(x)) % 65521u;
    b = (b + a) % 65521u;
  }
  return (b << 16) | a;
}

// The bytes of a PNG file holding an RGB image. width and height are in pixels; rgb holds the pixels
// row by row from the top, each row left to right, three bytes (red, green, blue) per pixel, so
// rgb.size() must be 3 * width * height.
//
// Returns the empty vector when width or height is 0, when rgb.size() != 3 * width * height, or when
// the IDAT data would be longer than 2147483647 bytes. Otherwise returns signature, chunk IHDR, chunk
// IDAT, chunk IEND, in that order; see the file header for the layout of each.
//
// The size checks are done in std::uint64_t and w * h is only formed once the divisions below have
// shown it cannot wrap, so no input makes the size arithmetic overflow.
//
// Cost: O(bytes). Thread safety: pure, and safe to call concurrently.
inline std::vector<std::uint8_t> png_rgb(std::uint32_t width, std::uint32_t height,
                                         std::span<const std::uint8_t> rgb) {
  // PNG's limit on one chunk's data, and the largest LEN a stored deflate block holds.
  const std::uint64_t kMaxChunk = 2147483647ull;
  const std::uint64_t kMaxBlock = 65535ull;
  if (width == 0u || height == 0u) {
    return {};
  }
  const std::uint64_t w = width;
  const std::uint64_t h = height;
  const std::uint64_t n = rgb.size();
  const std::uint64_t pixels = n / 3ull;
  // Rejects anything but rgb.size() == 3 * w * h. w > pixels / h is the overflow guard: it fails
  // before w * h is formed whenever the product would exceed pixels.
  if (w > pixels / h || w * h != pixels || n != 3ull * pixels) {
    return {};
  }
  const std::uint64_t row_bytes = 1ull + 3ull * w;
  if (h > kMaxChunk / row_bytes) {
    return {};
  }
  const std::uint64_t raw = h * row_bytes;
  const std::uint64_t blocks = (raw + kMaxBlock - 1ull) / kMaxBlock;
  const std::uint64_t idat = 2ull + raw + 5ull * blocks + 4ull;
  if (idat > kMaxChunk) {
    return {};
  }

  std::vector<std::uint8_t> out;
  out.reserve(8ull + 25ull + 12ull + idat + 12ull);

  auto put_be = [](std::vector<std::uint8_t>& dest, std::uint64_t value, int nbytes) {
    for (int i = nbytes - 1; i >= 0; --i) {
      dest.push_back(static_cast<std::uint8_t>((value >> (8 * i)) & 0xFFull));
    }
  };
  auto put_le = [](std::vector<std::uint8_t>& dest, std::uint64_t value, int nbytes) {
    for (int i = 0; i < nbytes; ++i) {
      dest.push_back(static_cast<std::uint8_t>((value >> (8 * i)) & 0xFFull));
    }
  };
  auto put_chunk = [&put_be](std::vector<std::uint8_t>& dest, const char* type,
                             std::span<const std::uint8_t> data) {
    put_be(dest, data.size(), 4);
    std::uint32_t crc = 0u;
    for (int i = 0; i < 4; ++i) {
      const std::uint8_t byte = static_cast<unsigned char>(type[i]);
      dest.push_back(byte);
      crc = cad::core::crc32_update(crc, std::span<const std::uint8_t>(&byte, 1));
    }
    dest.insert(dest.end(), data.begin(), data.end());
    crc = cad::core::crc32_update(crc, data);
    put_be(dest, crc, 4);
  };

  const std::uint8_t sig[8] = {137u, 80u, 78u, 71u, 13u, 10u, 26u, 10u};
  out.insert(out.end(), sig, sig + 8);

  std::vector<std::uint8_t> ihdr;
  ihdr.reserve(13);
  put_be(ihdr, w, 4);
  put_be(ihdr, h, 4);
  ihdr.push_back(8u);
  ihdr.push_back(2u);
  ihdr.push_back(0u);
  ihdr.push_back(0u);
  ihdr.push_back(0u);
  put_chunk(out, "IHDR", ihdr);

  std::vector<std::uint8_t> rawimg;
  rawimg.reserve(raw);
  for (std::uint64_t y = 0; y < h; ++y) {
    rawimg.push_back(0u);
    const std::size_t begin = static_cast<std::size_t>(y * 3ull * w);
    rawimg.insert(rawimg.end(), rgb.begin() + static_cast<std::ptrdiff_t>(begin),
                  rgb.begin() + static_cast<std::ptrdiff_t>(begin + 3ull * w));
  }

  std::vector<std::uint8_t> zdata;
  zdata.reserve(idat);
  zdata.push_back(0x78u);
  zdata.push_back(0x01u);
  for (std::uint64_t off = 0; off < raw; off += kMaxBlock) {
    const std::uint64_t rest = raw - off;
    const std::uint64_t len = rest < kMaxBlock ? rest : kMaxBlock;
    zdata.push_back(rest == len ? 1u : 0u);
    put_le(zdata, len, 2);
    put_le(zdata, len ^ 0xFFFFull, 2);
    zdata.insert(zdata.end(), rawimg.begin() + static_cast<std::ptrdiff_t>(off),
                 rawimg.begin() + static_cast<std::ptrdiff_t>(off + len));
  }
  put_be(zdata, adler32(rawimg), 4);
  put_chunk(out, "IDAT", zdata);

  put_chunk(out, "IEND", std::span<const std::uint8_t>{});

  return out;
}

}  // namespace cad::io
