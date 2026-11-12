// crc32.hpp — CRC-32, the checksum ZIP (and therefore 3MF) records for every stored entry
// (SPEC §11.1).
//
// What it is for: a 3MF file is a ZIP package and every ZIP entry stores the CRC-32 of the bytes it
// holds, so writing one needs this checksum. The values must match what every other CRC-32
// implementation produces (zlib, PNG, ZIP), otherwise a reader rejects the file.
//
// CRC-32 detects accidental corruption. It is not a hash for identity or for security: cache keys and
// fingerprints use hash.hpp's FNV-1a, and neither function is cryptographic.
//
// It must not change. The parameters are those of the standard CRC-32 (IEEE 802.3, ISO-HDLC): the
// reflected polynomial 0xEDB88320, an initial value and a final XOR of 0xFFFFFFFF, and each byte fed
// least significant bit first. Every ZIP reader checks the values these produce, so changing any of
// them would make files this library writes unreadable.
//
// The 256-entry table is built at compile time by a constexpr function instead of being written out:
// a literal table cannot be checked against the definition by eye, and generating it makes every
// entry equal to eight steps of that definition by construction.
//
// The functions come in an update form and a one-shot form. crc32_update(crc, data) continues the
// checksum of some bytes with more bytes, so a writer that emits an entry in pieces can checksum each
// piece as it goes and never hold the whole entry in memory; crc32(data) is crc32_update(0, data).
//
// Bytes of a string are taken through unsigned char, so a byte above 127 feeds its value 128 .. 255
// and never a sign-extended value.
//
// Complexity: O(n) in the number of bytes, one table lookup per byte. Thread safety: the functions are
// pure and the table is a constant, so any number of threads may call them concurrently.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

namespace cad::core {

// The reflected CRC-32 polynomial (IEEE 802.3, ISO-HDLC; 0x04C11DB7 bit-reversed).
inline constexpr std::uint32_t kCrc32Poly = 0xEDB88320u;

// The 256-entry table: entry i (0 .. 255) is i after 8 steps of
//   c = (c & 1u) ? (c >> 1) ^ kCrc32Poly : c >> 1
// which is one reflected CRC-32 step per bit of i. Used only to build kCrc32Table.
constexpr std::array<std::uint32_t, 256> make_crc32_table() noexcept {
  std::array<std::uint32_t, 256> table{};
  for (std::size_t i = 0; i < table.size(); ++i) {
    std::uint32_t c = static_cast<std::uint32_t>(i);
    for (int k = 0; k < 8; ++k) {
      c = (c & 1u) != 0u ? (c >> 1) ^ kCrc32Poly : c >> 1;
    }
    table[i] = c;
  }
  return table;
}

// The table of eight reflected CRC-32 steps for each byte value, in table order.
inline constexpr std::array<std::uint32_t, 256> kCrc32Table = make_crc32_table();

// Continues a CRC-32: with crc the CRC-32 of some bytes X (0 for no bytes), returns the CRC-32 of X
// followed by data. Exactly:
//   c = crc ^ 0xFFFFFFFFu;
//   for each byte v of data, in order: c = kCrc32Table[(c ^ v) & 0xFFu] ^ (c >> 8);
//   return c ^ 0xFFFFFFFFu;
// So crc32_update(crc32_update(0, x), y) == crc32_update(0, x followed by y). Empty data returns crc
// unchanged. Usable in a constant expression.
constexpr std::uint32_t crc32_update(std::uint32_t crc, std::span<const std::uint8_t> data) noexcept {
  std::uint32_t c = crc ^ 0xFFFFFFFFu;
  for (const std::uint8_t v : data) {
    c = kCrc32Table[(c ^ static_cast<std::uint32_t>(v)) & 0xFFu] ^ (c >> 8);
  }
  return c ^ 0xFFFFFFFFu;
}

// The same over the bytes of s; each char is converted through unsigned char, so a byte above 127
// feeds its value 128 .. 255, never a sign-extended value. Embedded zero bytes are fed like any other
// byte, and an empty view returns crc unchanged. Usable in a constant expression.
constexpr std::uint32_t crc32_update(std::uint32_t crc, std::string_view s) noexcept {
  std::uint32_t c = crc ^ 0xFFFFFFFFu;
  for (const char ch : s) {
    const std::uint32_t v = static_cast<std::uint32_t>(static_cast<unsigned char>(ch));
    c = kCrc32Table[(c ^ v) & 0xFFu] ^ (c >> 8);
  }
  return c ^ 0xFFFFFFFFu;
}

// The CRC-32 of data: crc32_update(0, data). 0 for no bytes. Usable in a constant expression.
constexpr std::uint32_t crc32(std::span<const std::uint8_t> data) noexcept {
  return crc32_update(0u, data);
}

// The CRC-32 of the bytes of s: crc32_update(0, s). 0 for an empty view. Usable in a constant
// expression.
constexpr std::uint32_t crc32(std::string_view s) noexcept { return crc32_update(0u, s); }

}  // namespace cad::core
