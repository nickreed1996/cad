// crc32_test.cpp — acceptance tests for T-092: CRC-32 in cad/core/crc32.hpp.
//
// The values must match zlib, PNG and ZIP, so most checks compare against published check values and
// against a bit-at-a-time model written here from the definition (independent of the table the code
// under test builds).
#include "cad/core/crc32.hpp"
#include "cad_test.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace c = cad::core;

namespace {

static_assert(c::kCrc32Poly == 0xEDB88320u);
static_assert(c::kCrc32Table.size() == 256);
static_assert(c::kCrc32Table[0] == 0x00000000u);
static_assert(c::kCrc32Table[1] == 0x77073096u);
static_assert(c::kCrc32Table[128] == 0xEDB88320u);
static_assert(c::kCrc32Table[255] == 0x2D02EF8Du);
// Usable in constant expressions, with the published check value.
static_assert(c::crc32("123456789") == 0xCBF43926u);
static_assert(c::crc32("") == 0u);
static_assert(c::crc32_update(c::crc32("1234"), "56789") == 0xCBF43926u);
static_assert(noexcept(c::crc32("x")));
static_assert(noexcept(c::crc32_update(0u, std::string_view("x"))));

constexpr std::uint32_t span_crc_constexpr() {
  const std::array<std::uint8_t, 3> d{0x61, 0x62, 0x63};
  return c::crc32(std::span<const std::uint8_t>(d.data(), d.size()));
}
static_assert(span_crc_constexpr() == 0x352441C2u);

// Bit-at-a-time model of the definition: reflected, init and final XOR 0xFFFFFFFF.
std::uint32_t model(const std::vector<std::uint8_t>& d) {
  std::uint32_t r = 0xFFFFFFFFu;
  for (std::uint8_t v : d) {
    r ^= v;
    for (int k = 0; k < 8; ++k) {
      r = (r & 1u) != 0u ? (r >> 1) ^ 0xEDB88320u : r >> 1;
    }
  }
  return r ^ 0xFFFFFFFFu;
}

std::vector<std::uint8_t> bytes_of(std::string_view s) {
  std::vector<std::uint8_t> v;
  for (char ch : s) {
    v.push_back(static_cast<std::uint8_t>(static_cast<unsigned char>(ch)));
  }
  return v;
}

std::uint32_t crc_span(const std::vector<std::uint8_t>& d) {
  return c::crc32(std::span<const std::uint8_t>(d.data(), d.size()));
}

struct SplitMix {
  std::uint64_t s;
  std::uint64_t next() {
    std::uint64_t z = (s += 0x9E3779B97F4A7C15ULL);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31);
  }
};

std::vector<std::uint8_t> random_bytes(SplitMix& g, std::size_t n) {
  std::vector<std::uint8_t> d(n);
  for (std::uint8_t& v : d) {
    v = static_cast<std::uint8_t>(g.next() & 0xFFu);
  }
  return d;
}

}  // namespace

CAD_TEST(published_vectors) {
  CAD_CHECK(c::crc32("") == 0x00000000u);
  CAD_CHECK(c::crc32("a") == 0xE8B7BE43u);
  CAD_CHECK(c::crc32("abc") == 0x352441C2u);
  CAD_CHECK(c::crc32("message digest") == 0x20159D7Fu);
  CAD_CHECK(c::crc32("123456789") == 0xCBF43926u);
  CAD_CHECK(c::crc32("The quick brown fox jumps over the lazy dog") == 0x414FA339u);
  CAD_CHECK(c::crc32(std::string(32, '\0')) == 0x190A55ADu);
  CAD_CHECK(c::crc32(std::string(32, '\xff')) == 0xFF6CAB0Bu);
}

CAD_TEST(table_matches_definition) {
  for (std::uint32_t i = 0; i < 256; ++i) {
    std::uint32_t r = i;
    for (int k = 0; k < 8; ++k) {
      r = (r & 1u) != 0u ? (r >> 1) ^ 0xEDB88320u : r >> 1;
    }
    CAD_CHECK(c::kCrc32Table[i] == r);
  }
}

CAD_TEST(bytes_above_127_are_unsigned) {
  const std::string_view s("\x80\xff\xc3\xa9\x00\x7f", 6);
  const std::vector<std::uint8_t> d = bytes_of(s);
  CAD_CHECK(d.size() == 6);
  CAD_CHECK(c::crc32(s) == model(d));
  CAD_CHECK(crc_span(d) == model(d));
  CAD_CHECK(c::crc32(std::string_view("a\0b", 3)) != c::crc32("ab"));
  CAD_CHECK(c::crc32(std::string_view("a\0b", 3)) == model(bytes_of(std::string_view("a\0b", 3))));
  for (unsigned v = 0; v < 256; ++v) {
    const char ch = static_cast<char>(static_cast<unsigned char>(v));
    const std::uint32_t want = model(std::vector<std::uint8_t>{static_cast<std::uint8_t>(v)});
    CAD_CHECK(c::crc32(std::string_view(&ch, 1)) == want);
  }
}

CAD_TEST(random_data_matches_model) {
  SplitMix g{0x5EEDC3C3ULL};
  for (int trial = 0; trial < 200; ++trial) {
    const std::size_t n = static_cast<std::size_t>(g.next() % 2000u);
    const std::vector<std::uint8_t> d = random_bytes(g, n);
    const std::uint32_t want = model(d);
    CAD_CHECK(crc_span(d) == want);
    const std::string s(d.begin(), d.end());
    CAD_CHECK(c::crc32(std::string_view(s)) == want);
  }
  const std::vector<std::uint8_t> big = random_bytes(g, std::size_t{1} << 20);
  CAD_CHECK(crc_span(big) == model(big));
}

CAD_TEST(update_in_pieces) {
  SplitMix g{0xC0FFEEULL};
  for (int trial = 0; trial < 100; ++trial) {
    const std::size_t n = static_cast<std::size_t>(g.next() % 600u);
    const std::vector<std::uint8_t> d = random_bytes(g, n);
    const std::uint32_t whole = crc_span(d);
    // Every split point, span overload.
    for (std::size_t k = 0; k <= n; k += 1 + static_cast<std::size_t>(g.next() % 7u)) {
      const std::span<const std::uint8_t> all(d.data(), d.size());
      const std::uint32_t a = c::crc32_update(0u, all.first(k));
      CAD_CHECK(c::crc32_update(a, all.subspan(k)) == whole);
    }
    // Many pieces, string_view overload, including empty pieces.
    const std::string s(d.begin(), d.end());
    std::uint32_t r = 0u;
    std::size_t pos = 0;
    while (pos < s.size()) {
      const std::size_t len = static_cast<std::size_t>(g.next() % 40u);
      const std::size_t take = len < s.size() - pos ? len : s.size() - pos;
      r = c::crc32_update(r, std::string_view(s).substr(pos, take));
      pos += take;
    }
    CAD_CHECK(r == whole);
  }
  // An empty piece leaves any value unchanged.
  CAD_CHECK(c::crc32_update(0xCBF43926u, std::string_view()) == 0xCBF43926u);
  CAD_CHECK(c::crc32_update(0x12345678u, std::span<const std::uint8_t>()) == 0x12345678u);
}
