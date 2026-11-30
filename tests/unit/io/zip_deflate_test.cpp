// zip_deflate_test.cpp — acceptance tests for T-420: zip_deflate, a ZIP writer whose entries are deflated
// with deflate_fixed, or stored when that is not smaller (cad/io/zip.hpp; D-062).
//
// - exact bytes of a two-entry archive (one deflated, one stored), read back by Python's zipfile with
//   matching CRCs;
// - every field of a larger archive, parsed here: local headers and central directory agree; method 8
//   with deflate_fixed's bytes exactly when they are shorter than the data, else method 0 with the data;
//   the CRC and size of the uncompressed data; offsets; the end record; the deflated data inflates back
//   (this file's own inflater);
// - the same refusals as zip_store; the same entries give the same bytes.
#include "cad/io/zip.hpp"
#include "cad_test.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cad/core/crc32.hpp"
#include "cad/io/deflate.hpp"

namespace io = cad::io;
using Bytes = std::vector<std::uint8_t>;

namespace {

Bytes bytes(std::string_view s) { return Bytes(s.begin(), s.end()); }

std::optional<Bytes> zip(const std::vector<io::ZipEntry>& e) {
  return io::zip_deflate(std::span<const io::ZipEntry>(e.data(), e.size()));
}

std::uint32_t u16(const Bytes& z, std::size_t p) {
  return static_cast<std::uint32_t>(z.at(p)) | (static_cast<std::uint32_t>(z.at(p + 1)) << 8);
}
std::uint32_t u32(const Bytes& z, std::size_t p) { return u16(z, p) | (u16(z, p + 2) << 16); }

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

// Checks a whole archive against its entries, field by field; false at the first mismatch.
bool well_formed(const std::vector<io::ZipEntry>& es, const Bytes& z) {
  std::size_t p = 0;
  std::vector<std::uint32_t> offsets;
  std::vector<std::uint32_t> methods;
  std::vector<std::uint32_t> csizes;
  for (const io::ZipEntry& e : es) {
    offsets.push_back(static_cast<std::uint32_t>(p));
    const Bytes d = io::deflate_fixed(std::span<const std::uint8_t>(e.data.data(), e.data.size()));
    const bool deflated = d.size() < e.data.size();
    const Bytes& payload = deflated ? d : e.data;
    methods.push_back(deflated ? 8u : 0u);
    csizes.push_back(static_cast<std::uint32_t>(payload.size()));
    const std::uint32_t crc = cad::core::crc32(std::span<const std::uint8_t>(e.data.data(), e.data.size()));
    if (p + 30 > z.size() || u32(z, p) != 0x04034B50u || u16(z, p + 4) != 20u || u16(z, p + 6) != 0u ||
        u16(z, p + 8) != methods.back() || u16(z, p + 10) != 0u || u16(z, p + 12) != 0x0021u ||
        u32(z, p + 14) != crc || u32(z, p + 18) != payload.size() || u32(z, p + 22) != e.data.size() ||
        u16(z, p + 26) != e.name.size() || u16(z, p + 28) != 0u)
      return false;
    p += 30;
    if (p + e.name.size() + payload.size() > z.size()) return false;
    if (std::string(z.begin() + static_cast<std::ptrdiff_t>(p), z.begin() + static_cast<std::ptrdiff_t>(p + e.name.size())) != e.name)
      return false;
    p += e.name.size();
    if (!std::equal(payload.begin(), payload.end(), z.begin() + static_cast<std::ptrdiff_t>(p))) return false;
    if (deflated) {
      Bytes back;
      if (!inflate_fixed(z, p, p + payload.size(), back) || back != e.data) return false;
    }
    p += payload.size();
  }
  const std::size_t cd = p;
  for (std::size_t k = 0; k < es.size(); ++k) {
    const io::ZipEntry& e = es[k];
    const std::uint32_t crc = cad::core::crc32(std::span<const std::uint8_t>(e.data.data(), e.data.size()));
    if (p + 46 > z.size() || u32(z, p) != 0x02014B50u || u16(z, p + 4) != 20u || u16(z, p + 6) != 20u ||
        u16(z, p + 8) != 0u || u16(z, p + 10) != methods[k] || u16(z, p + 12) != 0u || u16(z, p + 14) != 0x0021u ||
        u32(z, p + 16) != crc || u32(z, p + 20) != csizes[k] || u32(z, p + 24) != e.data.size() ||
        u16(z, p + 28) != e.name.size() || u16(z, p + 30) != 0u || u16(z, p + 32) != 0u || u16(z, p + 34) != 0u ||
        u16(z, p + 36) != 0u || u32(z, p + 38) != 0u || u32(z, p + 42) != offsets[k])
      return false;
    p += 46;
    if (std::string(z.begin() + static_cast<std::ptrdiff_t>(p), z.begin() + static_cast<std::ptrdiff_t>(p + e.name.size())) != e.name)
      return false;
    p += e.name.size();
  }
  const std::size_t cd_size = p - cd;
  if (p + 22 != z.size() || u32(z, p) != 0x06054B50u || u16(z, p + 4) != 0u || u16(z, p + 6) != 0u ||
      u16(z, p + 8) != es.size() || u16(z, p + 10) != es.size() || u32(z, p + 12) != cd_size ||
      u32(z, p + 16) != cd || u16(z, p + 20) != 0u)
    return false;
  return true;
}

}  // namespace

CAD_TEST(exact_bytes) {
  const std::vector<io::ZipEntry> es = {{"a.txt", bytes("hello hello hello hello")}, {"b.bin", {1, 2, 3}}};
  const std::optional<Bytes> z = zip(es);
  const Bytes want = {80, 75, 3, 4, 20, 0, 0, 0, 8, 0, 0, 0, 33, 0, 227, 81, 61, 141, 9, 0, 0, 0, 23, 0, 0, 0, 5, 0, 0, 0, 97, 46, 116, 120, 116, 203, 72, 205, 201, 201, 87, 192, 32, 1, 80, 75, 3, 4, 20, 0, 0, 0, 0, 0, 0, 0, 33, 0, 29, 128, 188, 85, 3, 0, 0, 0, 3, 0, 0, 0, 5, 0, 0, 0, 98, 46, 98, 105, 110, 1, 2, 3, 80, 75, 1, 2, 20, 0, 20, 0, 0, 0, 8, 0, 0, 0, 33, 0, 227, 81, 61, 141, 9, 0, 0, 0, 23, 0, 0, 0, 5, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 97, 46, 116, 120, 116, 80, 75, 1, 2, 20, 0, 20, 0, 0, 0, 0, 0, 0, 0, 33, 0, 29, 128, 188, 85, 3, 0, 0, 0, 3, 0, 0, 0, 5, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 44, 0, 0, 0, 98, 46, 98, 105, 110, 80, 75, 5, 6, 0, 0, 0, 0, 2, 0, 2, 0, 102, 0, 0, 0, 82, 0, 0, 0, 0, 0};
  CAD_REQUIRE(z.has_value());
  CAD_CHECK(*z == want);
  CAD_CHECK(well_formed(es, *z));
  // a.txt is deflated (9 bytes for 23), b.bin stored (deflating 3 bytes gives 5).
  CAD_CHECK(u16(*z, 8) == 8u && u32(*z, 18) == 9u);
}

CAD_TEST(every_field) {
  std::string xml;
  for (int i = 0; i < 400; ++i)
    xml += "<vertex x=\"" + std::to_string(i % 17) + "\" y=\"" + std::to_string(i % 5) + "\" z=\"0\"/>\n";
  Bytes noise(5000);
  std::uint32_t x = 5;
  for (std::uint8_t& v : noise) {
    x = x * 1103515245u + 12345u;
    v = static_cast<std::uint8_t>(x >> 24);
  }
  const std::vector<io::ZipEntry> es = {{"[Content_Types].xml", bytes("<Types><Default Extension=\"model\"/></Types>")},
                                         {"3D/3dmodel.model", bytes(xml)},
                                         {"empty", {}},
                                         {"noise.bin", noise},
                                         {"one", {7}},
                                         {"tie", bytes("aaaa")}};  // deflated to 4 bytes too: stored
  const std::optional<Bytes> z = zip(es);
  CAD_REQUIRE(z.has_value());
  CAD_CHECK(well_formed(es, *z));
  // The model text shrinks more than four times; the noise and the tiny entries are stored.
  CAD_CHECK(z->size() < noise.size() + xml.size() / 4u + 1000u);
  CAD_CHECK(zip(es) == z);
  CAD_CHECK(io::deflate_fixed(bytes("aaaa")).size() == 4u);
  // An empty list is the end record alone.
  const std::optional<Bytes> none = zip({});
  CAD_CHECK(none.has_value() && none->size() == 22u && well_formed({}, *none));
}

CAD_TEST(refusals) {
  CAD_CHECK(!zip({{"", {1}}}).has_value());
  CAD_CHECK(!zip({{std::string(65536, 'n'), {1}}}).has_value());
  CAD_CHECK(zip({{std::string(65535, 'n'), {1}}}).has_value());
  CAD_CHECK(!zip({{"a", {1}}, {"b", {2}}, {"a", {3}}}).has_value());
  std::vector<io::ZipEntry> many(65536);
  for (std::size_t i = 0; i < many.size(); ++i) many[i].name = std::to_string(i);
  CAD_CHECK(!zip(many).has_value());
  many.pop_back();
  CAD_CHECK(zip(many).has_value());
}
