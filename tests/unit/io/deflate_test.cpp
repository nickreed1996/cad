// deflate_test.cpp — acceptance tests for T-418: deflate_fixed, a raw deflate stream of one block with
// the fixed Huffman codes and greedy LZ77 matching by a one-entry hash table (cad/io/deflate.hpp, D-061).
//
// The test carries its own small inflater for fixed-code blocks, which returns the bytes and the tokens
// (literals and length/distance pairs), so a stream is checked both for what it decodes to and for the
// matches the rule must find:
// - exact bytes for tiny inputs (the bit order of the header, the codes and the padding);
// - the tokens: the 258 cap on a length, the 32768 limit on a distance, matches that overlap themselves;
// - round trips of text, noise, runs, image rows and an empty input;
// - the exact size and CRC-32 of two larger streams, which pin the greedy rule and the hash table.
#include "cad/io/deflate.hpp"
#include "cad_test.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>
#include <vector>

#include "cad/core/crc32.hpp"

namespace io = cad::io;

namespace {

using Bytes = std::vector<std::uint8_t>;

struct Token {
  std::uint32_t len = 0;   // 0 for a literal
  std::uint32_t value = 0; // the literal byte, or the distance
  bool operator==(const Token&) const = default;
};

struct Inflated {
  bool ok = false;
  Bytes out;
  std::vector<Token> tokens;
};

constexpr std::array<std::uint32_t, 29> kLenBase{3,  4,  5,  6,  7,  8,  9,  10, 11,  13,  15,  17,  19,  23, 27,
                                                 31, 35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258};
constexpr std::array<std::uint32_t, 29> kLenExtra{0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2,
                                                  2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0};
constexpr std::array<std::uint32_t, 30> kDistBase{1,   2,   3,   4,   5,   7,    9,    13,   17,   25,
                                                  33,  49,  65,  97,  129, 193,  257,  385,  513,  769,
                                                  1025, 1537, 2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577};
constexpr std::array<std::uint32_t, 30> kDistExtra{0, 0, 0, 0, 1, 1, 2, 2,  3,  3,  4,  4,  5,  5,  6,
                                                   6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13};

// Inflates a stream that must be exactly one final fixed-code block, its padding bits zero and no
// byte after it.
Inflated inflate_fixed(const Bytes& s) {
  Inflated r;
  std::size_t pos = 0;  // bit position
  bool bad = false;
  const auto bit = [&]() -> std::uint32_t {
    if (pos / 8 >= s.size()) {
      bad = true;
      return 0;
    }
    const std::uint32_t b = (static_cast<std::uint32_t>(s[pos / 8]) >> (pos % 8)) & 1u;
    ++pos;
    return b;
  };
  const auto bits = [&](std::uint32_t n) {  // LSB first
    std::uint32_t v = 0;
    for (std::uint32_t k = 0; k < n; ++k) v |= bit() << k;
    return v;
  };
  const auto code = [&](std::uint32_t n) {  // MSB first
    std::uint32_t v = 0;
    for (std::uint32_t k = 0; k < n; ++k) v = (v << 1) | bit();
    return v;
  };
  if (bits(1) != 1u || bits(2) != 1u) return r;
  for (;;) {
    if (bad) return r;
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
        if (c < 0x190u || c > 0x1FFu) return r;
        sym = 144u + (c - 0x190u);
      }
    }
    if (bad) return r;
    if (sym < 256u) {
      r.out.push_back(static_cast<std::uint8_t>(sym));
      r.tokens.push_back({0u, sym});
      continue;
    }
    if (sym == 256u) break;
    if (sym > 285u) return r;
    const std::uint32_t len = kLenBase[sym - 257u] + bits(kLenExtra[sym - 257u]);
    const std::uint32_t dc = code(5);
    if (dc > 29u) return r;
    const std::uint32_t dist = kDistBase[dc] + bits(kDistExtra[dc]);
    if (bad || dist > r.out.size() || dist > 32768u) return r;
    for (std::uint32_t k = 0; k < len; ++k) r.out.push_back(r.out[r.out.size() - dist]);
    r.tokens.push_back({len, dist});
  }
  // Padding: the rest of the last byte is zero bits, and the stream ends there.
  while (pos % 8 != 0)
    if (bit() != 0u) return r;
  if (bad || pos / 8 != s.size()) return r;
  r.ok = true;
  return r;
}

Bytes deflate(const Bytes& b) { return io::deflate_fixed(std::span<const std::uint8_t>(b.data(), b.size())); }

Bytes text(std::string_view t) { return Bytes(t.begin(), t.end()); }

// A deterministic byte sequence: x = x * 1103515245 + 12345 (mod 2^32), each byte (x >> 16) % alphabet.
Bytes lcg(std::size_t n, std::uint32_t alphabet, std::uint32_t seed) {
  Bytes b(n);
  std::uint32_t x = seed;
  for (std::size_t i = 0; i < n; ++i) {
    x = x * 1103515245u + 12345u;
    b[i] = static_cast<std::uint8_t>((x >> 16) % alphabet);
  }
  return b;
}

bool round_trip(const Bytes& b) {
  const Inflated r = inflate_fixed(deflate(b));
  return r.ok && r.out == b;
}

}  // namespace

CAD_TEST(exact_small_streams) {
  CAD_CHECK(deflate({}) == (Bytes{0x03, 0x00}));
  CAD_CHECK(deflate(text("a")) == (Bytes{0x4b, 0x04, 0x00}));
  // a, b, c, then one match of 6 at distance 3 (it overlaps the bytes it produces).
  CAD_CHECK(deflate(text("abcabcabc")) == (Bytes{0x4b, 0x4c, 0x4a, 0x86, 0x20, 0x00}));
  const Inflated r = inflate_fixed(deflate(text("abcabcabc")));
  CAD_CHECK(r.ok && r.tokens == (std::vector<Token>{{0, 'a'}, {0, 'b'}, {0, 'c'}, {6, 3}}));
  // Literals from both halves of the literal table (8-bit codes below 144, 9-bit codes from 144).
  const Bytes hi{0, 143, 144, 255, 7};
  const Inflated h = inflate_fixed(deflate(hi));
  CAD_CHECK(h.ok && h.out == hi && h.tokens.size() == 5u);
}

CAD_TEST(tokens) {
  // 1000 equal bytes: one literal, then matches at distance 1 capped at 258: 258, 258, 258, 225.
  {
    const Inflated r = inflate_fixed(deflate(Bytes(1000, 'a')));
    CAD_CHECK(r.ok && r.out == Bytes(1000, 'a'));
    CAD_CHECK(r.tokens == (std::vector<Token>{{0, 'a'}, {258, 1}, {258, 1}, {258, 1}, {225, 1}}));
  }
  // Fewer than three bytes left are literals: "aaaa" is a, then a match of 3 at distance 1.
  {
    const Inflated r = inflate_fixed(deflate(text("aaaa")));
    CAD_CHECK(r.ok && r.tokens == (std::vector<Token>{{0, 'a'}, {3, 1}}));
    const Inflated q = inflate_fixed(deflate(text("aa")));
    CAD_CHECK(q.ok && q.tokens == (std::vector<Token>{{0, 'a'}, {0, 'a'}}));
  }
  // The distance limit: XYZ at 0 and again at 32768 is a match of distance 32768; at 32769 it is not.
  {
    Bytes b(32768 + 3, 0);
    b[0] = 'X', b[1] = 'Y', b[2] = 'Z';
    b[32768] = 'X', b[32769] = 'Y', b[32770] = 'Z';
    const Inflated r = inflate_fixed(deflate(b));
    CAD_CHECK(r.ok && r.out == b && !r.tokens.empty() && r.tokens.back() == (Token{3, 32768}));
    Bytes c(32769 + 3, 0);
    c[0] = 'X', c[1] = 'Y', c[2] = 'Z';
    c[32769] = 'X', c[32770] = 'Y', c[32771] = 'Z';
    const Inflated q = inflate_fixed(deflate(c));
    CAD_REQUIRE(q.ok && q.out == c && q.tokens.size() >= 3u);
    const std::size_t n = q.tokens.size();
    CAD_CHECK(q.tokens[n - 3] == (Token{0, 'X'}) && q.tokens[n - 2] == (Token{0, 'Y'}) &&
              q.tokens[n - 1] == (Token{0, 'Z'}));
  }
  // Only the most recent position of a 3-byte sequence is a candidate: in "abcXabcYabc" the last abc
  // matches the second (distance 4), not the first.
  {
    const Inflated r = inflate_fixed(deflate(text("abcXabcYabcZ")));
    CAD_CHECK(r.ok && r.tokens == (std::vector<Token>{{0, 'a'}, {0, 'b'}, {0, 'c'}, {0, 'X'}, {3, 4}, {0, 'Y'},
                                                      {3, 4}, {0, 'Z'}}));
  }
}

CAD_TEST(round_trips) {
  CAD_CHECK(round_trip({}));
  CAD_CHECK(round_trip(text("The quick brown fox jumps over the lazy dog; the quick brown fox.")));
  CAD_CHECK(round_trip(lcg(70000, 256, 7)));
  CAD_CHECK(round_trip(lcg(70000, 3, 9)));
  // Image rows as png_rgb lays them out: a filter byte 0, then grey and white pixels.
  Bytes img;
  for (std::uint32_t j = 0; j < 300; ++j) {
    img.push_back(0);
    for (std::uint32_t i = 0; i < 300; ++i) {
      const std::uint8_t v = (i > 40 + j / 3 && i < 260 && j > 30 && j < 270) ? static_cast<std::uint8_t>(60 + j % 7) : 255;
      img.push_back(v), img.push_back(v), img.push_back(v);
    }
  }
  CAD_CHECK(round_trip(img));
  CAD_CHECK(deflate(img).size() * 20u < img.size());
}

CAD_TEST(pinned_streams) {
  // A million zero bytes: a literal, then 3875 matches of 258 and one of 249, at distance 1.
  {
    const Bytes z(1000000, 0);
    const Bytes s = deflate(z);
    CAD_CHECK(s.size() == 6302u);
    CAD_CHECK(cad::core::crc32(std::span<const std::uint8_t>(s.data(), s.size())) == 0x5431207eu);
  }
  // 200000 bytes over four letters: many short matches, so the stream depends on every detail of the
  // rule (the hash, the most recent candidate, the positions inside a match entered in the table).
  {
    const Bytes b = lcg(200000, 4, 12345);
    const Bytes s = deflate(b);
    CAD_CHECK(s.size() == 117848u);
    CAD_CHECK(cad::core::crc32(std::span<const std::uint8_t>(s.data(), s.size())) == 0x5e2ca665u);
    const Inflated r = inflate_fixed(s);
    CAD_CHECK(r.ok && r.out == b);
  }
  // 300000 bytes over forty letters: 64000 three-byte sequences share the 32768 slots of the table, so
  // which position a slot holds, and with it the stream, depends on the hash itself.
  {
    const Bytes b = lcg(300000, 40, 777);
    const Bytes s = deflate(b);
    CAD_CHECK(s.size() == 295396u);
    CAD_CHECK(cad::core::crc32(std::span<const std::uint8_t>(s.data(), s.size())) == 0x1e8005bbu);
    const Inflated r = inflate_fixed(s);
    CAD_CHECK(r.ok && r.out == b);
  }
}
