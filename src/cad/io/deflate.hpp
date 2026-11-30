// deflate_fixed: bytes compressed as one raw deflate block with the fixed Huffman codes.
//
// What it makes. deflate_fixed(data) returns a raw deflate stream (RFC 1951) holding exactly one
// block written with the fixed Huffman codes (section 3.2.6) followed by the end-of-block symbol.
// There is no zlib header and no adler32: the callers that need them (the PNG writer) add their own
// container. The stream layout is: BFINAL = 1, BTYPE = 1, the LZ77 symbols, symbol 256, then zero
// bits to the end of the last byte. Bits fill each output byte from its least significant bit up; a
// value with extra bits is written least significant bit first; a Huffman code is written most
// significant bit first. An empty input gives the two bytes 0x03 0x00.
//
// Matching rule. A one-entry-per-slot hash table of the 3-byte prefixes seen so far, head[h] the
// most recent position with hash h. At position i the table offers one candidate; if it matches the
// three bytes at i and lies within the 32768-byte window, the match is extended to at most 258 bytes
// and emitted, otherwise a literal is emitted. Positions covered by a match are still entered into
// the table so the next match can start from them. The rule is greedy: no lazy matching, no choice
// between candidate positions, no second pass.
//
// Why. D-061: a render is mostly flat colour, so even the fixed codes shrink it about 60 times, and
// the stored blocks png_rgb writes today never shrink anything. Fixed codes and greedy matching keep
// the encoder short and every output byte determined by the rule above (D-004); dynamic codes and
// lazy matching would compress more and need more code and more rules. One slot per hash because the
// most recent position is the nearest candidate and nearer distances have shorter codes. 32768 is
// the largest distance deflate can encode, 258 the longest match, 3 the shortest.
//
// What it does not do. No zlib header or checksum, no dynamic Huffman codes, no stored blocks, no
// decoding. Noisy data grows rather than shrinks: bytes 144 .. 255 cost a 9-bit literal code, and
// there is no stored-block fallback to catch that.
//
// Limit: the table holds positions in 32 bits, so data must be shorter than 4294967295 bytes (0xFFFFFFFF
// marks an empty slot); png_rgb's limit of 2^31 - 1 bytes keeps it well below that.
//
// Cost: O(n) time and a 32768-entry table. Thread safety: pure, no state between calls and no
// globals. Decisions: D-061 (the format and the rule), D-001 (standard library only), D-004
// (reproducible output: the stream depends on the input bytes and nothing else).

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

namespace cad::io::detail {

// The largest match distance deflate can encode, and the longest and shortest match lengths.
inline constexpr std::size_t k_max_distance = 32768;
inline constexpr std::size_t k_max_match = 258;
inline constexpr std::size_t k_min_match = 3;
// Size of the prefix hash table; hash() returns the top 15 bits of a 32-bit product.
inline constexpr std::size_t k_hash_slots = 32768;

// Length symbol 257 + k, k = 0 .. 28. k_length_base[k] is the shortest length the symbol stands for,
// k_length_extra[k] the number of extra bits that follow the symbol and hold length - base.
inline constexpr std::array<std::uint16_t, 29> k_length_base{
    3,   4,   5,   6,   7,   8,   9,   10,  11,  13,  15,  17,  19,  23,  27,  31,
    35,  43,  51,  59,  67,  83,  99,  115, 131, 163, 195, 227, 258};
inline constexpr std::array<std::uint8_t, 29> k_length_extra{
    0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2,
    3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0};

// Distance code d, d = 0 .. 29. k_distance_base[d] is the shortest distance the code stands for,
// k_distance_extra[d] the number of extra bits that follow it and hold distance - base.
inline constexpr std::array<std::uint16_t, 30> k_distance_base{
    1,     2,     3,     4,     5,     7,     9,     13,    17,    25,
    33,    49,    65,    97,    129,   193,   257,   385,   513,   769,
    1025,  1537,  2049,  3073,  4097,  6145,  8193,  12289, 16385, 24577};
inline constexpr std::array<std::uint8_t, 30> k_distance_extra{
    0,  0,  0,  0,  1,  1,  2,  2,  3,  3,  4,  4,  5,  5,  6,
    6,  7,  7,  8,  8,  9,  9,  10, 10, 11, 11, 12, 12, 13, 13};

// Appends bits to a byte vector. Fewer than 8 bits stay pending between calls; flush() emits them.
struct bit_writer {
    // The output. Must outlive the writer.
    std::vector<std::uint8_t>* out;
    // The bits not yet emitted, held in its low bits, next to emit first.
    std::uint32_t pending = 0;
    // Number of valid bits in pending; always below 8 between calls.
    int pending_bits = 0;

    // Appends the low count bits of value, least significant bit first. count <= 16; count 0
    // appends nothing.
    void write(std::uint32_t value, int count) {
        if (count == 0) {
            return;
        }
        pending |= (value & ((1u << count) - 1u)) << static_cast<unsigned>(pending_bits);
        pending_bits += count;
        while (pending_bits >= 8) {
            out->push_back(static_cast<std::uint8_t>(pending & 0xFFu));
            pending >>= 8;
            pending_bits -= 8;
        }
    }

    // Appends a Huffman code of count bits, most significant bit first.
    void write_code(std::uint32_t code, int count) {
        std::uint32_t reversed = 0;
        for (int bit = 0; bit < count; ++bit) {
            reversed = (reversed << 1) | ((code >> static_cast<unsigned>(bit)) & 1u);
        }
        write(reversed, count);
    }

    // Emits the bits left over at the end of the stream, padding the byte with zero bits.
    void flush() {
        if (pending_bits > 0) {
            out->push_back(static_cast<std::uint8_t>(pending & 0xFFu));
            pending = 0;
            pending_bits = 0;
        }
    }
};

// The literal/length code of symbol s (0 .. 287) in the fixed tree: the code and its bit length.
inline std::pair<std::uint32_t, int> literal_length_code(int symbol) {
    if (symbol <= 143) {
        return {static_cast<std::uint32_t>(0x30 + symbol), 8};
    }
    if (symbol <= 255) {
        return {static_cast<std::uint32_t>(0x190 + (symbol - 144)), 9};
    }
    if (symbol <= 279) {
        return {static_cast<std::uint32_t>(symbol - 256), 7};
    }
    return {static_cast<std::uint32_t>(0xC0 + (symbol - 280)), 8};
}

// The length symbol index k (0 .. 28) for a match length: the largest k with
// k_length_base[k] <= length. length is 3 .. 258.
inline int length_symbol(std::size_t length) {
    for (int k = 28; k > 0; --k) {
        if (length >= k_length_base[static_cast<std::size_t>(k)]) {
            return k;
        }
    }
    return 0;
}

// The distance code d (0 .. 29) for a match distance: the largest d with
// k_distance_base[d] <= distance. distance is 1 .. k_max_distance.
inline int distance_code(std::uint32_t distance) {
    for (int d = 29; d > 0; --d) {
        if (distance >= static_cast<std::uint32_t>(k_distance_base[static_cast<std::size_t>(d)])) {
            return d;
        }
    }
    return 0;
}

// Writes the length symbol and its extra bits for a match length of 3 .. 258.
inline void write_length(bit_writer& bits, std::size_t length) {
    const int k = length_symbol(length);
    const std::pair<std::uint32_t, int> code = literal_length_code(257 + k);
    bits.write_code(code.first, code.second);
    const std::uint32_t extra_value =
        static_cast<std::uint32_t>(length - k_length_base[static_cast<std::size_t>(k)]);
    bits.write(extra_value, static_cast<int>(k_length_extra[static_cast<std::size_t>(k)]));
}

// Writes the distance code and its extra bits for a match distance of 1 .. k_max_distance.
inline void write_distance(bit_writer& bits, std::uint32_t distance) {
    const int d = distance_code(distance);
    bits.write_code(static_cast<std::uint32_t>(d), 5);
    const std::uint32_t extra_value =
        distance - static_cast<std::uint32_t>(k_distance_base[static_cast<std::size_t>(d)]);
    bits.write(extra_value, static_cast<int>(k_distance_extra[static_cast<std::size_t>(d)]));
}

// The hash slot of the 3-byte prefix at data[i]: the top 15 bits of key * 2654435761, where key is
// the three bytes as a 24-bit word. Requires i + 3 <= data.size(). The product is 32-bit unsigned,
// so it wraps modulo 2^32.
inline std::size_t hash3(std::span<const std::uint8_t> data, std::size_t i) {
    const std::uint32_t key = (static_cast<std::uint32_t>(data[i]) << 16u) |
                              (static_cast<std::uint32_t>(data[i + 1]) << 8u) |
                              static_cast<std::uint32_t>(data[i + 2]);
    return static_cast<std::size_t>(key * 2654435761u) >> 17u;
}

} // namespace cad::io::detail

namespace cad::io {

// Compresses data as one raw deflate block (RFC 1951) with the fixed Huffman codes and greedy LZ77
// matching. data: the bytes, any length; an empty input gives the two bytes 0x03 0x00. Returns the
// deflate stream: block header, literals and length/distance pairs, the end-of-block symbol, zero
// bits to the end of the last byte. Not a container: no zlib header, no checksum, and the output can
// be longer than the input. Every byte follows from the input alone, so the same input always gives
// the same stream. Thread safety: pure.
inline std::vector<std::uint8_t> deflate_fixed(std::span<const std::uint8_t> data) {
    using detail::bit_writer;
    std::vector<std::uint8_t> out;
    out.reserve(data.size() + data.size() / 2u + 16u);
    bit_writer bits{&out, 0u, 0};
    bits.write(1u, 1); // BFINAL = 1
    bits.write(1u, 2); // BTYPE = 1, the fixed Huffman codes, least significant bit first

    // head[h]: the most recent position whose 3-byte prefix hashes to h, or k_none.
    constexpr std::uint32_t k_none = 0xFFFFFFFFu;
    std::vector<std::uint32_t> head(detail::k_hash_slots, k_none);
    const std::size_t n = data.size();
    std::size_t i = 0;
    while (i < n) {
        if (i + detail::k_min_match <= n) {
            const std::size_t h = detail::hash3(data, i);
            const std::uint32_t cand = head[h];
            head[h] = static_cast<std::uint32_t>(i);
            if (cand != k_none) {
                const std::size_t from = static_cast<std::size_t>(cand);
                const std::size_t dist = i - from;
                if (dist <= detail::k_max_distance && data[from] == data[i] &&
                    data[from + 1] == data[i + 1] && data[from + 2] == data[i + 2]) {
                    std::size_t len = detail::k_min_match;
                    while (len < detail::k_max_match && i + len < n &&
                           data[from + len] == data[i + len]) {
                        ++len;
                    }
                    detail::write_length(bits, len);
                    detail::write_distance(bits, static_cast<std::uint32_t>(dist));
                    for (std::size_t p = i + 1; p < i + len; ++p) {
                        if (p + detail::k_min_match <= n) {
                            head[detail::hash3(data, p)] = static_cast<std::uint32_t>(p);
                        }
                    }
                    i += len;
                    continue;
                }
            }
        }
        const std::pair<std::uint32_t, int> code = detail::literal_length_code(
            static_cast<int>(data[i]));
        bits.write_code(code.first, code.second);
        i += 1;
    }
    const std::pair<std::uint32_t, int> end_of_block = detail::literal_length_code(256);
    bits.write_code(end_of_block.first, end_of_block.second);
    bits.flush();
    return out;
}

} // namespace cad::io
