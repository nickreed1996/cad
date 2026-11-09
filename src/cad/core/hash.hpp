// hash.hpp — the project's deterministic 64-bit hash: FNV-1a and an incremental Hasher.
//
// What it is for: cache keys for an operation's inputs and fingerprints of entities, so a stored
// result or a semantic diff can be matched to the data it came from.
//
// It must not change. Every key already stored was computed from these byte sequences; changing any
// of the rules below invalidates every stored key.
//
// std::hash is not used: it makes no promise that the same data hashes to the same value across
// runs, compilers or builds, and the values here have to outlive the build that wrote them (D-004).
//
// FNV-1a (Fowler, Noll, Vo) is not cryptographic and is not resistant to deliberately crafted
// collisions. It is for cache keys and fingerprints, not security.
//
// Fixed rules, so the value depends only on the calls and their arguments, never the machine:
// multi-byte values are fed least significant byte first, and a string is fed as its 8-byte length
// followed by its bytes, which keeps ("ab", "c") and ("a", "bc") apart.
#pragma once

#include <bit>
#include <cstdint>
#include <string_view>

namespace cad::core {

// FNV-1a 64-bit parameters (Fowler, Noll, Vo).
inline constexpr std::uint64_t kFnvOffsetBasis = 0xcbf29ce484222325ULL;
inline constexpr std::uint64_t kFnvPrime = 0x00000100000001b3ULL;

// FNV-1a 64 of the bytes of s: h = kFnvOffsetBasis; for each byte b: h ^= b; h *= kFnvPrime, with the
// multiplication modulo 2^64 (plain std::uint64_t arithmetic). Each char is converted through
// unsigned char, so a byte above 127 feeds its value 0..255 and never a sign-extended value.
// Returns kFnvOffsetBasis for an empty view; embedded zero bytes are fed like any other byte.
constexpr std::uint64_t fnv1a64(std::string_view s) noexcept {
  std::uint64_t h = kFnvOffsetBasis;
  for (char c : s) {
    h ^= static_cast<std::uint64_t>(static_cast<unsigned char>(c));
    h *= kFnvPrime;
  }
  return h;
}

// Incremental FNV-1a 64 over a sequence of typed values. Each add_* feeds a fixed byte sequence into
// the same FNV-1a state, so the value is fixed by the sequence of calls and their arguments.
// A fresh Hasher's value() is kFnvOffsetBasis, and feeding a string's bytes with add_bytes gives the
// same value as fnv1a64 of that string. Thread safety: a Hasher is a value; no sharing is intended.
class Hasher {
 public:
  // Feeds the bytes of s, exactly as fnv1a64 does (no length). An empty view feeds nothing.
  constexpr void add_bytes(std::string_view s) noexcept {
    for (char c : s) {
      state_ ^= static_cast<std::uint64_t>(static_cast<unsigned char>(c));
      state_ *= kFnvPrime;
    }
  }

  // Feeds the 8 bytes of v, least significant byte first, so the result is the same on big- and
  // little-endian machines.
  constexpr void add_u64(std::uint64_t v) noexcept {
    for (int i = 0; i < 8; ++i) {
      state_ ^= static_cast<std::uint64_t>((v >> (8 * i)) & 0xffu);
      state_ *= kFnvPrime;
    }
  }

  // Feeds v two's complement as add_u64(static_cast<std::uint64_t>(v)), so -1 feeds eight 0xff bytes.
  constexpr void add_i64(std::int64_t v) noexcept {
    add_u64(static_cast<std::uint64_t>(v));
  }

  // Feeds the exact bits of v as add_u64(std::bit_cast<std::uint64_t>(v)), so 0.0 and -0.0 differ and
  // NaNs with different payloads differ.
  constexpr void add_double(double v) noexcept { add_u64(std::bit_cast<std::uint64_t>(v)); }

  // Feeds add_u64(s.size()) then add_bytes(s). The length prefix keeps ("ab", "c") and ("a", "bc")
  // apart.
  constexpr void add_string(std::string_view s) noexcept {
    add_u64(static_cast<std::uint64_t>(s.size()));
    add_bytes(s);
  }

  // The current hash. Calling it changes nothing; more values can be added afterwards.
  constexpr std::uint64_t value() const noexcept { return state_; }

 private:
  std::uint64_t state_ = kFnvOffsetBasis;
};

}  // namespace cad::core
