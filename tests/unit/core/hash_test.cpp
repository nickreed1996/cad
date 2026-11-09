// hash_test.cpp — acceptance tests for T-020: the deterministic FNV-1a 64 hash in cad/core/hash.hpp.
//
// The values are fixed forever (stored cache keys depend on them), so most checks compare against
// exact constants: published FNV-1a 64 test vectors for fnv1a64, and the byte sequences the task
// defines for each Hasher::add_* (computed here by a byte-at-a-time model, independent of the code
// under test).
#include "cad/core/hash.hpp"
#include "cad_test.hpp"

#include <cstdint>
#include <limits>
#include <string>
#include <string_view>

namespace c = cad::core;

namespace {

static_assert(c::kFnvOffsetBasis == 0xcbf29ce484222325ULL);
static_assert(c::kFnvPrime == 0x100000001b3ULL);
// Published FNV-1a 64 vectors.
static_assert(c::fnv1a64("") == 0xcbf29ce484222325ULL);
static_assert(c::fnv1a64("a") == 0xaf63dc4c8601ec8cULL);
static_assert(c::fnv1a64("foobar") == 0x85944171f73967e8ULL);
static_assert(noexcept(c::fnv1a64("x")));

constexpr std::uint64_t hasher_of_bytes(std::string_view s) {
  c::Hasher h;
  h.add_bytes(s);
  return h.value();
}
static_assert(hasher_of_bytes("foobar") == 0x85944171f73967e8ULL);  // usable in constant expressions

// Independent model: FNV-1a over an explicit list of byte values.
struct Model {
  std::uint64_t h = 0xcbf29ce484222325ULL;
  void byte(unsigned v) {
    h ^= static_cast<std::uint64_t>(v & 0xffu);
    h *= 0x100000001b3ULL;
  }
  void le64(std::uint64_t v) {
    for (int i = 0; i < 8; ++i) {
      byte(static_cast<unsigned>((v >> (8 * i)) & 0xffu));
    }
  }
};

}  // namespace

CAD_TEST(published_vectors) {
  CAD_CHECK(c::fnv1a64("") == 0xcbf29ce484222325ULL);
  CAD_CHECK(c::fnv1a64("a") == 0xaf63dc4c8601ec8cULL);
  CAD_CHECK(c::fnv1a64("b") == 0xaf63df4c8601f1a5ULL);
  CAD_CHECK(c::fnv1a64("foo") == 0xdcb27518fed9d577ULL);
  CAD_CHECK(c::fnv1a64("foobar") == 0x85944171f73967e8ULL);
}

CAD_TEST(bytes_above_127_are_fed_as_unsigned) {
  // "\xff" must XOR 0xff, not a sign-extended 0xffffffffffffffff.
  Model m;
  m.byte(0xff);
  CAD_CHECK(c::fnv1a64("\xff") == m.h);
  Model m2;
  for (unsigned v : {0xc3u, 0xa9u, 0x80u, 0x00u, 0x7fu}) {
    m2.byte(v);
  }
  CAD_CHECK(c::fnv1a64(std::string_view("\xc3\xa9\x80\x00\x7f", 5)) == m2.h);
  c::Hasher h;  // the incremental form feeds bytes the same way
  h.add_bytes(std::string_view("\xc3\xa9\x80\x00\x7f", 5));
  CAD_CHECK(h.value() == m2.h);
  c::Hasher s;
  s.add_string("\xff");
  Model ms;
  ms.le64(1);
  ms.byte(0xff);
  CAD_CHECK(s.value() == ms.h);
}

CAD_TEST(embedded_zero_bytes_count) {
  CAD_CHECK(c::fnv1a64(std::string_view("a\0b", 3)) != c::fnv1a64("ab"));
  Model m;
  m.byte('a');
  m.byte(0);
  m.byte('b');
  CAD_CHECK(c::fnv1a64(std::string_view("a\0b", 3)) == m.h);
}

CAD_TEST(fresh_hasher_and_add_bytes) {
  c::Hasher h;
  CAD_CHECK(h.value() == c::kFnvOffsetBasis);
  h.add_bytes("foo");
  CAD_CHECK(h.value() == c::fnv1a64("foo"));
  CAD_CHECK(h.value() == c::fnv1a64("foo"));  // value() changes nothing
  h.add_bytes("bar");
  CAD_CHECK(h.value() == c::fnv1a64("foobar"));  // split feeding equals one feed
  h.add_bytes("");
  CAD_CHECK(h.value() == c::fnv1a64("foobar"));  // empty bytes feed nothing
}

CAD_TEST(add_u64_is_little_endian_bytes) {
  for (std::uint64_t v : {std::uint64_t{0}, std::uint64_t{1}, std::uint64_t{0x0102030405060708ULL},
                          std::uint64_t{0xff}, std::numeric_limits<std::uint64_t>::max()}) {
    c::Hasher h;
    h.add_u64(v);
    Model m;
    m.le64(v);
    CAD_CHECK(h.value() == m.h);
  }
  // Byte order made visible: 0x0102...08 feeds 08 07 06 05 04 03 02 01.
  c::Hasher h;
  h.add_u64(0x0102030405060708ULL);
  CAD_CHECK(h.value() == c::fnv1a64("\x08\x07\x06\x05\x04\x03\x02\x01"));
}

CAD_TEST(add_i64_is_twos_complement) {
  c::Hasher a;
  a.add_i64(-1);
  c::Hasher b;
  b.add_u64(0xffffffffffffffffULL);
  CAD_CHECK(a.value() == b.value());
  c::Hasher m;
  m.add_i64(std::numeric_limits<std::int64_t>::min());
  Model mm;
  mm.le64(0x8000000000000000ULL);
  CAD_CHECK(m.value() == mm.h);
  c::Hasher p;
  p.add_i64(258);
  Model pm;
  pm.le64(258);
  CAD_CHECK(p.value() == pm.h);
}

CAD_TEST(add_double_uses_exact_bits) {
  c::Hasher one;
  one.add_double(1.0);
  Model m1;
  m1.le64(0x3ff0000000000000ULL);
  CAD_CHECK(one.value() == m1.h);

  c::Hasher pz;
  pz.add_double(0.0);
  c::Hasher nz;
  nz.add_double(-0.0);
  CAD_CHECK(pz.value() != nz.value());
  Model mz;
  mz.le64(0x8000000000000000ULL);
  CAD_CHECK(nz.value() == mz.h);

  c::Hasher tenth;
  tenth.add_double(0.1);
  Model mt;
  mt.le64(0x3fb999999999999aULL);
  CAD_CHECK(tenth.value() == mt.h);
}

CAD_TEST(add_string_prefixes_the_length) {
  c::Hasher a;
  a.add_string("ab");
  a.add_string("c");
  c::Hasher b;
  b.add_string("a");
  b.add_string("bc");
  CAD_CHECK(a.value() != b.value());

  c::Hasher s;
  s.add_string("foo");
  Model m;
  m.le64(3);
  m.byte('f');
  m.byte('o');
  m.byte('o');
  CAD_CHECK(s.value() == m.h);

  c::Hasher e;
  e.add_string("");
  Model me;
  me.le64(0);
  CAD_CHECK(e.value() == me.h);
}

CAD_TEST(mixed_sequence_is_fixed) {
  // A typical cache key: operation name, a count, a parameter. The value is pinned so any change to
  // the byte rules shows up here.
  c::Hasher h;
  h.add_string("pocket");
  h.add_i64(4);
  h.add_double(8.0);
  Model m;
  m.le64(6);
  for (char ch : std::string("pocket")) {
    m.byte(static_cast<unsigned char>(ch));
  }
  m.le64(4);
  m.le64(0x4020000000000000ULL);
  CAD_CHECK(h.value() == m.h);
  // Order matters.
  c::Hasher r;
  r.add_double(8.0);
  r.add_i64(4);
  r.add_string("pocket");
  CAD_CHECK(r.value() != h.value());
}
