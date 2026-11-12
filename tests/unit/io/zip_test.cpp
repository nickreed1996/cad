// zip_test.cpp — acceptance tests for T-093: the stored-entry ZIP writer in cad/io/zip.hpp.
//
// exact_bytes_three_entries compares with bytes built independently (Python struct.pack, checked by
// Python's zipfile module, which read every entry back with a matching CRC). The other cases parse the
// archive with a reader written here from the task's layout and check every field.
#include "cad/io/zip.hpp"
#include "cad_test.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "cad/core/crc32.hpp"

namespace io = cad::io;

namespace {

std::vector<std::uint8_t> bytes(std::string_view s) {
  std::vector<std::uint8_t> v;
  for (char ch : s) {
    v.push_back(static_cast<std::uint8_t>(static_cast<unsigned char>(ch)));
  }
  return v;
}

std::optional<std::vector<std::uint8_t>> zip(const std::vector<io::ZipEntry>& e) {
  return io::zip_store(std::span<const io::ZipEntry>(e.data(), e.size()));
}

std::uint32_t u16(const std::vector<std::uint8_t>& z, std::size_t p) {
  return static_cast<std::uint32_t>(z.at(p)) | (static_cast<std::uint32_t>(z.at(p + 1)) << 8);
}
std::uint32_t u32(const std::vector<std::uint8_t>& z, std::size_t p) {
  return u16(z, p) | (u16(z, p + 2) << 16);
}
bool same_bytes(const std::vector<std::uint8_t>& z, std::size_t p, const std::string& s) {
  if (p + s.size() > z.size()) {
    return false;
  }
  for (std::size_t i = 0; i < s.size(); ++i) {
    if (z[p + i] != static_cast<std::uint8_t>(static_cast<unsigned char>(s[i]))) {
      return false;
    }
  }
  return true;
}
bool same_bytes(const std::vector<std::uint8_t>& z, std::size_t p, const std::vector<std::uint8_t>& d) {
  if (p + d.size() > z.size()) {
    return false;
  }
  for (std::size_t i = 0; i < d.size(); ++i) {
    if (z[p + i] != d[i]) {
      return false;
    }
  }
  return true;
}

// Checks every field of z against the layout in the task, for entries e. Returns the number of
// failed checks (0 = all good), so a caller can CAD_CHECK it once per archive.
int check_layout(const std::vector<io::ZipEntry>& e, const std::vector<std::uint8_t>& z) {
  int bad = 0;
  auto expect = [&bad](bool ok) {
    if (!ok) {
      ++bad;
    }
  };
  std::uint64_t total = 22;
  for (const io::ZipEntry& x : e) {
    total += 30u + x.name.size() + x.data.size() + 46u + x.name.size();
  }
  expect(z.size() == total);
  if (z.size() != total) {
    return bad;
  }
  std::vector<std::size_t> offs;
  std::size_t p = 0;
  for (const io::ZipEntry& x : e) {
    offs.push_back(p);
    const std::uint32_t crc = cad::core::crc32(std::span<const std::uint8_t>(x.data.data(), x.data.size()));
    expect(u32(z, p) == 0x04034B50u);
    expect(u16(z, p + 4) == 20u);
    expect(u16(z, p + 6) == 0u);
    expect(u16(z, p + 8) == 0u);
    expect(u16(z, p + 10) == 0u);
    expect(u16(z, p + 12) == 0x0021u);
    expect(u32(z, p + 14) == crc);
    expect(u32(z, p + 18) == x.data.size());
    expect(u32(z, p + 22) == x.data.size());
    expect(u16(z, p + 26) == x.name.size());
    expect(u16(z, p + 28) == 0u);
    expect(same_bytes(z, p + 30, x.name));
    expect(same_bytes(z, p + 30 + x.name.size(), x.data));
    p += 30 + x.name.size() + x.data.size();
  }
  const std::size_t cd_off = p;
  for (std::size_t i = 0; i < e.size(); ++i) {
    const io::ZipEntry& x = e[i];
    const std::uint32_t crc = cad::core::crc32(std::span<const std::uint8_t>(x.data.data(), x.data.size()));
    expect(u32(z, p) == 0x02014B50u);
    expect(u16(z, p + 4) == 20u);
    expect(u16(z, p + 6) == 20u);
    expect(u16(z, p + 8) == 0u);
    expect(u16(z, p + 10) == 0u);
    expect(u16(z, p + 12) == 0u);
    expect(u16(z, p + 14) == 0x0021u);
    expect(u32(z, p + 16) == crc);
    expect(u32(z, p + 20) == x.data.size());
    expect(u32(z, p + 24) == x.data.size());
    expect(u16(z, p + 28) == x.name.size());
    expect(u16(z, p + 30) == 0u);
    expect(u16(z, p + 32) == 0u);
    expect(u16(z, p + 34) == 0u);
    expect(u16(z, p + 36) == 0u);
    expect(u32(z, p + 38) == 0u);
    expect(u32(z, p + 42) == offs[i]);
    expect(same_bytes(z, p + 46, x.name));
    p += 46 + x.name.size();
  }
  const std::size_t cd_size = p - cd_off;
  expect(u32(z, p) == 0x06054B50u);
  expect(u16(z, p + 4) == 0u);
  expect(u16(z, p + 6) == 0u);
  expect(u16(z, p + 8) == (e.size() & 0xFFFFu));
  expect(u16(z, p + 10) == (e.size() & 0xFFFFu));
  expect(u32(z, p + 12) == cd_size);
  expect(u32(z, p + 16) == cd_off);
  expect(u16(z, p + 20) == 0u);
  expect(p + 22 == z.size());
  return bad;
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

}  // namespace

CAD_TEST(exact_bytes_three_entries) {
  const std::vector<io::ZipEntry> e{
      {"a.txt", bytes("hello\n")},
      {"dir/b.bin", std::vector<std::uint8_t>{0x00, 0xFF, 0x80, 0x7F}},
      {"e", {}},
  };
  const std::vector<std::uint8_t> want{
    0x50, 0x4B, 0x03, 0x04, 0x14, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x21, 0x00, 0x20, 0x30,
    0x3A, 0x36, 0x06, 0x00, 0x00, 0x00, 0x06, 0x00, 0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 0x61, 0x2E,
    0x74, 0x78, 0x74, 0x68, 0x65, 0x6C, 0x6C, 0x6F, 0x0A, 0x50, 0x4B, 0x03, 0x04, 0x14, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x21, 0x00, 0x17, 0x1F, 0xE5, 0x64, 0x04, 0x00, 0x00, 0x00, 0x04,
    0x00, 0x00, 0x00, 0x09, 0x00, 0x00, 0x00, 0x64, 0x69, 0x72, 0x2F, 0x62, 0x2E, 0x62, 0x69, 0x6E,
    0x00, 0xFF, 0x80, 0x7F, 0x50, 0x4B, 0x03, 0x04, 0x14, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x21, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00,
    0x00, 0x00, 0x65, 0x50, 0x4B, 0x01, 0x02, 0x14, 0x00, 0x14, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x21, 0x00, 0x20, 0x30, 0x3A, 0x36, 0x06, 0x00, 0x00, 0x00, 0x06, 0x00, 0x00, 0x00, 0x05,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x61, 0x2E, 0x74, 0x78, 0x74, 0x50, 0x4B, 0x01, 0x02, 0x14, 0x00, 0x14, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x21, 0x00, 0x17, 0x1F, 0xE5, 0x64, 0x04, 0x00, 0x00, 0x00, 0x04, 0x00,
    0x00, 0x00, 0x09, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x29, 0x00, 0x00, 0x00, 0x64, 0x69, 0x72, 0x2F, 0x62, 0x2E, 0x62, 0x69, 0x6E, 0x50, 0x4B, 0x01,
    0x02, 0x14, 0x00, 0x14, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x21, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x54, 0x00, 0x00, 0x00, 0x65, 0x50, 0x4B, 0x05, 0x06,
    0x00, 0x00, 0x00, 0x00, 0x03, 0x00, 0x03, 0x00, 0x99, 0x00, 0x00, 0x00, 0x73, 0x00, 0x00, 0x00,
    0x00, 0x00,
  };
  const std::optional<std::vector<std::uint8_t>> z = zip(e);
  CAD_REQUIRE(z.has_value());
  CAD_CHECK(z->size() == 290);
  CAD_CHECK(*z == want);
  CAD_CHECK(check_layout(e, *z) == 0);
}

CAD_TEST(empty_archive) {
  const std::optional<std::vector<std::uint8_t>> z = zip({});
  CAD_REQUIRE(z.has_value());
  std::vector<std::uint8_t> want(22, 0);
  want[0] = 0x50;
  want[1] = 0x4B;
  want[2] = 0x05;
  want[3] = 0x06;
  CAD_CHECK(*z == want);
}

CAD_TEST(random_archives) {
  SplitMix g{0x21F00DULL};
  for (int trial = 0; trial < 60; ++trial) {
    const std::size_t n = static_cast<std::size_t>(g.next() % 12u);
    std::vector<io::ZipEntry> e;
    for (std::size_t i = 0; i < n; ++i) {
      io::ZipEntry x;
      // Distinct names: the index makes each unique; random tail and length.
      x.name = "p" + std::to_string(i) + "/";
      const std::size_t tail = static_cast<std::size_t>(g.next() % 20u);
      for (std::size_t k = 0; k < tail; ++k) {
        x.name.push_back(static_cast<char>('a' + static_cast<int>(g.next() % 26u)));
      }
      const std::size_t len = (g.next() % 4u == 0u) ? 0u : static_cast<std::size_t>(g.next() % 5000u);
      for (std::size_t k = 0; k < len; ++k) {
        x.data.push_back(static_cast<std::uint8_t>(g.next() & 0xFFu));
      }
      e.push_back(x);
    }
    const std::optional<std::vector<std::uint8_t>> z = zip(e);
    CAD_REQUIRE(z.has_value());
    CAD_CHECK(check_layout(e, *z) == 0);
    // Deterministic: the same entries give the same bytes.
    CAD_CHECK(zip(e) == z);
  }
}

CAD_TEST(name_and_count_limits) {
  // A 65535-byte name is allowed; 65536 is not.
  std::vector<io::ZipEntry> e{{std::string(65535, 'n'), bytes("x")}};
  std::optional<std::vector<std::uint8_t>> z = zip(e);
  CAD_REQUIRE(z.has_value());
  CAD_CHECK(check_layout(e, *z) == 0);
  e[0].name.push_back('n');
  CAD_CHECK(!zip(e).has_value());
  // An empty name is refused, wherever it is.
  e = {{"a", bytes("1")}, {"", bytes("2")}, {"c", {}}};
  CAD_CHECK(!zip(e).has_value());
  // 65535 entries are allowed (n = 0xFFFF in the end record); 65536 are not.
  std::vector<io::ZipEntry> many;
  many.reserve(65536);
  for (int i = 0; i < 65535; ++i) {
    many.push_back(io::ZipEntry{std::to_string(i), {}});
  }
  z = zip(many);
  CAD_REQUIRE(z.has_value());
  CAD_CHECK(check_layout(many, *z) == 0);
  many.push_back(io::ZipEntry{"65535", {}});
  CAD_CHECK(!zip(many).has_value());
}

CAD_TEST(duplicate_names) {
  // Adjacent, far apart, and differing only after a shared prefix.
  std::vector<io::ZipEntry> e{{"a", {}}, {"a", bytes("x")}};
  CAD_CHECK(!zip(e).has_value());
  e = {{"x/1", {}}, {"y", {}}, {"z", {}}, {"w", {}}, {"x/1", {}}};
  CAD_CHECK(!zip(e).has_value());
  e = {{"x/1", {}}, {"y", {}}, {"z", {}}, {"w", {}}, {"x/12", {}}, {"x/", {}}};
  const std::optional<std::vector<std::uint8_t>> z = zip(e);
  CAD_REQUIRE(z.has_value());
  CAD_CHECK(check_layout(e, *z) == 0);
  // Names with the same bytes but a different length are different (embedded zero byte).
  e = {{std::string("a\0", 2), {}}, {"a", {}}};
  CAD_CHECK(zip(e).has_value());
}
