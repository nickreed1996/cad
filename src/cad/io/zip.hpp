// zip.hpp — the ZIP writers of this library: zip_store writes every entry stored (uncompressed),
// zip_deflate writes each entry deflated when that is shorter (D-062). This is the container of a
// 3MF file (SPEC §11.1).
//
// What it is for. A 3MF file is a ZIP package holding a few XML parts, so writing one needs a ZIP
// archive. zip_store and zip_deflate return the archive's bytes for a list of entries and touch no
// file system: the caller picks the destination, and a test can compare the result byte for byte.
//
// The layout, in three parts and in this order: for each entry in the order given a local file
// header, the bytes of its name, its data; then the central directory, one header plus the bytes of
// the name per entry, in the same order; then the 22-byte end of central directory record. Every
// integer is little-endian. Both writers use this layout; where zip_store writes an entry's data,
// zip_deflate writes the bytes it decided to write for that entry.
//
// Why ZIP has both local headers and a central directory. A reader that wants the archive's contents
// does not scan the file from the start: it reads the end of central directory record at the tail,
// which points at the central directory, and each central directory header carries the byte offset of
// its entry's local file header. The directory is therefore the index a reader seeks into, and the
// local header is the per-entry record it reads once it gets there. Both parts are required by the
// format, and both are written here.
//
// Why zip_store stores and does not deflate. 3MF readers accept stored entries, and stored bytes
// stay fixed: what the caller passes is what the archive holds, so the same entries always give the
// same archive (D-004). zip_deflate is the writer that compresses, and it keeps that property too.
//
// Why zip_deflate deflates, and why it may store an entry. D-062: a 3MF file is XML in a ZIP, and
// deflate shrinks that four times or more. Each entry is compressed on its own with deflate_fixed;
// if the compressed bytes are strictly fewer than the data bytes, the entry is written with method 8
// and those bytes, otherwise with method 0 and the data itself, exactly as zip_store writes it. The
// per-entry choice exists because a tiny or noisy entry would grow: zip tools store such entries too.
// The rule is fixed, so the same entries always give the same archive (D-004): deflate_fixed depends
// on the input bytes and nothing else, and an entry whose compressed size is not strictly below its
// data size is stored (an empty entry is stored, because deflate_fixed gives it 2 bytes). The CRC-32
// and the uncompressed size in both headers are always those of the data, because that is what a
// reader checks after inflating.
//
// Why the modification time and date are fixed. A ZIP entry records when its file was last modified.
// Taking that from the clock would make the bytes of an archive depend on when it was written, which
// breaks the reproducible-files rule (D-004): the same entries must give bit-identical bytes. Every
// entry is written with time 0 (00:00:00) and date 0x0021 (1980-01-01, the earliest date the DOS date
// field can hold).
//
// Why version 2.0. Version 2.0 is the version whose feature set covers exactly what is written here:
// a stored or deflated entry, a DOS time and date, no data descriptor and no ZIP64 extension, so no
// higher version is needed, and 20 is what the format records for that feature set. Deflate needs no
// version above 2.0, so zip_deflate writes the same version fields as zip_store.
//
// Why no ZIP64, and the limits. All sizes and offsets are written as 32-bit fields, so both writers
// refuse an input that would not fit rather than writing a wrong archive: at most 65535 entries
// (the 16-bit counts), no empty name and no name over 65535 bytes (the 16-bit name length), and a
// total of at most 0xFFFFFFFF bytes. Each individual size and offset is then at most the total, so
// every 32-bit field holds its value exactly. zip_deflate counts its total with the bytes it writes
// for each entry, not with the bytes of its data.
//
// The errors, all found before a byte is written, so a rejected call returns std::nullopt and no
// partial archive: too many entries, an empty or over-long name, two entries with the same name, an
// archive over 0xFFFFFFFF bytes. Duplicate names are refused because the format identifies entries by
// name and a reader would pick one of the two, silently hiding the other. zip_deflate reaches the size
// refusal only after compressing every entry, because its total depends on the compressed sizes; no
// byte of the archive is written before that.
//
// Why the namespace cad::io::zip_detail. cad/io/stl.hpp already declares push_u32_le in
// cad::io::detail, and two declarations of that name in one translation unit that includes both
// headers would clash. The byte helpers of this header live in their own namespace instead, so a
// translation unit may include both.
//
// Cost: O(total bytes of the archive) plus O(n log n) name comparisons for the duplicate check. The
// result is allocated once, at the exact size; the only other allocation is the work vector of the
// sort. zip_deflate adds one deflate_fixed call per entry and holds the compressed bytes of the
// entries it deflates until the archive is written.
//
// Thread safety: zip_store and zip_deflate read their input only and keep no state, so concurrent
// calls on shared const entries are safe.
//
// Only <algorithm>, <cstddef>, <cstdint>, <optional>, <span>, <string>, <vector>,
// cad/core/crc32.hpp and cad/io/deflate.hpp.
#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "cad/core/crc32.hpp"
#include "cad/io/deflate.hpp"

namespace cad::io {

namespace zip_detail {

// Appends v to out as 2 bytes, least significant first. Shifts only, so the bytes do not depend on
// the host's byte order (D-004).
inline void push_u16_le(std::vector<std::uint8_t>& out, std::uint16_t v) {
  out.push_back(static_cast<std::uint8_t>(v & 0xFFu));
  out.push_back(static_cast<std::uint8_t>(v >> 8));
}

// Appends v to out as 4 bytes, least significant first. Shifts only, so the bytes do not depend on
// the host's byte order (D-004).
inline void push_u32_le(std::vector<std::uint8_t>& out, std::uint32_t v) {
  out.push_back(static_cast<std::uint8_t>(v & 0xFFu));
  out.push_back(static_cast<std::uint8_t>((v >> 8) & 0xFFu));
  out.push_back(static_cast<std::uint8_t>((v >> 16) & 0xFFu));
  out.push_back(static_cast<std::uint8_t>(v >> 24));
}

// Appends the bytes of s to out, in order.
inline void push_bytes(std::vector<std::uint8_t>& out, std::string_view s) {
  for (const char c : s) {
    out.push_back(static_cast<std::uint8_t>(static_cast<unsigned char>(c)));
  }
}

// Appends the bytes of d to out, in order.
inline void push_bytes(std::vector<std::uint8_t>& out, std::span<const std::uint8_t> d) {
  for (const std::uint8_t v : d) {
    out.push_back(v);
  }
}

}  // namespace zip_detail

// One file in the archive.
struct ZipEntry {
  std::string name;                // its path in the archive, '/'-separated, e.g. "3D/3dmodel.model"
  std::vector<std::uint8_t> data;  // its bytes; the headers' CRC-32 and uncompressed size are these
};

// Writes a ZIP archive whose entries are stored uncompressed, in the order given.
// In: entries, the files of the archive, read only. Names are compared byte for byte.
// Out: the bytes of the archive — every local file header with its name and data, then the central
//   directory with its names, then the end of central directory record — all integers little-endian,
//   every entry stamped with time 0 and date 0x0021 so the same entries always give the same bytes.
//   An empty list gives just the 22-byte end record.
//   Returns std::nullopt, having written nothing, when there are more than 65535 entries, when some
//   name is empty or longer than 65535 bytes, when two names are equal, or when the total
//   (sum over entries of 30 + name size + data size, plus sum over entries of 46 + name size, plus
//   22) exceeds 0xFFFFFFFF.
// Cost: O(total bytes) plus O(n log n) name comparisons; the result is allocated at its exact size.
// Thread safety: reads entries only.
inline std::optional<std::vector<std::uint8_t>> zip_store(std::span<const ZipEntry> entries) {
  if (entries.size() > 65535u) {
    return std::nullopt;
  }
  std::uint64_t total = 22;
  for (const ZipEntry& e : entries) {
    if (e.name.empty() || e.name.size() > 65535u) {
      return std::nullopt;
    }
    total += 30u + e.name.size() + e.data.size() + 46u + e.name.size();
  }
  if (total > 0xFFFFFFFFull) {
    return std::nullopt;
  }
  // Duplicate names: sort pointers to them and compare neighbours, so 65535 names cost a sort rather
  // than a quadratic scan. Pointers stay valid — entries is const and is not touched here.
  std::vector<const std::string*> names;
  names.reserve(entries.size());
  for (const ZipEntry& e : entries) {
    names.push_back(&e.name);
  }
  std::sort(names.begin(), names.end(),
            [](const std::string* a, const std::string* b) { return *a < *b; });
  for (std::size_t i = 1; i < names.size(); ++i) {
    if (*names[i - 1] == *names[i]) {
      return std::nullopt;
    }
  }

  std::vector<std::uint8_t> out;
  out.reserve(static_cast<std::size_t>(total));
  for (const ZipEntry& e : entries) {
    const std::span<const std::uint8_t> data(e.data.data(), e.data.size());
    const std::uint32_t crc = cad::core::crc32(data);
    zip_detail::push_u32_le(out, 0x04034B50u);  // local file header signature
    zip_detail::push_u16_le(out, 20u);          // version needed to extract (2.0)
    zip_detail::push_u16_le(out, 0u);           // general purpose flags
    zip_detail::push_u16_le(out, 0u);           // method: stored
    zip_detail::push_u16_le(out, 0u);           // modification time
    zip_detail::push_u16_le(out, 0x0021u);      // modification date: 1980-01-01
    zip_detail::push_u32_le(out, crc);
    zip_detail::push_u32_le(out, static_cast<std::uint32_t>(data.size()));  // compressed size
    zip_detail::push_u32_le(out, static_cast<std::uint32_t>(data.size()));  // uncompressed size
    zip_detail::push_u16_le(out, static_cast<std::uint16_t>(e.name.size()));
    zip_detail::push_u16_le(out, 0u);  // extra field length
    zip_detail::push_bytes(out, e.name);
    zip_detail::push_bytes(out, data);
  }
  const std::uint32_t cd_offset = static_cast<std::uint32_t>(out.size());
  std::uint32_t local_off = 0u;  // byte offset of this entry's local file header
  for (const ZipEntry& e : entries) {
    const std::span<const std::uint8_t> data(e.data.data(), e.data.size());
    const std::uint32_t crc = cad::core::crc32(data);
    zip_detail::push_u32_le(out, 0x02014B50u);  // central directory header signature
    zip_detail::push_u16_le(out, 20u);          // version made by (2.0, MS-DOS attributes)
    zip_detail::push_u16_le(out, 20u);          // version needed to extract
    zip_detail::push_u16_le(out, 0u);           // flags
    zip_detail::push_u16_le(out, 0u);           // method
    zip_detail::push_u16_le(out, 0u);           // time
    zip_detail::push_u16_le(out, 0x0021u);      // date
    zip_detail::push_u32_le(out, crc);
    zip_detail::push_u32_le(out, static_cast<std::uint32_t>(data.size()));  // compressed size
    zip_detail::push_u32_le(out, static_cast<std::uint32_t>(data.size()));  // uncompressed size
    zip_detail::push_u16_le(out, static_cast<std::uint16_t>(e.name.size()));
    zip_detail::push_u16_le(out, 0u);  // extra field length
    zip_detail::push_u16_le(out, 0u);  // file comment length
    zip_detail::push_u16_le(out, 0u);  // disk number start
    zip_detail::push_u16_le(out, 0u);  // internal attributes
    zip_detail::push_u32_le(out, 0u);  // external attributes
    zip_detail::push_u32_le(out, local_off);
    zip_detail::push_bytes(out, e.name);
    local_off += static_cast<std::uint32_t>(30u + e.name.size() + e.data.size());
  }
  const std::uint32_t cd_size = static_cast<std::uint32_t>(out.size() - cd_offset);
  zip_detail::push_u32_le(out, 0x06054B50u);  // end of central directory signature
  zip_detail::push_u16_le(out, 0u);           // number of this disk
  zip_detail::push_u16_le(out, 0u);  // disk where the central directory starts
  zip_detail::push_u16_le(out, static_cast<std::uint16_t>(entries.size()));
  zip_detail::push_u16_le(out, static_cast<std::uint16_t>(entries.size()));
  zip_detail::push_u32_le(out, cd_size);
  zip_detail::push_u32_le(out, cd_offset);
  zip_detail::push_u16_le(out, 0u);  // comment length
  return out;
}

// Writes a ZIP archive whose entries are deflated when that is shorter, in the order given.
// In: entries, the files of the archive, read only. Names are compared byte for byte.
// Out: the bytes of the archive, laid out exactly as zip_store lays them out. Each entry is
//   compressed with deflate_fixed; if that gives fewer bytes than the data, the entry is written with
//   method 8 and those bytes, otherwise it is written as zip_store writes it: method 0 and the data
//   itself (an empty entry is stored, because deflate_fixed gives it 2 bytes). In both the local file
//   header and the central directory header the method field is the entry's method and the compressed
//   size field the size of the written bytes; the CRC-32 and the uncompressed size are always those
//   of the data, which is what a reader checks after inflating. Every entry is stamped with time 0
//   and date 0x0021, so the same entries always give the same bytes. An empty list gives just the
//   22-byte end record.
//   Returns std::nullopt, having written nothing, when there are more than 65535 entries, when some
//   name is empty or longer than 65535 bytes, when two names are equal, or when the total
//   (22, plus sum over entries of 30 + name size + written size + 46 + name size) exceeds
//   0xFFFFFFFF.
// Cost: zip_store's plus one deflate_fixed call per entry. The written bytes of the deflated entries
//   are held until the archive is written, because the total — and with it the size refusal and every
//   offset — is only known once every entry has been deflated.
// Thread safety: reads entries only.
inline std::optional<std::vector<std::uint8_t>> zip_deflate(std::span<const ZipEntry> entries) {
  if (entries.size() > 65535u) {
    return std::nullopt;
  }
  std::uint64_t total = 22;
  for (const ZipEntry& e : entries) {
    if (e.name.empty() || e.name.size() > 65535u) {
      return std::nullopt;
    }
    total += 30u + e.name.size() + 46u + e.name.size();
  }
  // Duplicate names: sort pointers to them and compare neighbours, as zip_store does.
  std::vector<const std::string*> names;
  names.reserve(entries.size());
  for (const ZipEntry& e : entries) {
    names.push_back(&e.name);
  }
  std::sort(names.begin(), names.end(),
            [](const std::string* a, const std::string* b) { return *a < *b; });
  for (std::size_t i = 1; i < names.size(); ++i) {
    if (*names[i - 1] == *names[i]) {
      return std::nullopt;
    }
  }

  // Each entry is deflated before the archive is laid out: its written size is only known then, and
  // the written sizes are what the size refusal, the offsets and the directory's size and offset
  // depend on. packed[i] holds the bytes to write when the entry is deflated and stays empty when the
  // entry is stored; swap moves them without a copy, and deflated's own buffer is then empty.
  std::vector<std::vector<std::uint8_t>> packed(entries.size());
  std::vector<std::uint16_t> methods(entries.size(), 0u);
  for (std::size_t i = 0; i < entries.size(); ++i) {
    const ZipEntry& e = entries[i];
    const std::span<const std::uint8_t> data(e.data.data(), e.data.size());
    std::vector<std::uint8_t> deflated = deflate_fixed(data);
    if (deflated.size() < data.size()) {
      methods[i] = 8u;
      packed[i].swap(deflated);
    }
    const std::size_t written = (methods[i] == 8u) ? packed[i].size() : e.data.size();
    total += written;
  }
  if (total > 0xFFFFFFFFull) {
    return std::nullopt;
  }

  std::vector<std::uint8_t> out;
  out.reserve(static_cast<std::size_t>(total));
  for (std::size_t i = 0; i < entries.size(); ++i) {
    const ZipEntry& e = entries[i];
    const std::span<const std::uint8_t> data(e.data.data(), e.data.size());
    const std::vector<std::uint8_t>& bytes = (methods[i] == 8u) ? packed[i] : e.data;
    const std::uint32_t crc = cad::core::crc32(data);
    zip_detail::push_u32_le(out, 0x04034B50u);  // local file header signature
    zip_detail::push_u16_le(out, 20u);          // version needed to extract (2.0)
    zip_detail::push_u16_le(out, 0u);           // general purpose flags
    zip_detail::push_u16_le(out, methods[i]);   // method: 8 deflated, 0 stored
    zip_detail::push_u16_le(out, 0u);           // modification time
    zip_detail::push_u16_le(out, 0x0021u);      // modification date: 1980-01-01
    zip_detail::push_u32_le(out, crc);
    zip_detail::push_u32_le(out, static_cast<std::uint32_t>(bytes.size()));  // compressed size
    zip_detail::push_u32_le(out, static_cast<std::uint32_t>(data.size()));   // uncompressed size
    zip_detail::push_u16_le(out, static_cast<std::uint16_t>(e.name.size()));
    zip_detail::push_u16_le(out, 0u);  // extra field length
    zip_detail::push_bytes(out, e.name);
    zip_detail::push_bytes(out, std::span<const std::uint8_t>(bytes));
  }
  const std::uint32_t cd_offset = static_cast<std::uint32_t>(out.size());
  std::uint32_t local_off = 0u;  // byte offset of this entry's local file header
  for (std::size_t i = 0; i < entries.size(); ++i) {
    const ZipEntry& e = entries[i];
    const std::span<const std::uint8_t> data(e.data.data(), e.data.size());
    const std::vector<std::uint8_t>& bytes = (methods[i] == 8u) ? packed[i] : e.data;
    const std::uint32_t crc = cad::core::crc32(data);
    zip_detail::push_u32_le(out, 0x02014B50u);  // central directory header signature
    zip_detail::push_u16_le(out, 20u);          // version made by (2.0, MS-DOS attributes)
    zip_detail::push_u16_le(out, 20u);          // version needed to extract
    zip_detail::push_u16_le(out, 0u);           // flags
    zip_detail::push_u16_le(out, methods[i]);   // method: 8 deflated, 0 stored
    zip_detail::push_u16_le(out, 0u);           // time
    zip_detail::push_u16_le(out, 0x0021u);      // date
    zip_detail::push_u32_le(out, crc);
    zip_detail::push_u32_le(out, static_cast<std::uint32_t>(bytes.size()));  // compressed size
    zip_detail::push_u32_le(out, static_cast<std::uint32_t>(data.size()));   // uncompressed size
    zip_detail::push_u16_le(out, static_cast<std::uint16_t>(e.name.size()));
    zip_detail::push_u16_le(out, 0u);  // extra field length
    zip_detail::push_u16_le(out, 0u);  // file comment length
    zip_detail::push_u16_le(out, 0u);  // disk number start
    zip_detail::push_u16_le(out, 0u);  // internal attributes
    zip_detail::push_u32_le(out, 0u);  // external attributes
    zip_detail::push_u32_le(out, local_off);
    zip_detail::push_bytes(out, e.name);
    local_off += static_cast<std::uint32_t>(30u + e.name.size() + bytes.size());
  }
  const std::uint32_t cd_size = static_cast<std::uint32_t>(out.size() - cd_offset);
  zip_detail::push_u32_le(out, 0x06054B50u);  // end of central directory signature
  zip_detail::push_u16_le(out, 0u);           // number of this disk
  zip_detail::push_u16_le(out, 0u);  // disk where the central directory starts
  zip_detail::push_u16_le(out, static_cast<std::uint16_t>(entries.size()));
  zip_detail::push_u16_le(out, static_cast<std::uint16_t>(entries.size()));
  zip_detail::push_u32_le(out, cd_size);
  zip_detail::push_u32_le(out, cd_offset);
  zip_detail::push_u16_le(out, 0u);  // comment length
  return out;
}

}  // namespace cad::io
