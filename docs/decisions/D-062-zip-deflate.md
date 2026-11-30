# D-062: ZIP entries deflated with `deflate_fixed`, 3MF compressed

Date: 2026-11-30. Decided by the supervisor. Follows D-061.

## Context
3MF is a ZIP package; zip.hpp stores its entries uncompressed because the library had no compression
(T-093). A 3MF model is XML, which deflate shrinks four times or more; D-061 gave the library an encoder.

## Decision
1. A second writer, `zip_deflate(entries)`, next to `zip_store` in io/zip.hpp: the same layout, the
   same fixed time and date, the same refusals (entry count, empty or long name, duplicate name, total
   over 0xFFFFFFFF bytes, the total counted with each entry's written size).
2. Per entry: d = deflate_fixed(data). When d is shorter than data, the entry is written with method 8
   and d as its bytes (compressed size = d's size); otherwise method 0 with the data itself. The CRC-32
   and the uncompressed size are always the data's. The version needed stays 2.0, which covers deflate.
3. 3MF uses zip_deflate (a later task). zip_store stays for callers that want stored entries.

## Alternatives
- Deflate every entry: a tiny or noisy entry grows; zip tools store such entries too.
- Replace zip_store: it is tested, small and still useful; two writers sharing helpers cost little.

## Consequences
- 3MF bytes change once it switches; the tests that pin them change with that task.

## Tasks
zip_deflate (T-420); threemf using it (T-421).
