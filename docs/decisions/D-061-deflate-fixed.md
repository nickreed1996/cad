# D-061: a deflate encoder with the fixed Huffman codes and greedy matching

Date: 2026-11-30. Decided by the supervisor. Follows D-058 point 5, which left compression for later.

## Context
`cad render` writes PNG with stored deflate blocks: an 800 x 800 render is 1.9 MB however plain the
picture. Renders are mostly white background and a few flat greys, which deflate shrinks by 50 times
or more. Review platforms and CI keep these files, so the size matters; the encoder must stay ours
(D-001) and reproducible to the byte (D-004).

## Decision
1. `deflate_fixed(data)` in io/deflate.hpp returns a raw deflate stream (RFC 1951, no zlib header):
   one final block (BFINAL 1, BTYPE 01) with the fixed Huffman codes, then the end-of-block code, then
   zero bits to the end of the byte.
2. Matching is greedy LZ77 with a one-entry hash table, every detail fixed so the bytes are the same
   everywhere:
   - the table has 32768 slots, each holding the last position entered for it or none;
   - hash(i) = (((d[i] << 16) | (d[i+1] << 8) | d[i+2]) * 2654435761) mod 2^32, shifted right by 17;
   - at position i with at least 3 bytes left: cand = table[hash(i)], then table[hash(i)] = i; a match
     when cand is not none, i - cand <= 32768 and the 3 bytes at cand equal those at i; it is extended
     while shorter than 258, inside the data, and the next bytes are equal (it may overlap i);
   - a match is written as its length and distance codes; every position inside it after i with at
     least 3 bytes left is entered in the table, in order; then i moves past it;
   - otherwise the byte at i is a literal and i moves by one.
3. No dynamic Huffman blocks and no lazy matching: fixed codes are a table in the RFC, so the encoder
   stays short and its output is fully pinned by tests; the cost is a worse ratio on noisy data (random
   bytes grow by about 5%), and on renders the output is about twice zlib's default: measured on the
   reference encoder, SPEC §0's bracket at 400 x 400 iso is 480,400 raw bytes, 7,678 with this rule
   (63 times smaller) and 4,168 with zlib level 6.
4. png_rgb switches to it in a later task (the zlib header 0x78 0x01 stays valid: it says nothing about
   the block types). Stored blocks are then not used.

## Alternatives
- Dynamic Huffman codes: better ratio, much more code (code lengths, the code-length code, limits).
- Hash chains or lazy matching: better ratio, more choices to pin.
- PNG row filters (Sub, Up, Paeth): help photographs; renders are flat colour, so filter 0 stays.

## Consequences
- PNG bytes change once png_rgb uses it; tests that compare against png_rgb follow automatically.
- 3MF (zip.hpp) still stores its entries; it could use the same encoder later.

## Tasks
deflate_fixed (T-418); png_rgb using it (later).
