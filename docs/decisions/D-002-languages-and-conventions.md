# D-002: C++20 core, C11 API, data-oriented value types
Status: Accepted
Date: 2026-11-08

## Context
The owner wants C and C++ for everything on the backend that makes sense, and the system to be as fast
as modern hardware allows. A front end comes later and may be written in anything.

## Decision
- **C++20** for all implementation. Baseline compilers: gcc ≥ 12, clang ≥ 16, MSVC 19.30+. The primary
  development platform is gcc 13 on Ubuntu 24.04. No compiler extensions (`CMAKE_CXX_EXTENSIONS OFF`).
- **C11 for the public API** (`include/cad/cad.h`, to come): opaque handles, plain structs, explicit
  error codes. A C ABI is stable across compilers and can be called from any language, so a front end
  in C++, Rust, Swift, C#, TypeScript (via WebAssembly) or Python can bind to the kernel directly.
- **Value types**: geometry values (`Vec3`, `Point3`, transforms, intervals) are plain, trivially
  copyable structs of `double` with no padding, so arrays of them can go to SIMD code and across the C
  API without conversion.
- **Collections and handles**: entities (faces, edges, vertices, operations) live in contiguous arrays,
  structure-of-arrays where it pays, and are referenced by 32-bit integer handles, not pointers.
  Handles are cheap to copy, safe to share between threads, and serialize directly.
- **Errors**: expected failures (a degenerate vector, a sketch that won't solve, a fillet that doesn't
  fit) are returned as values: `std::optional` or a result struct with a reason. Library code does not
  throw for control flow. Out-of-memory terminates.
- **No RTTI dispatch** (`dynamic_cast`), and no virtual calls in hot loops. Variation is handled by
  tagged data and `switch`, which also keeps data layout visible.
- **Floating point**: `double` everywhere for geometry. See D-004 for reproducibility rules.

## Alternatives
- *C++23*: `std::expected`, `std::mdspan` and deducing `this` would help, but compiler support is still
  uneven (especially MSVC and older Linux distributions). Revisit when the baselines support it.
- *Pure C*: maximal portability and ABI stability, but no templates, RAII or constexpr, which cost real
  safety and performance tooling in a kernel of this size. C is kept for the API boundary.
- *Rust*: strong safety, but the owner asked for C/C++, and every future contributor's AI is fluent in
  C++.

## Consequences
- Two languages to keep consistent at the API boundary; the C API layer (`cad/api`) is the only place
  that translates.
- Handle-based storage means entity lifetime rules (generation counters, invalidation) must be
  designed explicitly in `cad/topo`; that is a design note to write before M3.
