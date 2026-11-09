# D-004: Parallel, but bit-for-bit reproducible
Status: Accepted
Date: 2026-11-08

## Context
The owner wants the system to use modern hardware fully: many cores, wide vector units, large caches.
SPEC.md P3 and §8.3 also require that the same input always gives the same names and geometry.
Parallel floating-point code is not reproducible by default: summing in a different order gives a
different result, and thread scheduling changes the order.

## Decision
Results must be **bit-identical regardless of thread count, scheduling, or run**, for the same platform,
compiler and build options. The rules:

1. **Fixed partitioning.** Work is split into chunks whose boundaries depend only on the input size and
   a fixed grain, never on the number of threads.
2. **Ordered reductions.** Per-chunk results are combined in chunk-index order, by one thread or by a
   fixed-shape tree. No floating-point atomics, no accumulating into shared floats.
3. **Deterministic output order.** Outputs are ordered by stable keys (input index, handle, name),
   never by completion order, pointer address, or hash-table iteration order. Hashes use fixed seeds.
4. **Fixed formulas.** Where a formula's evaluation order affects the result (dot products, cross
   products, polynomial evaluation), the specification fixes it, and tests check it with
   `CAD_CHECK_EXACT`.
5. **Compiler settings.** `-ffp-contract=off` (no automatic fused multiply-add) and never
   `-ffast-math` or reassociation. Explicit `std::fma` is allowed where an algorithm specifies it.
   `-march=native` (the `native` preset) is allowed: without reassociation it must not change
   results, and tests run under both presets to catch any difference.
6. **Own job system.** A thread pool on `std::thread` with `parallel_for` and ordered
   `parallel_reduce` over fixed chunks (task to come in M1). No `<execution>` (D-001).
7. **Determinism tests.** Every parallel operation is tested at 1, 2 and N threads, and the results
   are compared with `CAD_CHECK_EXACT`. ThreadSanitizer (`tsan` preset) runs on all threaded code.

**Across platforms**, transcendental functions (`sin`, `cos`, `atan2`, `exp`) from the platform's C
library may differ by one unit in the last place, so results across operating systems or C libraries
agree within tolerance, not bit for bit. Writing our own correctly rounded versions would remove this;
it is deferred (open question in SPEC §8).

## Alternatives
- *Allow non-deterministic parallel reductions*: faster in a few cases, but then diffs (SPEC §7) and
  golden tests would show noise, and "geometry identical" could not be checked exactly. Rejected.
- *Single-threaded kernel*: simple and deterministic, but wastes most of a modern CPU. Rejected.

## Consequences
- Some reductions are a little slower than a free-for-all would be; usually not measurable at the
  chunk sizes used.
- Every parallel algorithm needs its chunking and combination order documented in its file header.
